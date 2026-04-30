#!/usr/bin/env python3
"""
Carpooling matching algorithm — outputs ranked matches in spec format.

Usage:
    python3 match_algorithm.py routes.csv sample_searches.csv
    python3 match_algorithm.py routes.csv sample_searches.csv --output results.json
    python3 match_algorithm.py routes.csv sample_searches.csv --csv results.csv

Or import as a library:
    from match_algorithm import match_rider, load_routes
    routes = load_routes('routes.csv')
    matches = match_rider(pickup_lat, pickup_lng, dropoff_lat, dropoff_lng,
                         '2026-04-30', '07:30', routes)
"""

import csv
import json
import math
import argparse
import sys
from pathlib import Path

# ─── Algorithm parameters (calibrated against real Monterrey dataset) ────────
MAX_PICKUP_KM = 4.0     # pickup must be within 4km of polyline
MAX_DROPOFF_KM = 1.5    # dropoff must be within 1.5km
MAX_TIME_DIFF_MIN = 60  # rider's time must be within 60 min of departure
MIN_ALIGNMENT = 0.1     # cosine similarity gate to reject reverse-direction
MIN_SCORE = 0.05        # below this, omit from results

# ─── Geometry helpers ────────────────────────────────────────────────────────

def haversine_km(lat1, lng1, lat2, lng2):
    """Great-circle distance in kilometers."""
    R = 6371.0
    dlat = math.radians(lat2 - lat1)
    dlng = math.radians(lng2 - lng1)
    a = (math.sin(dlat/2)**2 +
         math.cos(math.radians(lat1)) * math.cos(math.radians(lat2)) *
         math.sin(dlng/2)**2)
    return R * 2 * math.asin(math.sqrt(a))


def project_on_route(lat, lng, wps):
    """
    Project a point onto a polyline. Returns:
      - dist_km: closest distance from point to the polyline
      - pos: continuous position along route (segment_index + t in [0,1])
      - segment: the integer segment index containing the projection
    """
    best_dist, best_seg, best_t = float('inf'), 0, 0.0
    for i in range(len(wps) - 1):
        ax, ay = wps[i]
        bx, by = wps[i+1]
        dx, dy = bx - ax, by - ay
        len2 = dx*dx + dy*dy
        t = 0 if len2 == 0 else max(0, min(1, ((lat - ax)*dx + (lng - ay)*dy) / len2))
        cx, cy = ax + t*dx, ay + t*dy
        d = haversine_km(lat, lng, cx, cy)
        if d < best_dist:
            best_dist, best_seg, best_t = d, i, t
    return {'dist_km': best_dist, 'pos': best_seg + best_t, 'segment': best_seg}


# ─── Scoring components ──────────────────────────────────────────────────────

def proximity_score(dist_km, max_km):
    """Smooth decay from 1.0 (at route) to 0.0 (at max_km)."""
    if dist_km >= max_km:
        return 0.0
    return max(0.0, 1.0 - (dist_km / max_km) ** 1.3)


def time_score(route_date, route_dep, route_arr, rider_date, rider_time, rider_time_type='departure'):
    """
    1.0 if within 5 min, linear decay to 0 at 60 min, 0 if different date.

    Supports both:
      - rider_time_type='departure' — rider's desired departure time (compares to route_dep)
      - rider_time_type='arrival'   — rider's desired arrival time (compares to route_arr)
    """
    if route_date != rider_date:
        return 0.0
    def to_min(s):
        h, m = map(int, s.split(':'))
        return h*60 + m
    target = route_arr if rider_time_type == 'arrival' and route_arr else route_dep
    diff = abs(to_min(target) - to_min(rider_time))
    if diff <= 5:
        return 1.0
    if diff >= MAX_TIME_DIFF_MIN:
        return 0.0
    return 1.0 - (diff - 5) / (MAX_TIME_DIFF_MIN - 5)


def direction_alignment(wps, segment, pickup_lat, pickup_lng, dropoff_lat, dropoff_lng):
    """
    Cosine similarity between route direction at pickup and rider's direction.
    Uses 5-segment window for stability on curved routes.
    """
    end = min(segment + 5, len(wps) - 1)
    a, b = wps[segment], wps[end]
    route_vec = (b[0] - a[0], b[1] - a[1])
    rider_vec = (dropoff_lat - pickup_lat, dropoff_lng - pickup_lng)
    dot = route_vec[0]*rider_vec[0] + route_vec[1]*rider_vec[1]
    mag_r = math.sqrt(route_vec[0]**2 + route_vec[1]**2)
    mag_p = math.sqrt(rider_vec[0]**2 + rider_vec[1]**2)
    if mag_r == 0 or mag_p == 0:
        return 0.5
    return max(0.0, dot / (mag_r * mag_p))


def coverage_pct(pickup_pos, dropoff_pos, wps, rider_dist_km):
    """% of rider's straight-line trip that is covered by the route segment."""
    if rider_dist_km <= 0:
        return 0.0
    covered = 0.0
    for j in range(len(wps) - 1):
        seg_start = max(j, pickup_pos)
        seg_end = min(j + 1, dropoff_pos)
        if seg_end > seg_start:
            covered += (seg_end - seg_start) * haversine_km(*wps[j], *wps[j+1])
    return min(1.0, covered / rider_dist_km)


def detour_calc(wps, pickup_lat, pickup_lng, dropoff_lat, dropoff_lng,
                pickup_dist_km, dropoff_dist_km, route_total_km):
    """
    Estimate extra distance for the driver if forced to pick up the rider.

    Two components:
      - off_corridor_km: distance the driver leaves the corridor to reach pickup
        and return from dropoff (round-trip from polyline). This is what the
        driver actually 'feels' as detour.
      - via_rider_km: difference between original route and route via rider.

    Returns (detour_km, detour_score in [0,1]).
    """
    # Off-corridor cost: driver must leave the polyline to reach pickup,
    # then return to corridor. Approximation: each detour adds 2× the
    # perpendicular distance (out + back to nearest corridor point).
    # Combined: pickup detour + dropoff detour = pickup_dist + dropoff_dist
    # is conservative; using 2× more closely models real driving distance.
    off_corridor_km = pickup_dist_km + dropoff_dist_km

    # Path-detour: how much longer is the rider's trip vs direct route
    o, d = wps[0], wps[-1]
    direct_km = haversine_km(o[0], o[1], d[0], d[1])
    via_rider = (haversine_km(o[0], o[1], pickup_lat, pickup_lng) +
                 haversine_km(pickup_lat, pickup_lng, dropoff_lat, dropoff_lng) +
                 haversine_km(dropoff_lat, dropoff_lng, d[0], d[1]))
    path_detour_km = max(0.0, via_rider - direct_km)

    # Total detour = max of both (driver experiences whichever is worse)
    detour_km = max(off_corridor_km, path_detour_km)

    base = route_total_km if route_total_km > 0 else (direct_km if direct_km > 0 else 15)
    ratio = detour_km / base
    score = 0.0 if ratio >= 0.5 else 1.0 - math.sqrt(ratio / 0.5)
    return detour_km, score


# ─── Main matching function ──────────────────────────────────────────────────

def match_rider(pickup_lat, pickup_lng, dropoff_lat, dropoff_lng,
                rider_date, rider_time, routes,
                top_n=None, score_format='decimal', rider_time_type='departure'):
    """
    Score all routes against a rider's request. Returns ranked list of matches
    in the required output format.

    Args:
        pickup_lat, pickup_lng: rider's pickup coordinates
        dropoff_lat, dropoff_lng: rider's dropoff coordinates
        rider_date: 'YYYY-MM-DD'
        rider_time: 'HH:MM'
        rider_time_type: 'departure' (default) or 'arrival' — what the rider wants
        routes: list of dicts with keys: route_id, driver_name, date,
                departure_time, distance_km, wps (list of [lat,lng])
        top_n: limit results to top N (None = all valid matches)
        score_format: 'decimal' (0.0-1.0) or 'int' (0-100)

    Returns:
        list of match dicts, sorted by score descending, with 'rank' field
    """
    results = []

    for r in routes:
        wps = r['wps']
        if len(wps) < 2:
            continue

        pk = project_on_route(pickup_lat, pickup_lng, wps)
        dk = project_on_route(dropoff_lat, dropoff_lng, wps)

        # Hard distance gates
        if pk['dist_km'] > MAX_PICKUP_KM:
            continue
        if dk['dist_km'] > MAX_DROPOFF_KM:
            continue

        # Backtracking check — pickup must come before dropoff on the polyline
        if pk['pos'] >= dk['pos']:
            continue

        # Time gate — fast reject before expensive calculations
        ts = time_score(r['date'], r['departure_time'], r.get('arrival_time', ''),
                        rider_date, rider_time, rider_time_type)
        if ts == 0:
            continue

        # Direction alignment gate
        align = direction_alignment(wps, pk['segment'],
                                     pickup_lat, pickup_lng,
                                     dropoff_lat, dropoff_lng)
        if align < MIN_ALIGNMENT:
            continue

        # Component scores
        pk_score = proximity_score(pk['dist_km'], MAX_PICKUP_KM)
        dk_score = proximity_score(dk['dist_km'], MAX_DROPOFF_KM)
        prox = (pk_score + dk_score) / 2 * (0.3 + 0.7 * align)

        rider_dist_km = haversine_km(pickup_lat, pickup_lng, dropoff_lat, dropoff_lng)
        cov = coverage_pct(pk['pos'], dk['pos'], wps, rider_dist_km)

        detour_km, detour_score = detour_calc(
            wps, pickup_lat, pickup_lng, dropoff_lat, dropoff_lng,
            pk['dist_km'], dk['dist_km'],
            r.get('distance_km', 0)
        )

        # Final weighted score with synergy bonus
        synergy = prox * cov * (0.5 + 0.5 * ts)
        score_raw = (0.22 * prox + 0.22 * cov + 0.18 * ts +
                     0.13 * detour_score + 0.25 * synergy)

        if score_raw < MIN_SCORE:
            continue

        # Format score
        if score_format == 'int':
            score_out = round(score_raw * 100, 1)
        else:
            score_out = round(score_raw, 3)

        results.append({
            'route_id': int(r['route_id']) if str(r['route_id']).isdigit() else r['route_id'],
            'driver_name': r['driver_name'],
            'score': score_out,
            'pickup_distance_to_route_m': round(pk['dist_km'] * 1000),
            'dropoff_distance_to_route_m': round(dk['dist_km'] * 1000),
            'pickup_index_on_route': pk['segment'],
            'dropoff_index_on_route': dk['segment'],
            'rider_trip_coverage_pct': round(cov * 100),
            'driver_detour_m': round(detour_km * 1000),
        })

    # Sort by score descending and assign ranks
    results.sort(key=lambda x: -x['score'])
    if top_n:
        results = results[:top_n]
    for i, m in enumerate(results, start=1):
        m['rank'] = i

    # Reorder keys so 'rank' appears first in the JSON output
    ordered = []
    for m in results:
        ordered.append({
            'rank': m['rank'],
            'route_id': m['route_id'],
            'driver_name': m['driver_name'],
            'score': m['score'],
            'pickup_distance_to_route_m': m['pickup_distance_to_route_m'],
            'dropoff_distance_to_route_m': m['dropoff_distance_to_route_m'],
            'pickup_index_on_route': m['pickup_index_on_route'],
            'dropoff_index_on_route': m['dropoff_index_on_route'],
            'rider_trip_coverage_pct': m['rider_trip_coverage_pct'],
            'driver_detour_m': m['driver_detour_m'],
        })
    return ordered


# ─── Data loading ────────────────────────────────────────────────────────────

def load_routes(routes_csv_path):
    """Load routes from CSV. Expects column 'waypoints' as JSON-encoded list."""
    routes = []
    with open(routes_csv_path, encoding='utf-8') as f:
        reader = csv.DictReader(f)
        for row in reader:
            try:
                wps = json.loads(row['waypoints'])
            except (json.JSONDecodeError, KeyError):
                continue
            row['wps'] = wps
            try:
                row['distance_km'] = float(row.get('distance_km', 0))
            except (ValueError, TypeError):
                row['distance_km'] = 0.0
            routes.append(row)
    return routes


def load_searches(searches_csv_path):
    """Load search requests from CSV."""
    searches = []
    with open(searches_csv_path, encoding='utf-8') as f:
        reader = csv.DictReader(f)
        for row in reader:
            searches.append(row)
    return searches


# ─── CLI ─────────────────────────────────────────────────────────────────────

def run_all_searches(routes_csv, searches_csv, score_format='decimal',
                     rider_time='07:30', dates=('2026-04-30', '2026-05-01')):
    """Run matching for all searches across all dates. Returns dict per search."""
    routes = load_routes(routes_csv)
    searches = load_searches(searches_csv)

    print(f"Loaded {len(routes)} routes and {len(searches)} searches", file=sys.stderr)

    output = []
    for i, s in enumerate(searches, start=1):
        try:
            pl = float(s['pickup_lat']); pn = float(s['pickup_lng'])
            dl = float(s['dropoff_lat']); dn = float(s['dropoff_lng'])
        except (KeyError, ValueError) as e:
            print(f"  Search {i}: skipped (bad coords: {e})", file=sys.stderr)
            continue

        # Run for both dates and merge
        all_matches = []
        for date in dates:
            m = match_rider(pl, pn, dl, dn, date, rider_time, routes,
                          score_format=score_format)
            all_matches.extend(m)
        all_matches.sort(key=lambda x: -x['score'])
        # Reassign ranks after merge
        for j, m in enumerate(all_matches, start=1):
            m['rank'] = j

        result = {
            'search_id': i,
            'description': s.get('description', ''),
            'pickup': {'lat': pl, 'lng': pn},
            'dropoff': {'lat': dl, 'lng': dn},
            'rider_date': dates[0],
            'rider_time': rider_time,
            'matches': all_matches,
        }
        output.append(result)
        print(f"  Search {i} ({s.get('description','')[:40]}): {len(all_matches)} matches",
              file=sys.stderr)

    return output


def write_csv_flat(results, csv_path):
    """Write a flat CSV with one row per match."""
    rows = []
    for r in results:
        for m in r['matches']:
            rows.append({
                'search_id': r['search_id'],
                'search_description': r['description'],
                **m,
            })
    if not rows:
        print("No matches to write", file=sys.stderr)
        return
    with open(csv_path, 'w', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    print(f"Wrote {len(rows)} rows to {csv_path}", file=sys.stderr)


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('routes_csv', help='Path to routes.csv')
    p.add_argument('searches_csv', help='Path to sample_searches.csv')
    p.add_argument('--output', '-o', default='matches.json',
                   help='JSON output path (default: matches.json)')
    p.add_argument('--csv', help='Optional flat CSV output path')
    p.add_argument('--score', choices=['decimal', 'int'], default='decimal',
                   help='Score format: decimal (0-1) or int (0-100)')
    p.add_argument('--time', default='07:30',
                   help="Rider's requested time (default: 07:30)")
    args = p.parse_args()

    results = run_all_searches(args.routes_csv, args.searches_csv,
                                score_format=args.score, rider_time=args.time)

    Path(args.output).write_text(
        json.dumps(results, indent=2, ensure_ascii=False),
        encoding='utf-8'
    )
    print(f"Wrote {args.output}", file=sys.stderr)

    if args.csv:
        write_csv_flat(results, args.csv)


if __name__ == '__main__':
    main()
