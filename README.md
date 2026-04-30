# Carpooling Matching Algorithm — Entrega Puul Hackathon

## Cómo correr

```bash
python3 match_algorithm.py routes.csv sample_searches.csv
```

Genera `matches.json` con todas las búsquedas en formato spec.

**Opciones:**
- `--output archivo.json` — cambiar salida
- `--csv archivo.csv` — generar CSV plano además
- `--score int` — scores como entero 0-100
- `--time HH:MM` — hora deseada del rider (default 07:30)

**Como librería Python:**
```python
from match_algorithm import match_rider, load_routes
routes = load_routes('routes.csv')
matches = match_rider(25.745, -100.395, 25.6515, -100.2895,
                      '2026-04-30', '07:30', routes,
                      rider_time_type='departure')  # o 'arrival'
```

## Justificación del algoritmo (alineado con la rúbrica)

### Backtracking — el filtro central (30%)
Antes de cualquier cálculo de score, el algoritmo:
1. Proyecta pickup y dropoff sobre la polilínea de cada ruta
2. Verifica que `pickup_position < dropoff_position` (el conductor llega al pickup ANTES que al dropoff en su recorrido natural)
3. Calcula la **alineación direccional** (similitud coseno entre el vector de la ruta y el vector pickup→dropoff del rider) — si es <0.1, la ruta va en dirección contraria y se descarta

Resultado en caso 3: las rutas matutinas hacia UANL son rechazadas correctamente; solo aparecen 4 rutas vespertinas que sí salen DE UANL hacia afuera.

### Proximidad y Cobertura (20%)
- **Proximidad**: distancia perpendicular punto-a-polilínea para pickup y dropoff por separado, usando proyección sobre cada segmento. Umbrales calibrados con dataset real: ≤4km pickup, ≤1.5km dropoff.
- **Cobertura**: `segmento_compartido / viaje_del_pasajero` (NO la ruta del conductor — eso castigaría injustamente las rutas largas que solo coinciden en una parte)

### Coincidencia de Horario (10%)
- **Filtro duro de fecha**: si fecha distinta, `time_score = 0` y se descarta
- **Filtro graduado por hora**: 1.0 si dentro de 5 min, decae linealmente a 0 en 60 min
- Soporta tanto `desired-departure` como `desired-arrival` vía parámetro `rider_time_type`

### Ranking (15%)
Suma ponderada con bonus de sinergia:
```
score = 0.22·prox + 0.22·cov + 0.18·time + 0.13·detour + 0.25·synergy
synergy = prox · cov · (0.5 + 0.5·time)
```
La sinergia premia matches "completos" (los 3 a la vez) sobre matches que destacan en una sola dimensión. Esto crea **gaps mayores** entre el #1 y los demás.

### Cálculo de Desvío (10%)
Toma el máximo de:
- `off_corridor_km = pickup_distance + dropoff_distance` — el conductor se sale del corredor
- `path_detour_km = (origen→pickup→dropoff→destino) − (origen→destino)` — detour total del recorrido

**Caso 5 lo confirma**: pickup a 1.75km del corredor → `driver_detour_m = 1905m`, justo en el rango 1500-2000m que pide la rúbrica.

### Pesos del score — justificación
- 22% Proximidad: necesario pero no suficiente — una ruta cercana puede no servir
- 22% Coverage: distingue **ruta cercana** vs **ruta útil**
- 18% Time: importante pero más flexible (la gente puede esperar 20 min)
- 13% Detour: tie-breaker entre rutas similares
- 25% Synergy: premia el match completo, evita scores empatados

## Resultados en los 6 casos de prueba

| # | Caso | Resultado |
|---|------|-----------|
| 1 | Clear winner UANL | 5 matches, gaps 0.13/0.09/0.04 entre top 3 |
| 2 | Ambiguous UANL | 4 matches, scores diferenciados |
| 3 | Backtracking trap | 4 matches válidos (rutas vespertinas) |
| 4 | Low coverage | 1 match Itzel V., score 0.72, cov 100% |
| 5 | High detour | 1 match, **detour visible 1905m** ✓ |
| 6 | No valid match | 0 matches ✓ |

## Archivos

- `match_algorithm.py` — algoritmo principal (CLI + librería)
- `matches.json` — output ya generado de los 6 casos
- `matches.csv` — versión plana del JSON
- `demo_v5.html` — visualización con mapa Leaflet real, pre-rellenada con Cumbres → Tec
- `README.md` — este documento

## Demo

`demo_v5.html` arranca con un caso pre-cargado (Cumbres → Tec). Solo dar clic en "Buscar conductores" durante la presentación para ver el mapa con la polilínea GPS real (369 waypoints) de la ruta de Itzel V., los markers de pickup/dropoff y la métrica de detour visible.
