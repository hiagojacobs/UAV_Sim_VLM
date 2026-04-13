# Guía de Mapeo Autónomo (Fase 1)

Según las reglas del DRP, las posiciones de las bases de aterrizaje son **desconocidas** antes de la competencia. El sistema de mapeo autónomo descubre las posiciones volando un patrón de búsqueda y procesando las detecciones de visión.

## Arquitectura del Mapeo

```
┌──────────────┐  MAPPING:START  ┌──────────────┐  GOTO:x,y,z  ┌──────────────┐
│  petrobras_  │ ──────────────► │  base_mapper │ ────────────► │  petrobras_  │
│  manager     │                 │              │               │  nav         │
│              │ ◄────────────── │  clusters,   │ ◄──────────── │              │
│              │  /mapping/      │  proyecta,   │  /nav/reached │  vuela a     │
│              │  complete       │  confirma    │  _waypoint    │  waypoints   │
└──────────────┘                 └──────┬───────┘               └──────────────┘
                                        │ suscribe
                                        ▼
                                 ┌──────────────┐
                                 │  arena_      │
                                 │  vision      │
                                 │  detecta     │
                                 │  amarillo    │
                                 │  publica     │
                                 │  centroides  │
                                 └──────────────┘
```

## Cómo Ejecutar el Mapeo

### Opción 1: SITL (Simulación)

```bash
# Terminal 1: Lanzar simulación
cd ros2_ws && source install/setup.bash
ros2 launch uav_simulator petrobras_sim.launch.py

# Terminal 2: Lanzar Fase 1 con mapeo
cd ros2_ws && source install/setup.bash
ros2 launch petrobras_mission petrobras_sitl.launch.py phase:=1
```

Con `auto_start: true` (default SITL), el mapeo arranca automáticamente.

### Opción 2: Todo en un comando

```bash
ros2 launch petrobras_mission petrobras_challenge.launch.py phase:=1
```

### Opción 3: Dron real

```bash
ros2 launch petrobras_mission petrobras_real.launch.py phase:=1

# Iniciar manualmente (auto_start: false en real)
ros2 topic pub --once /petrobras/mission_start std_msgs/msg/Bool "{data: true}"
```

## Flujo del Mapeo Paso a Paso

```
IDLE
  │ auto_start / mission_start
  ▼
STARTUP (arm → takeoff → offboard → altitud)
  │
  ▼
PHASE1_MAPPING ◄─── use_mapping: true (default)
  │
  │  1. Manager envía MAPPING:START a base_mapper
  │  2. base_mapper genera patrón serpentina
  │  3. base_mapper envía GOTO al primer waypoint
  │
  │  ┌──── LOOP (por cada waypoint) ────────────────┐
  │  │                                                │
  │  │  nav vuela al waypoint                        │
  │  │  arena_vision detecta franjas amarillas       │
  │  │  base_mapper recibe centroides de la cámara   │
  │  │  base_mapper proyecta píxeles → coordenadas   │
  │  │  base_mapper agrupa en clusters               │
  │  │  nav llega → base_mapper avanza al siguiente  │
  │  │                                                │
  │  │  ¿Todas las 5 bases confirmadas?              │
  │  │    Sí → sale del loop (early exit)            │
  │  │    No → continúa al siguiente waypoint        │
  │  └────────────────────────────────────────────────┘
  │
  │  4. base_mapper finaliza:
  │     - Publica mapa en /petrobras/base_map
  │     - Guarda ~/petrobras_logs/base_map.json
  │     - Publica mapping/complete = true
  │
  │  5. Manager recibe complete:
  │     - Construye lista de bases desde el mapa
  │     - (o fallback a YAML si no hay bases mapeadas)
  │
  ▼
PHASE1_NAVIGATE_TO_BASE
  │  Visita cada base descubierta (aterriza + despega)
  ▼
RETURNING_TO_COASTAL → LANDING → IDLE
```

## El Patrón de Búsqueda

El `base_mapper` genera un patrón **serpentina (lawnmower)** que cubre el arena:

```
  Y=3.5 ─────────────────────────────────►
                                           │
  Y=1.5 ◄─────────────────────────────────
  │
  Y=-0.5 ────────────────────────────────►
                                           │
  Y=-2.5 ◄─────────────────────────────────
  │
  Y=-3.5  (inicio, sobre base costera)

  X=-3.5                              X=3.5
```

**Parámetros del patrón:**

| Parámetro | Valor SITL | Descripción |
|-----------|-----------|-------------|
| `search_altitude` | 2.5m | Altitud de vuelo durante búsqueda |
| `search_lane_spacing` | 2.0m | Separación entre pasadas |
| `arena_x_min` / `arena_x_max` | -3.5 / 3.5 | Límites X del patrón |
| `arena_y_min` / `arena_y_max` | -3.5 / 3.5 | Límites Y del patrón |

Con spacing=2.0m y arena de 7m, se generan ~8 waypoints (4 pasadas × 2 extremos).

## Proyección Cámara → Mundo

Cada detección en la imagen se proyecta a coordenadas del mundo usando el modelo pinhole:

```
  Imagen (píxeles)              Mundo (metros)
  ┌─────────────┐
  │    (cx,cy)  │    ──►    (world_x, world_y)
  │      ●      │
  └─────────────┘

  1. Normalizar:  nx = (cx - W/2) / (W/2)
                  ny = (cy - H/2) / (H/2)

  2. Escalar:     offset_lateral = nx × h × tan(HFoV/2)
                  offset_forward = ny × h × tan(VFoV/2)

  3. Rotar:       world_x = drone_x + fwd×cos(yaw) + lat×sin(yaw)
                  world_y = drone_y + fwd×sin(yaw) - lat×cos(yaw)
```

**Parámetros de cámara:**

| Parámetro | Default | Descripción |
|-----------|---------|-------------|
| `camera_hfov_rad` | 1.3962 (80°) | Campo de visión horizontal |
| `camera_axis_flip_u` | false | Invertir eje U (horizontal) |
| `camera_axis_flip_v` | true | Invertir eje V (vertical) |

Los flips corrigen la orientación de la cámara según el montaje. En SITL con `x500_vlm`, el eje V está invertido por defecto.

## Clustering y Confirmación

Múltiples detecciones de la misma base se agrupan en clusters:

```
Detección nueva (wx, wy)
  │
  ├── ¿Está dentro de merge_radius de un cluster existente?
  │     Sí → merge: actualizar promedio del cluster
  │     No → crear nuevo cluster
  │
  └── ¿El cluster tiene ≥ min_detections_to_confirm?
        Sí → BASE CONFIRMADA ✓
        No → seguir acumulando
```

**Filtros aplicados:**
- Detecciones fuera del arena (±1m de margen) son descartadas
- Detecciones cerca de la base costera (<1.5m) son excluidas (posición conocida)

**Parámetros de clustering:**

| Parámetro | Valor SITL | Valor Real | Descripción |
|-----------|-----------|-----------|-------------|
| `merge_radius` | 0.8m | 0.8m | Radio para agrupar detecciones |
| `min_detections_to_confirm` | 3 | 5 | Detecciones mínimas para confirmar |
| `expected_base_count` | 5 | 5 | Número esperado (early exit si se alcanzan) |
| `mapping_timeout` | 180s | 240s | Timeout máximo del mapeo |

Para el dron real se requieren más detecciones (5 vs 3) y más tiempo (240s vs 180s) para compensar errores de VIO y condiciones de iluminación variables.

## Persistencia y Reutilización

Al completar el mapeo, el mapa se guarda automáticamente en disco:

```
~/petrobras_logs/base_map.json
```

### Flujo entre sesiones

```
  Sesión 1 (Fase 1)           Disco            Sesión 2 (Fase 2/3/4)
  ┌──────────────┐         ┌─────────┐         ┌──────────────┐
  │ base_mapper  │ ─save─► │ .json   │ ─load─► │ manager      │
  │ mapea bases  │         │         │         │ usa posiciones│
  └──────────────┘         └─────────┘         │ mapeadas     │
                                                └──────────────┘
```

El `petrobras_manager` carga el archivo al iniciar **cualquier** fase:

- **Fase 1**: Si el archivo existe, **salta el mapeo** y va directo a visitar las bases
- **Fases 3/4**: Usa las posiciones mapeadas en lugar de las del YAML (matching por proximidad < 2m)
- **Fallback**: Si no hay archivo, usa las posiciones del YAML de configuración

### Comandos útiles

```bash
# Ver el mapa guardado
cat ~/petrobras_logs/base_map.json | python3 -m json.tool

# Borrar mapa para forzar re-mapeo
rm ~/petrobras_logs/base_map.json

# Ver cuántas bases se encontraron
python3 -c "import json; d=json.load(open('$HOME/petrobras_logs/base_map.json')); print(f'{d[\"confirmed\"]} bases confirmadas de {d[\"total_clusters\"]} clusters')"
```

## Monitoreo en Tiempo Real

### Topics para monitorear

```bash
# Estado del mapeo (progreso, waypoints, bases encontradas)
ros2 topic echo /petrobras/mapping/status

# Mapa de bases confirmadas (JSON)
ros2 topic echo /petrobras/base_map

# Señal de mapeo completado
ros2 topic echo /petrobras/mapping/complete

# Estado general de la misión
ros2 topic echo /petrobras/mission_status

# Debug visual (ver detecciones de bases amarillas)
ros2 run rqt_image_view rqt_image_view
# → seleccionar /petrobras/vision/debug_image
```

### Ejemplo de salida del log

```
[BaseMapper] Starting autonomous base mapping
[BaseMapper] Search pattern: 8 waypoints, spacing=2.0m, alt=2.5m
[BaseMapper] Search WP 1/8: (-3.5, -3.5, 2.5)
[BaseMapper] Search WP 2/8: (-3.5, 3.5, 2.5)
[BaseMapper] BASE CONFIRMED at (-1.48, 3.02) [1 total]
[BaseMapper] Search WP 3/8: (-1.5, 3.5, 2.5)
[BaseMapper] BASE CONFIRMED at (0.03, 1.98) [2 total]
[BaseMapper] Search WP 4/8: (-1.5, -3.5, 2.5)
[BaseMapper] Search WP 5/8: (0.5, -3.5, 2.5)
[BaseMapper] BASE CONFIRMED at (2.04, -2.98) [3 total]
[BaseMapper] Search WP 6/8: (0.5, 3.5, 2.5)
[BaseMapper] BASE CONFIRMED at (3.01, 2.97) [4 total]
[BaseMapper] Search WP 7/8: (2.5, 3.5, 2.5)
[BaseMapper] BASE CONFIRMED at (-1.95, 1.02) [5 total]
[BaseMapper] All 5 bases found — stopping search early
[BaseMapper] Mapping complete: 5 bases confirmed out of 8 clusters
[BaseMapper]   Base 1: (-1.48, 3.02) detections=7
[BaseMapper]   Base 2: (0.03, 1.98) detections=5
[BaseMapper]   Base 3: (2.04, -2.98) detections=5
[BaseMapper]   Base 4: (3.01, 2.97) detections=6
[BaseMapper]   Base 5: (-1.95, 1.02) detections=4
[BaseMapper] Base map saved to ~/petrobras_logs/base_map.json
```

## Ajuste de Parámetros

### Para mejorar detección

Si las bases no se detectan bien, ajustar en `arena_vision`:

```yaml
arena_vision:
  ros__parameters:
    # Ampliar rango HSV del amarillo
    yellow_h_min: 15       # bajar (default 20)
    yellow_h_max: 45       # subir (default 40)
    yellow_s_min: 60       # bajar (default 100)
    yellow_v_min: 60       # bajar (default 100)
    base_min_area: 200     # bajar si se vuela alto
```

### Para mejorar precisión del mapa

```yaml
base_mapper:
  ros__parameters:
    merge_radius: 0.5          # reducir para separar bases cercanas
    min_detections_to_confirm: 5  # aumentar para más precisión
    search_altitude: 2.0       # bajar para más resolución
    search_lane_spacing: 1.5   # reducir para más cobertura
```

### Para ajustar la cámara

```yaml
base_mapper:
  ros__parameters:
    camera_hfov_rad: 1.3962    # HFoV real de la cámara
    camera_axis_flip_u: false  # invertir si X está al revés
    camera_axis_flip_v: true   # invertir si Y está al revés
```

## Troubleshooting

| Problema | Causa probable | Solución |
|----------|---------------|----------|
| No detecta bases | Rangos HSV muy estrechos | Ampliar `yellow_h_min/max`, bajar `yellow_s_min/v_min` |
| Pocas detecciones | Altitud muy alta o `base_min_area` muy alto | Bajar `search_altitude` o `base_min_area` |
| Bases duplicadas | `merge_radius` muy pequeño | Aumentar `merge_radius` (default 0.8m) |
| Bases fusionadas | `merge_radius` muy grande | Reducir `merge_radius` |
| Mapeo muy lento | Muchos waypoints | Aumentar `search_lane_spacing` |
| Timeout sin completar | Pocas detecciones o timeout corto | Aumentar `mapping_timeout`, bajar `min_detections_to_confirm` |
| Posiciones imprecisas | Error de VIO acumulado | Verificar calibración de cámara y `camera_hfov_rad` |
| No re-mapea | Archivo de mapa anterior existe | `rm ~/petrobras_logs/base_map.json` |
| Fase 2/3/4 no usa mapa | Archivo no existe o corrupto | Verificar que existe `~/petrobras_logs/base_map.json` |
