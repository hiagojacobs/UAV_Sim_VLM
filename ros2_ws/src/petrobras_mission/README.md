# Petrobras Mission Control

Paquete ROS2 de control de misión para el **Desafio de Robótica PETROBRAS (DRP)**. Implementa las 4 fases de la competencia: localización/mapeamento, inspección de oleoduto, mantenimiento de gas CH4 y transporte de equipos.

Paquete autosuficiente que incluye su propio VIO bridge, startup sequence y MAVROS interface (originalmente basados en `vlm_mission`). Utiliza los mundos de simulación existentes en `uav_simulator`.

## Estructura del Paquete

```
petrobras_mission/
  launch/
    petrobras_sitl.launch.py         # Simulación (Gazebo + PX4 SITL)
    petrobras_hitl.launch.py         # Hardware-In-The-Loop (Gazebo + Pixhawk real)
    petrobras_real.launch.py         # Dron real (cámaras + Pixhawk reales)
    petrobras_challenge.launch.py    # Lanzador por fase (sim + misión en un comando)
  scripts/
    petrobras_manager.py             # Máquina de estados principal (4 fases)
    petrobras_nav.py                 # Navegación 3D por waypoints
    arena_vision.py                  # Detección visual (bases, oleoduto, sensores)
    base_mapper.py                   # Mapeo autónomo de bases (Fase 1)
    display_reader.py                # Lectura de displays digitales (Fase 3)
    package_handler.py               # Detección de paquetes + QR (Fase 4)
    node_logger.py                   # Logger compartido (~/petrobras_logs/)
  config/
    petrobras_params_sitl.yaml       # Parámetros para simulación SITL
    petrobras_params_hitl.yaml       # Parámetros para HITL (conservativos)
    petrobras_params_real.yaml       # Parámetros para dron real (conservativos)
  docs/
    nodes.md                         # Descripción detallada de cada nodo
    mission_flow.md                  # Flujo de misión, estados, scoring
    configuration.md                 # Parámetros y configuración
```

## Arquitectura

```
┌─────────────────────┐
│  petrobras_manager   │──── /petrobras/nav_command ────►┌──────────────────┐
│  (State Machine)     │                                 │  petrobras_nav   │
│  Fase 1-4            │◄── /petrobras/nav/reached ──────│  (Waypoint Nav)  │
│                      │◄── /petrobras/nav/landed ───────│                  │
└──────┬───────────────┘                                 └───────┬──────────┘
       │ /petrobras/phase_command                                │
       ▼                                                         │ cmd_vel
┌──────────────────┐  ┌──────────────────┐  ┌──────────────────┐ │
│  arena_vision    │  │  base_mapper     │  │  display_reader  │ ▼
│  (HSV detection) │  │  (Phase 1 map)   │  │  (7-seg OCR)     │ MAVROS
└──────────────────┘  └──────────────────┘  └──────────────────┘
                      ┌──────────────────┐
                      │ package_handler  │
                      │ (QR + gripper)   │
                      └──────────────────┘
```

## How to Run

### SITL (Simulación)

```bash
# Terminal 1: Lanzar simulación Gazebo (arena Petrobras)
cd ros2_ws
source install/setup.bash
ros2 launch uav_simulator petrobras_sim.launch.py

# Terminal 2: Lanzar misión
cd ros2_ws
colcon build --packages-select petrobras_mission
source install/setup.bash
ros2 launch petrobras_mission petrobras_sitl.launch.py phase:=1
```

### Challenge (Sim + Misión en un comando)

Lanza la simulación Gazebo con el mundo correcto para la fase elegida y todos los nodos de misión:

```bash
ros2 launch petrobras_mission petrobras_challenge.launch.py phase:=1  # Mapeamento
ros2 launch petrobras_mission petrobras_challenge.launch.py phase:=2  # Inspección
ros2 launch petrobras_mission petrobras_challenge.launch.py phase:=3  # Gas CH4
ros2 launch petrobras_mission petrobras_challenge.launch.py phase:=4  # Transporte
```

### HITL (Hardware In The Loop)

Gazebo provee cámaras y arena simuladas; PX4 corre en el Pixhawk real (USB/serial).
**REMOVER HÉLICES antes de probar.**

```bash
# Prerequisitos: SYS_HITL=1 en PX4, Pixhawk conectado por USB
ros2 launch petrobras_mission petrobras_hitl.launch.py phase:=1

# Puerto serial personalizado:
ros2 launch petrobras_mission petrobras_hitl.launch.py \
    fcu_url:=/dev/ttyUSB0:921600 phase:=2
```

### Real (Dron real)

Cámaras y Pixhawk reales. Medir posiciones del arena y actualizar `petrobras_params_real.yaml`.

```bash
ros2 launch petrobras_mission petrobras_real.launch.py phase:=1

# Cámaras personalizadas:
ros2 launch petrobras_mission petrobras_real.launch.py \
    phase:=3 \
    down_cam_device:=/dev/video2 \
    forward_cam_topic:=/zedm/zed_node/left/image_rect_color
```

### Iniciar una Misión

En **SITL**, la misión arranca automáticamente (`auto_start: true` en el YAML).
En **HITL/Real**, se arranca manualmente:

```bash
# Opción 1: Iniciar la misión con la fase configurada en el launch
ros2 topic pub --once /petrobras/mission_start std_msgs/msg/Bool "{data: true}"

# Opción 2: Iniciar una fase específica directamente (overrides active_phase)
ros2 topic pub --once /petrobras/phase_1_start std_msgs/msg/Bool "{data: true}"
ros2 topic pub --once /petrobras/phase_2_start std_msgs/msg/Bool "{data: true}"
ros2 topic pub --once /petrobras/phase_3_start std_msgs/msg/Bool "{data: true}"
ros2 topic pub --once /petrobras/phase_4_start std_msgs/msg/Bool "{data: true}"
```

El parámetro `auto_start` se configura en cada YAML:
- `petrobras_params_sitl.yaml` → `auto_start: true` (arranca solo)
- `petrobras_params_hitl.yaml` → `auto_start: false` (requiere pub manual)
- `petrobras_params_real.yaml` → `auto_start: false` (requiere pub manual)

### Seleccionar Fase

El argumento `phase` del launch selecciona qué fase ejecutar:

```bash
ros2 launch petrobras_mission petrobras_sitl.launch.py phase:=1  # Localización y Mapeamento
ros2 launch petrobras_mission petrobras_sitl.launch.py phase:=2  # Inspección de Oleoduto
ros2 launch petrobras_mission petrobras_sitl.launch.py phase:=3  # Mantenimiento de Gas CH4
ros2 launch petrobras_mission petrobras_sitl.launch.py phase:=4  # Transporte de Equipos
```

## Las 4 Fases del Desafío

### Fase 1 — Localización y Mapeamento

El dron sale de la base costeira, visita cada base (terrestres y suspensas), aterriza en cada una, y regresa a la base costeira.

```
Base Costeira ──► Base Terrestre 1 ──► Base Terrestre 2 ──► Base Terrestre 3
                                                                    │
                  Base Costeira ◄── Plataforma 2 ◄── Plataforma 1 ◄─┘
```

**Mapeo autónomo:** Según las reglas de competencia, las posiciones de las bases son desconocidas. El nodo `base_mapper` vuela un patrón serpentina y descubre las posiciones usando visión + proyección cámara→mundo. El mapa se guarda en `~/petrobras_logs/base_map.json` y se reutiliza automáticamente en fases posteriores (ver [Persistencia del Mapa](#persistencia-del-mapa)).

**Scoring:** +10 por base visitada por primera vez, -3 por visita repetida. Puntuación se duplica si regresa a la base costeira autónomamente.

### Fase 2 — Inspección de Oleoduto

El dron navega al inicio del oleoduto (tubo laranja de 300mm), lo sigue detectando sensores de monitoramento (cuadrados de 5cm rojo/verde), y señaliza los defectos (rojo).

**Scoring:** +10 por sensor rojo detectado, -5 por falso positivo (verde como rojo), -3 por detección repetida.

### Fase 3 — Mantenimiento de Gas CH4

El dron visita bases con mostradores digitales (11cm x 11cm), lee el porcentaje de gas y el ajuste de ZERO, y señaliza la conformidad:
- Gas: conformidad si 45% ≤ valor ≤ 55%
- ZERO: conformidad si -5% ≤ valor ≤ 5%

**Scoring:** +10 por mostrador detectado, +10 por lectura correcta de gas, +10 por lectura correcta de ZERO.

### Fase 4 — Transporte de Equipos

El dron detecta paquetes negros (cubos de 10cm) en bases, lee el QR code (destino A-E), los recoge con gripper (electromagnet), y los entrega en la base correcta.

**Scoring:** +10 por paquete detectado, +10 por recoger, +10 por entrega correcta, -5 por paquete caído.

## Arena

Arena de 8m x 8m (centro en origen, esquinas en ±4m) con red de protección a 4m de altura:

```
  Y=4 ┌──────────────────────────────────────┐
      │  GB1(-1.5,3)      GB3(3,3)          │
      │            GB2(0,2)     ╱            │
      │ SP1(-2,1)  ╱           ╱             │
      │           ╱           ╱              │
      │          ╱  Pipeline ╱               │
      │         ╱   (10m)   ╱                │
      │        ╱           ╱    SP2(2,-3)    │
      │ CB(-3,-3.25)      ╱                  │
  Y=-4└──────────────────────────────────────┘
     X=-4                                   X=4
```

| Elemento | Posición (centro) | Dimensiones | Elevación |
|----------|-------------------|-------------|-----------|
| **Base Costeira** | (-3.0, -3.25) | 2.0m x 1.5m | 0.5m |
| **Suspended Platform 1** | (-2.0, 1.0) | 1.0m x 1.0m pad + 0.5m pier | 1.25m |
| **Suspended Platform 2** | (2.0, -3.0) | 1.0m x 1.0m pad + 0.5m pier | 1.25m |
| **Ground Base 1** | (-1.5, 3.0) | 1.0m x 1.0m | suelo |
| **Ground Base 2** | (0.0, 2.0) | 1.0m x 1.0m | suelo |
| **Ground Base 3** | (3.0, 3.0) | 1.0m x 1.0m | suelo |
| **Pipeline** | diagonal (-3,-4)→(3,4) | Ø300mm, 10m largo | ~0.3m |

Dimensiones de bases según Figura 4 del reglamento:
- **Base Costeira**: rectángulo azul 2m×1.5m, cuadrado amarillo interior 1.5m×1.0m (margen 0.25m), círculo Ø0.8m, cruz 0.5m
- **Bases terrestres/suspensas**: cuadrado azul 1.0m×1.0m, franjas amarillas 5cm, anillo amarillo Ø0.8m, centro azul Ø0.5m, cruz amarilla

## Persistencia del Mapa

El sistema comparte las posiciones descubiertas entre fases y sesiones mediante un archivo JSON en disco:

```
~/petrobras_logs/base_map.json
```

**Flujo completo:**

```
 Fase 1 (mapeo)                     Fase 2/3/4
┌───────────────┐                 ┌─────────────────┐
│ base_mapper   │ ── guarda ──►  │ base_map.json   │
│ vuela patrón  │                │ (disco)         │
│ detecta bases │                └────────┬────────┘
│ confirma pos. │                         │ carga al startup
└───────────────┘                         ▼
                                 ┌─────────────────┐
                                 │ petrobras_manager│
                                 │ usa posiciones   │
                                 │ mapeadas en toda │
                                 │ la misión        │
                                 └─────────────────┘
```

**Mecanismos:**

1. **Guardado automático**: `base_mapper` guarda el mapa a disco cuando termina el mapeo
2. **Carga automática**: `petrobras_manager` lee el archivo al iniciar. Si existe, usa las posiciones mapeadas en TODAS las fases
3. **Republish al startup**: `base_mapper` publica el mapa existente en el topic `/petrobras/base_map` al arrancar
4. **Matching inteligente**: Para Fase 3/4, las posiciones mapeadas se cruzan con las configuradas en YAML por proximidad (nearest-neighbor < 2m)
5. **Fallback a YAML**: Si no hay archivo de mapa, se usan las posiciones del YAML de configuración

**Ejemplo de `base_map.json`:**

```json
{
  "bases": [
    {"x": -1.48, "y": 3.02, "count": 7, "confirmed": true},
    {"x": 0.03, "y": 1.98, "count": 5, "confirmed": true},
    {"x": 3.01, "y": 2.97, "count": 6, "confirmed": true},
    {"x": -1.95, "y": 1.02, "count": 4, "confirmed": true},
    {"x": 2.04, "y": -2.98, "count": 5, "confirmed": true}
  ],
  "total_clusters": 8,
  "confirmed": 5,
  "complete": true,
  "timestamp": "2026-03-01T10:30:15"
}
```

**Uso manual:**

```bash
# Ver el mapa guardado
cat ~/petrobras_logs/base_map.json | python3 -m json.tool

# Borrar mapa para forzar re-mapeo en la próxima Fase 1
rm ~/petrobras_logs/base_map.json

# Fase 1 con mapeo forzado (ignora archivo existente)
# → borrar el archivo antes de lanzar
```

## Dependencias

- `mavros` / `mavros_msgs`
- `cv_bridge`, `sensor_msgs`, `geometry_msgs`
- `python3-opencv`, `python3-numpy`, `python3-pyzbar`

## Logs

Los logs de la misión se guardan en `~/petrobras_logs/mission.log`. El archivo se limpia automáticamente al iniciar cada misión.

```bash
# Ver log en tiempo real
tail -f ~/petrobras_logs/mission.log
```

## Debug Images

| Topic | Nodo | Contenido |
|-------|------|-----------|
| `/petrobras/vision/debug_image` | arena_vision | Bases amarillas, oleoduto, sensores |
| `/petrobras/display/debug_image` | display_reader | Display detectado, dígitos leídos |
| `/petrobras/package/debug_image` | package_handler | Cubo negro, QR code |

```bash
ros2 run rqt_image_view rqt_image_view
```

## Documentación Extendida

| Documento | Contenido |
|-----------|-----------|
| [docs/nodes.md](docs/nodes.md) | Descripción detallada de cada nodo, topics, parámetros |
| [docs/mission_flow.md](docs/mission_flow.md) | Flujo de misión por fase, estados, scoring DRP |
| [docs/mapping.md](docs/mapping.md) | Guía completa de mapeo autónomo (Fase 1) |
| [docs/configuration.md](docs/configuration.md) | Parámetros configurables, posiciones arena |
