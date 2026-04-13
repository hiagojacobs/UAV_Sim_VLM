# VLM Mission Control

Paquete ROS2 de control de misión para la competencia **VLM Air Emergency Service Indoor (Pro)**. Gestiona navegación autónoma por seguimiento de línea, lectura de QR codes, evasión de obstáculos, inspección orbital de targets y scoring automático.

Diseñado para funcionar tanto en **simulación (SITL)** como en **dron real** sin cambiar una sola línea de código -- solo se cambia el archivo de configuración YAML.

## Modos de Operación

| Modo | Launch | Config | Descripción |
|------|--------|--------|-------------|
| **SITL** | `vlm_mission_sitl.launch.py` | `mission_params_sitl.yaml` | Todo simulado (PX4 + cámaras en Gazebo) |
| **HITL** | `vlm_mission_hitl.launch.py` | `mission_params_hitl.yaml` | Cámaras de Gazebo + PX4 en Pixhawk real (sin hélices) |
| **Real** | `vlm_mission_real.launch.py` | `mission_params_real.yaml` | Hardware real (ZED Mini + webcam + Pixhawk) |
| **Challenge** | `vlm_challenge.launch.py` | `mission_params_challenge_sitl.yaml` | Challenges individuales (cone impact, moving pad) |
| **Monitor** | `vlm_twin_monitor.launch.py` | -- | RViz + Digital Twin (ejecutar junto a cualquier modo) |

## Package Structure

```
vlm_mission/
  launch/
    vlm_mission.launch.py              # Launch legacy
    vlm_mission_sitl.launch.py         # Simulación
    vlm_mission_hitl.launch.py         # Hardware In The Loop
    vlm_mission_real.launch.py         # Dron real
    vlm_challenge.launch.py            # Challenges (cone impact, moving pad)
    vlm_twin_monitor.launch.py         # RViz monitor / Digital Twin
  scripts/
    mission_manager_node.py             # Máquina de estados principal
    navigation_node.py                  # Control de velocidad y seguimiento de línea
    vision_detector_node.py             # Detección visual (línea, T1, H, debug overlay)
    qr_reader_node.py                   # Lectura dedicada de QR codes
    obstacle_detector_node.py           # Detección de obstáculos (gates amarillas/rojas)
    challenge_node.py                   # Máquina de estados para challenges individuales
    cone_detector_node.py               # Detección de conos (HSV + PointCloud/depth)
    digital_twin_node.py                # RViz markers + Gazebo sync (gemelo digital)
    sim_vio_bridge.py                   # Bridge VIO (sim odometría o ZED real)
    node_logger.py                      # Logger compartido
  config/
    mission_params_sitl.yaml            # Parámetros para simulación
    mission_params_hitl.yaml            # Parámetros para HITL
    mission_params_real.yaml            # Parámetros para dron real
    mission_params_challenge_sitl.yaml  # Parámetros para challenges (SITL)
    mission_params_challenge_real.yaml  # Parámetros para challenges (dron real)
    vlm_rviz.rviz                      # Configuración RViz preconfigurada
  docs/
    flight_modes.md                     # Modos de vuelo PX4 (Pixhawk 6X)
    gripper_hardware.md                 # Hardware gripper: construcción, cableado, QGC
    mission_flow.md                     # Flujo de misión, estados, scoring
    nodes.md                            # Descripción detallada de cada nodo
    configuration.md                    # Parámetros y configuración SITL/Real
```

## How to Run

### SITL (Simulación)

```bash
# Terminal 1: Lanzar simulación Gazebo
cd ros2_ws
source install/setup.bash
ros2 launch uav_simulator vlm_sim.launch.py world_mode:=arena

# Terminal 2: Lanzar misión (esperar a que PX4 reporte "Ready for takeoff")
cd ros2_ws
colcon build --symlink-install --packages-select vlm_mission
source install/setup.bash
ros2 launch vlm_mission vlm_mission_sitl.launch.py
```

### HITL (Hardware In The Loop)

Prerequisitos:
1. Configurar `SYS_HITL=1` en PX4 (vía QGroundControl)
2. Conectar Pixhawk por USB
3. **Quitar todas las hélices**

```bash
# Terminal 1: Lanzar Gazebo
ros2 launch uav_simulator vlm_sim.launch.py world_mode:=arena

# Terminal 2: Lanzar misión HITL
ros2 launch vlm_mission vlm_mission_hitl.launch.py
# o con puerto serial custom:
ros2 launch vlm_mission vlm_mission_hitl.launch.py fcu_url:=/dev/ttyUSB0:921600
```

### Real (Dron Real)

```bash
ros2 launch vlm_mission vlm_mission_real.launch.py
# Argumentos opcionales:
#   fcu_url:=/dev/ttyACM0:921600
#   down_cam_device:=/dev/video0
#   zed_cam_topic:=/zedm/zed_node/left/image_rect_color
```

### Challenges

Tareas individuales de competencia separadas de la misión principal. Cada challenge tiene su propio mundo Gazebo (`vlm_challenge`) y su propia máquina de estados (`challenge_node.py`).

| Challenge | Descripción | Nodos usados |
|-----------|-------------|--------------|
| **1 - Cone Impact** | Detectar un cono naranja sobre un arco amarillo y volar hacia él para impactarlo | `cone_detector_node` + `challenge_node` |
| **2 - Moving Landing Pad** | Localizar y aterrizar sobre un pad de aterrizaje (H marker) | `vision_detector_node` + `challenge_node` |

#### Challenge 1: Cone Impact (SITL)

```bash
# Terminal 1: Lanzar simulación con mundo challenge
cd ros2_ws
source install/setup.bash
ros2 launch uav_simulator vlm_sim.launch.py world_mode:=challenge

# Terminal 2: Lanzar Challenge 1
cd ros2_ws
source install/setup.bash
ros2 launch vlm_mission vlm_challenge.launch.py challenge_id:=1
```

Flujo de estados:

```
IDLE → FCU_CONNECT → EKF_STAB → ARM → OFFBOARD → CLIMBING
  → WAITING_FOR_CONE (busca cono naranja con cámara frontal)
  → APPROACHING_CONE (navega hacia posición 3D del cono)
  → IMPACTING_CONE (avanza a impact_forward_speed hacia el cono)
  → RETREATING (retrocede retreat_distance metros)
  → LANDING
```

El `cone_detector_node` detecta el cono por filtrado HSV naranja (`H:5-15, S>100, V>100`) y estima su posición 3D usando PointCloud2 o, si no hay pointcloud, por estimación de profundidad basada en el tamaño conocido del cono.

#### Challenge 2: Moving Landing Pad (SITL)

```bash
# Terminal 1: Lanzar simulación con mundo challenge
ros2 launch uav_simulator vlm_sim.launch.py world_mode:=challenge

# Terminal 2: Lanzar Challenge 2
ros2 launch vlm_mission vlm_challenge.launch.py challenge_id:=2
```

Flujo de estados:

```
IDLE → FCU_CONNECT → EKF_STAB → ARM → OFFBOARD → CLIMBING
  → SEARCHING_PAD (busca H marker con cámara inferior)
  → TRACKING_PAD (navega hacia posición del pad)
  → CENTERING_VISUAL (centrado fino por pixel offset del H)
  → DESCENDING (desciende en pasos de descent_step hasta min_landing_altitude)
  → LANDING
```

#### Challenges con Dron Real

```bash
ros2 launch vlm_mission vlm_challenge.launch.py \
    challenge_id:=1 \
    fcu_url:=/dev/ttyACM0:921600 \
    camera_topic:=/zedm/zed_node/left/image_rect_color
```

La configuración real usa `mission_params_challenge_real.yaml` con: `auto_start: false` (requiere trigger manual), `rc_safety_enabled: true`, `min_battery_voltage: 14.0`, rangos HSV más amplios para iluminación real.

#### Argumentos del Launch

| Argumento | Default | Descripción |
|-----------|---------|-------------|
| `challenge_id` | `1` | Número de challenge: `1` = cone impact, `2` = moving landing pad |
| `camera_topic` | `/camera/forward/image_raw` | Topic de cámara para los nodos de detección |
| `fcu_url` | `udp://:14540@` | URL de conexión al FCU (UDP para SITL, serial para real) |
| `launch_rviz` | `true` | Lanzar RViz2 con configuración VLM |

#### Parámetros Clave (Challenge 1)

| Parámetro | Default SITL | Descripción |
|-----------|-------------|-------------|
| `cone_wait_timeout` | `60.0` | Timeout esperando detección del cono (s) |
| `cone_stable_readings` | `5` | Lecturas consecutivas para confirmar cono |
| `impact_altitude_offset` | `0.12` | Offset de altitud al impactar (m) |
| `impact_forward_speed` | `0.5` | Velocidad de avance al impactar (m/s) |
| `retreat_distance` | `1.0` | Distancia de retroceso post-impacto (m) |

#### Parámetros Clave (Challenge 2)

| Parámetro | Default SITL | Descripción |
|-----------|-------------|-------------|
| `pad_search_timeout` | `60.0` | Timeout buscando el pad (s) |
| `switch_to_visual_distance` | `1.0` | Distancia para cambiar a control visual (m) |
| `kp_pixel` | `0.002` | Ganancia proporcional para centrado por pixel |
| `pixel_tolerance` | `10` | Tolerancia en pixeles para considerar centrado |
| `descent_step` | `0.05` | Paso de descenso por iteración (m) |

### Iniciar una Misión

```bash
# Misión completa (T1 → T2 → T3 → T4)
ros2 topic pub --once /vlm/mission_start std_msgs/msg/Bool "{data: true}"

# Misiones individuales
ros2 topic pub --once /vlm/mission_1_start std_msgs/msg/Bool "{data: true}"  # Delivery
ros2 topic pub --once /vlm/mission_2_start std_msgs/msg/Bool "{data: true}"  # Tower
ros2 topic pub --once /vlm/mission_3_start std_msgs/msg/Bool "{data: true}"  # Building
ros2 topic pub --once /vlm/mission_4_start std_msgs/msg/Bool "{data: true}"  # Landing
```

Se puede correr una mision, aterrizar, y arrancar otra sin relanzar los nodos. El estado se resetea automaticamente al iniciar cada run.

### Modo Competencia (Intentos Limitados)

Segun las reglas VLM, cada equipo tiene 3 intentos. El tracking de intentos esta **desactivado por defecto** (practica libre). Se activa con `attempts_enabled: true` en el YAML.

```yaml
# En mission_params_*.yaml
mission_manager:
  ros__parameters:
    attempts_enabled: true   # Activar limite de intentos
    max_attempts: 3          # Intentos disponibles (VLM: 3)
```

Con intentos activados, cada start consume un intento. Despues del ultimo intento, nuevos starts son rechazados.

```bash
# Ver estado de intentos y mejor score
ros2 topic echo /vlm/score

# Reset intentos (solo en IDLE, para re-iniciar competencia)
ros2 topic pub --once /vlm/reset_attempts std_msgs/msg/Bool "{data: true}"
```

**Que se resetea entre runs (siempre, con o sin intentos):**
- Scores (empiezan en 0)
- Posicion de takeoff
- Estado de crossroads, QR leidos, waypoints
- Flags de seguridad (bateria, pose timeout)
- Estado del navigation node (via comando RESET)

**Que se preserva entre intentos (solo con `attempts_enabled: true`):**
- Historial de intentos y scores de cada uno
- Mejor score global
- Contador de intentos

## Mission Flow (VLM Rules)

El dron ejecuta 4 targets secuenciales, navegando por QR codes en el suelo:

```
         ┌─────────┐     ┌──────────┐     ┌──────────┐     ┌──────────┐
         │ T1      │     │ T2       │     │ T3       │     │ T4       │
TAKEOFF─►│Delivery │────►│Tower     │────►│Building  │────►│Return    │──►LAND
         │(aterriza│     │(approach │     │(approach │     │to H      │
         │ + entrega)    │ + órbita)│     │ + órbita)│     │(centra   │
         └─────────┘     └──────────┘     └──────────┘     │ + land)  │
                                                           └──────────┘
```

### Target Details

| Target | Misión | Acción | Scoring |
|--------|--------|--------|---------|
| T1 | Delivery | Centrar sobre cruz roja, hover-release a 0.5m o aterrizar, liberar paquete (gripper), despegar | +5 (dist<20cm), +3 (dist<50cm) |
| T2 | Tower Inspection | Avanzar hacia torre, orbitar 360° leyendo 3 QR de aisladores con cámara frontal | +2 por QR `INSUL_*` leído (max 3) |
| T3 | Building Scan | Avanzar hacia edificio, orbitar 360° leyendo QR de víctimas con cámara frontal | +2 por QR `VICTIM:*` leído |
| T4 | Return & Land | Retorno por cruces inversos, centrar sobre H marker, alinear heading, aterrizar | +2 en pad, -0.5 fuera |

### Mission 1: Delivery + Gripper (Package Release)

Al llegar al QR del cruce T1, el dron centra visualmente sobre la cruz roja y entrega el paquete. Hay dos modos de entrega:

**Modo 1: Hover-release** (`delivery_hover_release: true`, recomendado para dron real)

El dron desciende a 0.5m sin aterrizar, libera el paquete, y sube directamente. No requiere re-armar, lo que ahorra tiempo y evita fallos.

```
CENTERING_ON_T1 ──► HOVERING_OVER_T1 ──► RELEASING_PACKAGE ──► RESUMING_AFTER_DELIVERY
                    (descenso a 0.5m)     (si gripper_enabled)    (climb directo, sin re-arm)
```

**Modo 2: Aterrizaje completo** (`delivery_hover_release: false`, default SITL)

El dron aterriza, libera el paquete, re-arma y despega.

```
CENTERING_ON_T1 ──► LANDING_T1 ──┬──► RELEASING_PACKAGE ──► RESUMING_AFTER_DELIVERY
                                  │    (gripper_enabled=true)
                                  │    ├─ opening  (MAV_CMD, espera 2.5s)
                                  │    ├─ confirming (espera 1.5s)
                                  │    └─ closing  (cierra servo, espera 1s)
                                  │
                                  └──► RESUMING_AFTER_DELIVERY
                                       (gripper_enabled=false, flujo sin gripper)
```

**Hardware necesario** (solo para dron real):
- Servo SG90/MG90S conectado a FMU PWM canal 5-8 de la Pixhawk 6X
- Mecanismo de liberación (gripper impreso 3D o release pin)
- Configurar canal como actuador en QGroundControl (Vehicle Setup > Actuators)

**Configuración**:
- `delivery_hover_release`: `true` para hover-release (real/HITL), `false` para aterrizaje completo (SITL)
- `delivery_hover_altitude`: Altitud de hover para release (default 0.5m, por regla VLM)
- `gripper_enabled`: `true` para ejecutar secuencia de gripper, `false` para release sin servo

### Mission 2/3: Approach + Orbit

Al llegar al QR del cruce (T2 o T3), el dron:
1. **Approach**: Avanza N metros en la dirección de su yaw actual (hacia la torre/edificio)
2. **Orbit**: Inicia una órbita circular alrededor de su posición actual, mirando siempre al centro
3. Durante la órbita, la cámara frontal lee QR codes pegados en la estructura

```
     QR cruce ─── approach (3m) ──── ● centro órbita
     (suelo)                         │
                               ╭─────┼─────╮
                             ╱       │       ╲
                            │    🗼 torre     │  radio = 2m (SITL)
                            │                 │  radio = 1.5m (real)
                             ╲               ╱
                               ╰─────────────╯
```

### Navigation QR Format

Cada QR en el suelo codifica: `DIR_T1,DIR_T2,DIR_T3,DIR_T4,TARGET`

- `DIR_Tn`: Dirección cardinal (N/E/S/W) para llegar al target n
- `TARGET`: 0 = cruce normal, 1-4 = ubicación del target

Ejemplo: `N,E,S,W,0` → cruce normal, ir al Norte para T1, Este para T2, etc.
Ejemplo: `N,E,S,W,2` → este cruce ES el Target 2 (torre eléctrica)

## Nodes

### mission_manager_node.py

Máquina de estados principal. Estados:

| Estado | Descripción |
|--------|-------------|
| `IDLE` | Esperando inicio de misión (acepta nuevo intento si quedan disponibles) |
| `WAITING_FOR_FCU` | Esperando conexión MAVROS |
| `EKF_STABILIZATION` | Esperando estabilización del EKF |
| `ARMING` | Armando motores |
| `TAKEOFF` | Despegue |
| `STREAMING_FOR_OFFBOARD` | Enviando setpoints previos a OFFBOARD |
| `SWITCHING_TO_OFFBOARD` | Cambiando a modo OFFBOARD |
| `FLYING_TO_CROSSROAD` | Navegación activa (line following) |
| `CENTERING_ON_T1` | Centrado visual sobre cruz roja T1 |
| `HOVERING_OVER_T1` | Descenso a 0.5m para hover-release (si `delivery_hover_release=true`) |
| `LANDING_T1` | Aterrizaje sobre T1 (si `delivery_hover_release=false`) |
| `RELEASING_PACKAGE` | Apertura de gripper, liberación del paquete, cierre (si `gripper_enabled`) |
| `RESUMING_AFTER_DELIVERY` | Climb + resume (hover-release) o re-arm + takeoff (landing) |
| `APPROACHING_TOWER` | Avance hacia torre antes de orbitar |
| `INSPECTING_TOWER` | Órbita alrededor de torre (30-45s) |
| `RETURNING_FROM_TOWER` | Retorno al cruce pre-approach (evita colisión con torre) |
| `APPROACHING_BUILDING` | Avance hacia edificio antes de orbitar |
| `SCANNING_BUILDING` | Órbita alrededor de edificio (30-45s) |
| `RETURNING_FROM_BUILDING` | Retorno al cruce pre-approach (evita colisión con edificio) |
| `RETURN_TO_H` | Retorno al landing pad |
| `CENTERING_ON_H` | Centrado sobre H marker |
| `ALIGNING_FOR_TAKEOFF` | Giro al heading de takeoff antes de aterrizar |
| `LANDING` | Aterrizaje final |
| `SAFETY_LAND` | **RC override**: aterrizaje inmediato (AUTO.LAND), prioridad máxima |
| `SAFETY_RTL` | **RC override**: retorno al punto de takeoff + landing |

Safety features:
- **RC Safety Switch** (máxima prioridad): switches en el RC para LAND inmediato o RTL (ver abajo)
- Monitoreo de batería (`min_battery_voltage`)
- Timeout de pose (`pose_timeout_seconds`) -- si VIO se pierde, aborta
- Verificación de progreso durante órbita (`orbit_max_position_error`)
- Frame de setpoints configurable (`setpoint_frame_id`)

Gripper / Package release:
- Activable/desactivable con `gripper_enabled` (false en SITL, true en Real/HITL)
- Envía `MAV_CMD_DO_SET_ACTUATOR` (187) vía MAVROS `CommandLong` al canal configurado
- Sub-estados: opening → confirming → closing → idle
- Tiempos configurables para cada fase (`gripper_open_wait_seconds`, `gripper_confirm_seconds`)

Topics publicados:

| Topic | Tipo | Descripción |
|-------|------|-------------|
| `/vlm/mission_command` | String | Comandos a navigation (NAVIGATE:START, STOP, RESET) |
| `/vlm/mission_status` | String | Estado actual: `STATE:X\|MODE:Y\|ALT:Z` |
| `/vlm/score` | String | Scoring JSON con breakdown por categoría + historial de intentos |
| `/vlm/centering_on_t1` | Bool | Activa centrado visual sobre delivery marker |
| `/vlm/use_front_camera` | Bool | Cambia QR reader a cámara frontal |
| `/vlm/gripper_state` | String | Estado del gripper: opening, released, closing, closed, idle |

### navigation_node.py

Control de velocidad y navegación por línea punteada.

Estados:

| Estado | Descripción |
|--------|-------------|
| `IDLE` | Sin movimiento |
| `LINE_FOLLOWING` | Sigue la línea punteada central de la calle |
| `MOVING_FORWARD` | Avanza post-giro con corrección de centrado activa |
| `TURNING_AT_CROSSROAD` | Giro in-place hacia la dirección del QR |
| `CENTERING_ON_CROSSROAD` | Centrado sobre QR/línea después del giro |
| `SEARCHING_FOR_LINE` | Busca la línea si se pierde después de un giro |
| `RETURNING_TO_BASE` | Retorno al landing pad (waypoints inversos) |

Funcionalidades:
- **Line following**: PD controller con gains configurables
- **Gate avoidance**: Fly-through (amarillo, centrado lateral) y fly-over (rojo, subir/pasar/bajar)
- **Waypoint tracking**: Guarda posiciones periódicamente para retorno por waypoints inversos
- **Arena bounds check**: Regresa al landing pad si sale del área configurada
- **Deduplicación QR**: Cada QR se lee exactamente una vez (`qr_already_read`)

### vision_detector_node.py

Procesamiento visual con OpenCV. Detecta:
- **Línea punteada negra**: Centro de la calle, offset normalizado [-1, +1]
- **Marcador T1** (cruz roja): Offset X/Y para centrado bidimensional
- **Marcador H** (landing pad): Letra H blanca sobre fondo azul
- **QR codes** (pyzbar): Lectura y posición en imagen

Debug overlay (`/vlm/vision/debug_image`):
- Compass con orientación N/S/E/W y dirección target
- Estado de misión actual y modo PX4
- Estado de gate/obstáculo
- Panel de scoring (esquina inferior)
- Panel de QR leído
- ROI de detección de línea

### qr_reader_node.py

Lectura dedicada de QR codes con dual camera:
- **Cámara down** (default): QR de navegación en el suelo
- **Cámara frontal**: QR de inspección en torre/edificio (activada por mission_manager)

Rate de detección controlado (default 10 Hz). Usa pyzbar con fallback a OpenCV QR detector.

### obstacle_detector_node.py

Detección de gates de obstáculos desde cámara frontal:
- **Gate amarilla**: Fly-through (pasar por el centro)
- **Gate roja**: Fly-over (subir por encima)

Features:
- HSV ranges configurables por YAML
- CLAHE opcional para iluminación variable (real)
- QoS configurable (RELIABLE/BEST_EFFORT)
- Estado publicado en `/vlm/gate_state` con fases: approaching, passing, clearing, none
- Offset lateral publicado en `/vlm/gate_lateral_offset` para centrado
- **Detección de colisión**: cuando el gate ocupa >45% de la imagen (`gate_collision_area_ratio`), se publica evento de colisión con penalización de -0.5 pts

### sim_vio_bridge.py

Bridge de odometría para EKF2 fusion:
- **SITL**: Publica odometría de Gazebo a MAVROS
- **Real**: Publica odometría del ZED Mini a MAVROS
- Auto-descubrimiento de topics de odometría
- Frame ID configurable (`output_frame_id`)

### digital_twin_node.py

Nodo de visualización para RViz y opcionalmente gemelo digital en Gazebo.

Publica markers RViz en tiempo real:

| Topic | Tipo | Contenido |
|-------|------|-----------|
| `/vlm/rviz/path` | `Path` | Trail de la trayectoria del dron (últimos 2000 puntos) |
| `/vlm/rviz/markers` | `MarkerArray` | Esfera del dron, flecha de velocidad, setpoint target, arena bounds, texto de estado de misión, estado de gates, estado de gripper |
| `/vlm/rviz/setpoint` | `PoseStamped` | Position setpoint actual (hacia dónde navega PX4) |

Dos modos:
- **Monitor** (`sync_gazebo: false`): Solo publica markers para RViz. Se ejecuta junto a cualquier misión.
- **Digital Twin** (`sync_gazebo: true`): Además sincroniza la pose real del dron a un modelo 3D en Gazebo vía `gz service set_pose`.

```bash
# Monitor RViz (junto a cualquier misión SITL/HITL/Real)
ros2 launch vlm_mission vlm_twin_monitor.launch.py

# Digital Twin (sincronizar dron real → modelo Gazebo)
ros2 launch vlm_mission vlm_twin_monitor.launch.py sync_gazebo:=true

# Solo el nodo (sin abrir RViz)
ros2 launch vlm_mission vlm_twin_monitor.launch.py launch_rviz:=false

# Arena real (sin bounds pre-definidos)
ros2 launch vlm_mission vlm_twin_monitor.launch.py arena_x_min:=0 arena_x_max:=0 arena_y_min:=0 arena_y_max:=0
```

Visualización en RViz:

```
┌──────────────────────────────────────────────┐
│  ╭── arena bounds (línea verde) ──╮          │
│  │                                │  ┌─────┐ │
│  │     ● setpoint (cubo rosa)     │  │Debug│ │
│  │     ↑                          │  │Image│ │
│  │ ◄───●───► flecha velocidad     │  │     │ │
│  │  ╰──trail azul (path)──╮       │  └─────┘ │
│  │                        ╰───╮   │          │
│  │   APPROACHING_TOWER        │   │          │
│  │   Nav: LINE_FOLLOWING      │   │          │
│  │   Score: 12                │   │          │
│  ╰────────────────────────────╯   │          │
└──────────────────────────────────────────────┘
```

## Diferencias SITL vs Real

| Aspecto | SITL | Real |
|---------|------|------|
| QoS cámaras | RELIABLE | BEST_EFFORT |
| Visión adaptativa | OFF | CLAHE + adaptive threshold |
| Batería | Deshabilitada (0.0V) | Monitoreada (14.0V min) |
| Velocidad máxima | 2.0 m/s | 1.0 m/s |
| Coordenadas arena | Pre-definidas | Dinámicas (0,0 = takeoff) |
| EKF estabilización | 12s | 15s |
| Órbita tower | r=2.0m, 30s | r=1.5m, 45s |
| Gate avoidance | Configurable | Activado |
| Gate colisión | -0.5 pts (area ratio > 45%) | -0.5 pts |
| Delivery mode | Aterrizaje completo | Hover-release a 0.5m |
| Debug visual | Habilitado | Deshabilitado (CPU) |
| Gripper | Deshabilitado | Habilitado (servo FMU) |
| RC Safety Switch | Deshabilitado | Habilitado (CH7=LAND, CH8=RTL) |

## Viewing Debug Images

| Topic | Node | Contenido |
|-------|------|-----------|
| `/vlm/vision/debug_image` | vision_detector | Línea, T1, H, scoring, compass, mission state, gate state |
| `/vlm/qr_debug_image` | qr_reader | QR detection boxes y texto decodificado |
| `/vlm/obstacle_debug_image` | obstacle_detector | Detecciones de gates con bounding boxes |

```bash
ros2 run rqt_image_view rqt_image_view
```

## Scoring (VLM Rules FA-3 / FA-7)

| Categoría | Puntos | Ka |
|-----------|--------|----|
| Navigation | +3 por destino alcanzado, -1 por penalización | 9 |
| Gates | +2 por gate pasado correctamente, -0.5 por colisión | 9 |
| Delivery | +5 (dist < 20cm), +3 (dist < 50cm) | 9 |
| Tower QR | +2 por QR `INSUL_*` leído (max 3: A, B, C) | 9 |
| Building QR | +2 por QR `VICTIM:*` leído | 9 |
| Landing | +2 en pad, -0.5 fuera de pad | 9 |

Fórmula: `Total = Σ(Si × Kai)`

El score se publica en `/vlm/score` como JSON y se muestra en el debug overlay.

### Intentos (Attempts)

Cada equipo tiene 3 intentos (configurable con `max_attempts`). Al finalizar cada intento se publica en `/vlm/score`:

```json
{
  "attempt": 2,
  "max_attempts": 3,
  "remaining": 1,
  "best_total": 45,
  "history": [
    {"attempt": 1, "mode": "mission_3", "scores": {"navigation": 3, ...}, "total": 20},
    {"attempt": 2, "mode": "full", "scores": {"navigation": 9, ...}, "total": 45}
  ]
}
```

El mejor `total` de cualquier intento es el score oficial del equipo.

## RC Safety Switch (Parada de Emergencia)

El piloto puede activar un switch en su control RC para forzar el aterrizaje o retorno del dron, sin importar el estado de la misión. Esta orden tiene **prioridad máxima**: supera batería baja, pose timeout y cualquier estado de misión.

```
Prioridad (alta → baja):
  1. RC SAFETY LAND   (CH7 > 1500)  → AUTO.LAND inmediato
  2. RC SAFETY RTL    (CH8 > 1500)  → volver al punto de takeoff y aterrizar
  3. Batería baja                   → AUTO.LAND
  4. Pose timeout                   → AUTO.LAND
  5. Misión normal
```

**Comportamiento:**

| Switch | Acción | Detalle |
|--------|--------|---------|
| **LAND** (CH7) | Aterriza donde está | PX4 cambia a `AUTO.LAND`, desciende a velocidad segura. Irreversible. |
| **RTL** (CH8) | Vuela al punto de despegue y aterriza | Navega en OFFBOARD al punto (x,y) guardado al armar, luego `AUTO.LAND`. Si se activa LAND durante RTL, aterriza inmediatamente. |

**Configuración del RC:**

En QGroundControl, mapear dos switches de 2 posiciones:
- **Switch LAND** → Canal 7 (off=1000, on=2000)
- **Switch RTL** → Canal 8 (off=1000, on=2000)

El umbral de activación es configurable (`rc_switch_pwm_threshold`, default 1500).

**Notas:**
- En SITL (`rc_safety_enabled: false`) el safety switch está deshabilitado -- no hay RC físico
- El punto de takeoff se guarda automáticamente al armar los motores
- Si no se guardó takeoff (error), RTL usa `landing_pad_x/y` del YAML como fallback
- LAND siempre tiene prioridad sobre RTL (si ambos están activos, aterriza donde está)

## Hardware: Gripper para Liberación de Paquete

Guía completa de construcción, cableado, configuración QGC y pruebas del mecanismo de liberación.

> **Documentación completa**: [docs/gripper_hardware.md](docs/gripper_hardware.md)

## Key Parameters (mission_params_*.yaml)

### mission_manager
| Parámetro | Descripción | SITL | Real |
|-----------|-------------|------|------|
| `target_altitude` | Altitud de vuelo (m) | 1.5 | 1.5 |
| `tower_approach_distance` | Distancia approach antes de orbitar (m) | 3.0 | 2.5 |
| `tower_inspect_radius` | Radio de órbita (m) | 2.0 | 1.5 |
| `tower_inspect_duration` | Duración de órbita (s) | 30.0 | 45.0 |
| `orbit_max_position_error` | Error máximo antes de pausar órbita (m) | 1.5 | 1.5 |
| `setpoint_frame_id` | Frame TF para setpoints | map | map |
| `min_battery_voltage` | Voltaje mínimo batería (V, 0=deshabilitado) | 0.0 | 14.0 |
| `delivery_hover_release` | Hover-release a 0.5m (sin aterrizar ni re-armar) | false | true |
| `delivery_hover_altitude` | Altitud de hover para release (m) | 0.5 | 0.5 |
| `gripper_enabled` | Habilitar liberación de paquete con servo | false | true |
| `gripper_actuator_index` | Canal del actuador PX4 (1-6) | 1 | 1 |
| `gripper_open_value` | Valor normalizado para abrir (0.0-1.0) | 1.0 | 1.0 |
| `gripper_close_value` | Valor normalizado para cerrar (0.0-1.0) | 0.0 | 0.0 |
| `gripper_open_wait_seconds` | Tiempo para que el servo abra (s) | 2.0 | 2.5 |
| `gripper_confirm_seconds` | Tiempo de confirmación post-apertura (s) | 1.0 | 1.5 |
| `attempts_enabled` | Activar limite de intentos (competencia) | false | false |
| `max_attempts` | Intentos disponibles (solo si `attempts_enabled: true`) | 3 | 3 |
| `rc_safety_enabled` | Habilitar safety switch por RC | false | true |
| `rc_land_channel` | Canal RC para LAND inmediato (1-18) | 7 | 7 |
| `rc_rtl_channel` | Canal RC para RTL a punto de takeoff (1-18) | 8 | 8 |
| `rc_switch_pwm_threshold` | Umbral PWM para considerar switch activo | 1500 | 1500 |

### navigation
| Parámetro | Descripción | SITL | Real |
|-----------|-------------|------|------|
| `line_follow_speed` | Velocidad forward (m/s) | 0.3 | 0.4 |
| `line_centering_gain` | Gain PD para centrado de línea | 1.5 | 3.0 |
| `twist_linear_max` | Velocidad lineal máxima (m/s) | 2.0 | 1.0 |
| `gate_fly_over_extra_alt` | Altitud extra para fly-over (m) | 0.8 | 0.8 |
| `gate_fly_through_speed` | Velocidad para pasar por gate amarilla (m/s) | 0.35 | 0.3 |

## Documentación Extendida

Documentación detallada en la carpeta `docs/`:

| Documento | Contenido |
|-----------|-----------|
| [docs/flight_modes.md](docs/flight_modes.md) | Modos de vuelo PX4 (Position, Altitude, Offboard, etc.), parámetros indoor, nuevos modos (Position Slow, Altitude Cruise) |
| [docs/gripper_hardware.md](docs/gripper_hardware.md) | Hardware gripper: opciones de mecanismo, cableado Pixhawk 6X, configuración QGC, pruebas paso a paso, troubleshooting |
| [docs/mission_flow.md](docs/mission_flow.md) | Flujo completo de misión, estados de la máquina de estados, scoring VLM, approach + orbit |
| [docs/nodes.md](docs/nodes.md) | Descripción detallada de cada nodo ROS 2, topics publicados, funcionalidades |
| [docs/configuration.md](docs/configuration.md) | Parámetros configurables, diferencias SITL vs Real, modos de operación, RC safety switch |
