# Nodos ROS 2

Descripción detallada de cada nodo del paquete `vlm_mission`.

## mission_manager_node.py

Máquina de estados principal. Gestiona todo el ciclo de vida de la misión: arming, takeoff, navegación, delivery, inspección, landing y scoring.

**Safety features:**
- **RC Safety Switch**: switches en el RC para LAND inmediato (CH7) o RTL (CH8), con prioridad máxima sobre cualquier estado
- Monitoreo de batería (`min_battery_voltage`)
- Timeout de pose (`pose_timeout_seconds`) -- si VIO se pierde, aborta
- Verificación de progreso durante órbita (`orbit_max_position_error`)
- Frame de setpoints configurable (`setpoint_frame_id`)

**Gripper / Package release:**
- Activable/desactivable con `gripper_enabled` (true en todos los modos)
- **Real/HITL**: Envía `MAV_CMD_DO_SET_ACTUATOR` (187) vía MAVROS `CommandLong` al canal configurado
- **SITL**: Spawna un modelo dinámico `dropped_package` que cae por gravedad y remueve la visual del dron
- Sub-estados: opening → confirming → closing → idle
- Tiempos configurables para cada fase
- En misiones individuales 2/3/4, la visual del paquete se remueve del dron al inicio

**Topics publicados:**

| Topic | Tipo | Descripción |
|-------|------|-------------|
| `/vlm/mission_command` | String | Comandos a navigation (NAVIGATE:START, STOP) |
| `/vlm/mission_status` | String | Estado actual: `STATE:X\|MODE:Y\|ALT:Z` |
| `/vlm/score` | String | Scoring JSON con breakdown por categoría |
| `/vlm/centering_on_t1` | Bool | Activa centrado visual sobre delivery marker |
| `/vlm/use_front_camera` | Bool | Cambia QR reader a cámara frontal |
| `/vlm/gripper_state` | String | Estado del gripper: opening, released, closing, closed, idle |

Ver [mission_flow.md](mission_flow.md) para la lista completa de estados.

## navigation_node.py

Control de velocidad y navegación por línea punteada.

**Estados:**

| Estado | Descripción |
|--------|-------------|
| `IDLE` | Sin movimiento |
| `LINE_FOLLOWING` | Sigue la línea punteada central de la calle |
| `MOVING_FORWARD` | Avanza post-giro con corrección de centrado activa |
| `TURNING_AT_CROSSROAD` | Giro in-place hacia la dirección del QR |
| `CENTERING_ON_CROSSROAD` | Centrado sobre QR/línea después del giro |
| `SEARCHING_FOR_LINE` | Busca la línea si se pierde después de un giro |
| `RETURNING_TO_BASE` | Retorno al landing pad (waypoints inversos) |

**Funcionalidades:**
- **Line following**: PID controller con gains configurables (proporcional, derivativo, integral), zona muerta y suavizado
- **Gate avoidance**: Fly-through (amarillo, centrado lateral) y fly-over (rojo, subir/pasar/bajar)
- **Depth avoidance integration**: Recibe comandos de `depth_avoidance_node` para esquivar obstáculos no detectados por color. No sube cuando hay una gate amarilla en fase approaching.
- **Waypoint tracking**: Guarda posiciones periódicamente para retorno por waypoints inversos
- **Crossroad anchoring**: Mantiene posición fija de referencia durante giros para evitar drift lateral
- **Arena bounds check**: Regresa al landing pad si sale del área configurada
- **Deduplicación QR**: Cada QR se lee exactamente una vez (`qr_already_read`)
- **QR fallback por proximidad**: Si `qr_fallback_enabled` y un QR target no existe, detecta llegada por distancia al target conocido

## vision_detector_node.py

Procesamiento visual con OpenCV. Detecta:
- **Línea punteada negra**: Centro de la calle, offset normalizado [-1, +1]
- **Marcador T1** (cruz roja): Offset X/Y para centrado bidimensional
- **Marcador H** (landing pad): Letra H blanca sobre fondo azul
- **QR codes** (pyzbar): Lectura y posición en imagen

**Debug overlay** (`/vlm/vision/debug_image`):
- Compass con orientación N/S/E/W y dirección target
- Estado de misión actual y modo PX4
- Estado de gate/obstáculo
- Panel de scoring (esquina inferior)
- Panel de QR leído
- ROI de detección de línea

## qr_reader_node.py

Lectura dedicada de QR codes con dual camera:
- **Cámara down** (default): QR de navegación en el suelo
- **Cámara frontal**: QR de inspección en torre/edificio (activada por mission_manager)

Rate de detección controlado (default 10 Hz). Usa pyzbar con fallback a OpenCV QR detector.

## obstacle_detector_node.py

Detección de gates de obstáculos desde cámara frontal:
- **Gate amarilla**: Fly-through (pasar por el centro)
- **Gate roja**: Fly-over (subir por encima)

**Features:**
- HSV ranges configurables por YAML
- CLAHE opcional para iluminación variable (real)
- QoS configurable (RELIABLE/BEST_EFFORT)
- Estado publicado en `/vlm/gate_state` con fases: approaching, passing, clearing, none
- Offset lateral publicado en `/vlm/gate_lateral_offset` para centrado
- **Detección de colisión**: cuando el gate ocupa >45% de la imagen (`gate_collision_area_ratio`), se publica `{color}:collision` en `/vlm/obstacle_detected` con penalización de -0.5 pts

## depth_avoidance_node.py

Evasión de obstáculos basada en cámara de profundidad (ZED Mini en real, StereoOV7251 en sim).

Divide la imagen de profundidad en zonas verticales (izquierda, centro, derecha) y publica la distancia mínima por zona más una recomendación de evasión.

**Características:**
- Procesamiento configurable (`processing_rate`, default 10 Hz, 8 Hz en Jetson)
- Umbral de distancia mínima configurable
- Publicación de `Vector3` con distancias por zona en `/vlm/depth_zones`
- Publica recomendación de evasión en `/vlm/depth_avoidance`
- Activable/desactivable vía parámetro `depth_avoidance_enabled` en el navigation node

**Topics publicados:**

| Topic | Tipo | Descripción |
|-------|------|-------------|
| `/vlm/depth_zones` | Vector3 | Distancias mínimas: x=izquierda, y=centro, z=derecha |
| `/vlm/depth_avoidance` | String | Recomendación: `none`, `climb`, `left`, `right` |

## sim_vio_bridge.py

Bridge de odometría para EKF2 fusion:
- **SITL**: Publica odometría de Gazebo a MAVROS
- **Real**: Publica odometría del ZED Mini a MAVROS
- Auto-descubrimiento de topics de odometría
- Frame ID configurable (`output_frame_id`)

## digital_twin_node.py

Nodo de visualización para RViz y opcionalmente gemelo digital en Gazebo.

**Publica markers RViz en tiempo real:**

| Topic | Tipo | Contenido |
|-------|------|-----------|
| `/vlm/rviz/path` | `Path` | Trail de la trayectoria del dron (últimos 2000 puntos) |
| `/vlm/rviz/markers` | `MarkerArray` | Esfera del dron, flecha de velocidad, setpoint target, arena bounds, texto de estado de misión, estado de gates, estado de gripper |
| `/vlm/rviz/setpoint` | `PoseStamped` | Position setpoint actual (hacia dónde navega PX4) |

**Dos modos:**
- **Monitor** (`sync_gazebo: false`): Solo publica markers para RViz
- **Digital Twin** (`sync_gazebo: true`): Sincroniza la pose real del dron a un modelo 3D en Gazebo vía `gz service set_pose`

```bash
# Monitor RViz (junto a cualquier misión SITL/HITL/Real)
ros2 launch vlm_mission vlm_twin_monitor.launch.py

# Digital Twin (sincronizar dron real → modelo Gazebo)
ros2 launch vlm_mission vlm_twin_monitor.launch.py sync_gazebo:=true

# Solo el nodo (sin abrir RViz)
ros2 launch vlm_mission vlm_twin_monitor.launch.py launch_rviz:=false
```

## Viewing Debug Images

| Topic | Node | Contenido |
|-------|------|-----------|
| `/vlm/vision/debug_image` | vision_detector | Línea, T1, H, scoring, compass, mission state, gate state |
| `/vlm/qr_debug_image` | qr_reader | QR detection boxes y texto decodificado |
| `/vlm/obstacle_debug_image` | obstacle_detector | Detecciones de gates con bounding boxes |

```bash
ros2 run rqt_image_view rqt_image_view
```
