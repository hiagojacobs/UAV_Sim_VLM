# Nodos ROS 2

Descripción detallada de cada nodo del paquete `petrobras_mission`.

## petrobras_manager.py

Máquina de estados principal. Gestiona el ciclo completo de la misión: arming, takeoff, offboard, las 4 fases de la competencia, scoring y landing.

La secuencia de startup (IDLE → FCU → POSITION → EKF → ARM → TAKEOFF → OFFBOARD) es reutilizada directamente del `vlm_mission/mission_manager_node.py`.

**Inicio de misión:**
- `auto_start: true` (SITL): arranca automáticamente al lanzar el nodo
- `auto_start: false` (HITL/Real): espera pub en `/petrobras/mission_start` o `/petrobras/phase_N_start`
- Los topics `/petrobras/phase_N_start` (N=1-4) permiten seleccionar la fase al momento de iniciar, haciendo override del `active_phase` configurado en el YAML

**Safety features:**
- Monitoreo de batería (`min_battery_voltage`, 0 = deshabilitado)
- Timeout de pose (`pose_timeout_seconds`) — si VIO se pierde, aborta con AUTO.LAND
- Timeout de fase (`phase_timeout`, 600s = 10 minutos según reglas DRP)

**Gripper / Package transport (Fase 4):**
- Activable/desactivable con `gripper_enabled`
- Envía `MAV_CMD_DO_SET_ACTUATOR` (187) vía MAVROS `CommandLong`
- Canal configurable (`gripper_actuator_index`)

**Topics publicados:**

| Topic | Tipo | Descripción |
|-------|------|-------------|
| `/petrobras/nav_command` | String | Comandos a navegación: GOTO, HOVER, LAND, TAKEOFF, PIPELINE_FOLLOW, STOP |
| `/petrobras/phase_command` | String | Comandos a nodos de visión: PIPELINE_FOLLOW:START/STOP, DISPLAY_READ:START/ZERO, PACKAGE_DETECT:START, SIGNAL:CONFORME/NAO_CONFORME, SIGNAL_DEFECT |
| `/petrobras/mission_status` | String | Estado actual: `STATE:X\|MODE:Y\|ALT:Z` |
| `/petrobras/score` | String | Scoring JSON con breakdown por categoría |
| `/petrobras/mission_start` | Bool | Señal de inicio de misión |
| `/mavros/setpoint_position/local` | PoseStamped | Setpoints de posición para PX4 (startup/takeoff) |

**Topics suscritos:**

| Topic | Tipo | Descripción |
|-------|------|-------------|
| `/petrobras/mission_start` | Bool | Trigger de inicio (usa `active_phase` configurado) |
| `/petrobras/phase_1_start` | Bool | Iniciar Fase 1 directamente (override `active_phase`) |
| `/petrobras/phase_2_start` | Bool | Iniciar Fase 2 directamente |
| `/petrobras/phase_3_start` | Bool | Iniciar Fase 3 directamente |
| `/petrobras/phase_4_start` | Bool | Iniciar Fase 4 directamente |
| `/mavros/state` | State | Estado MAVROS (connected, armed, mode) |
| `/mavros/local_position/pose` | PoseStamped | Pose del dron |
| `/mavros/battery` | BatteryState | Voltaje de batería |
| `/petrobras/nav/reached_waypoint` | Bool | Waypoint alcanzado |
| `/petrobras/nav/landed` | Bool | Confirmación de aterrizaje |
| `/petrobras/vision/sensor_detected` | String | Sensor rojo/verde detectado |
| `/petrobras/display/gas_value` | Float32 | Lectura de gas del display |
| `/petrobras/display/zero_value` | Float32 | Lectura de ZERO del display |
| `/petrobras/package/destination` | String | Destino del paquete (A-E) |
| `/petrobras/package/picked_up` | Bool | Paquete recogido |
| `/petrobras/package/delivered` | Bool | Paquete entregado |

Ver [mission_flow.md](mission_flow.md) para la lista completa de estados y transiciones.

## petrobras_nav.py

Navegación 3D por waypoints con control PD de posición. A diferencia de VLM (line following), Petrobras requiere navegación libre en espacio 3D.

**Comandos (recibidos en `/petrobras/nav_command`):**

| Comando | Formato | Acción |
|---------|---------|--------|
| `GOTO` | `GOTO:x,y,z` | Volar al waypoint (x,y,z) con control PD |
| `HOVER` | `HOVER` | Mantener posición actual |
| `LAND` | `LAND:x,y,z` | Descender a (x,y,z), publicar landed al llegar al suelo |
| `TAKEOFF` | `TAKEOFF:alt` | Subir a altitud `alt` |
| `PIPELINE_FOLLOW` | `PIPELINE_FOLLOW` | Seguir oleoduto usando offset lateral de arena_vision |
| `STOP` | `STOP` | Velocidad cero, idle |

**Estados:**

| Estado | Descripción |
|--------|-------------|
| `IDLE` | Sin movimiento |
| `NAVIGATING_TO_WAYPOINT` | Volando hacia un waypoint con PD controller |
| `HOVERING` | Manteniendo posición fija |
| `DESCENDING_TO_LAND` | Descendiendo con centrado lateral sobre base |
| `LANDED` | En el suelo |
| `ASCENDING` | Subiendo a altitud de crucero |
| `FOLLOWING_PIPELINE` | Siguiendo oleoduto con corrección lateral |

**Control:**
- **PD de posición**: `position_p_gain` y `position_d_gain` para XY, `altitude_p_gain` para Z
- **Yaw hacia target**: Gira automáticamente hacia el waypoint destino
- **Landing con centrado**: Mantiene centrado XY sobre base antes de descender
- **Pipeline following**: Avanza a velocidad fija con corrección lateral basada en visión

**Topics publicados:**

| Topic | Tipo | Descripción |
|-------|------|-------------|
| `/mavros/setpoint_velocity/cmd_vel_unstamped` | Twist | Velocidad comandada |
| `/petrobras/nav/state` | String | Estado de navegación actual |
| `/petrobras/nav/reached_waypoint` | Bool | Waypoint alcanzado (tolerancia XY+Z) |
| `/petrobras/nav/landed` | Bool | Confirmación de aterrizaje (alt < threshold) |

## base_mapper.py

Nodo de mapeo autónomo de bases para la Fase 1. Las posiciones de las bases son desconocidas según las reglas de competencia; este nodo las descubre volando un patrón de búsqueda serpentina y proyectando las detecciones de visión a coordenadas del mundo.

**Pipeline de mapeo:**
1. Recibe comando `MAPPING:START` del `petrobras_manager`
2. Genera waypoints en patrón serpentina (lawnmower) cubriendo el arena
3. Navega cada waypoint usando `/petrobras/nav_command`
4. Recibe centroides de bases detectadas desde `arena_vision` (`/petrobras/vision/base_centroid`)
5. Proyecta centroides 2D a coordenadas 3D del mundo (modelo pinhole + pose del dron)
6. Agrupa detecciones con clustering por distancia (radio configurable)
7. Confirma bases con mínimo de detecciones requeridas
8. Publica mapa de bases confirmadas y señal de completado

**Proyección cámara→mundo:**
- Usa modelo pinhole con HFoV de la cámara y altura del dron
- Convierte offset normalizado en imagen a offset métrico
- Rota por yaw del dron para obtener coordenadas ENU del mundo
- Parámetros `flip_x`/`flip_y` para ajustar orientación de ejes de cámara

**Topics publicados:**

| Topic | Tipo | Descripción |
|-------|------|-------------|
| `/petrobras/base_map` | String | Mapa JSON de bases confirmadas `[{x, y, count, confirmed}]` |
| `/petrobras/mapping/complete` | Bool | Señal de mapeo completado |
| `/petrobras/mapping/status` | String | Estado JSON: waypoints visitados, bases encontradas |
| `/petrobras/nav_command` | String | Comandos GOTO para waypoints de búsqueda |

**Topics suscritos:**

| Topic | Tipo | Descripción |
|-------|------|-------------|
| `/mavros/local_position/pose` | PoseStamped | Pose del dron (para proyección) |
| `/petrobras/vision/base_centroid` | String | Centroides de bases: `cx,cy,area,w,h;...` |
| `/petrobras/phase_command` | String | Comando `MAPPING:START` para iniciar |
| `/petrobras/nav/reached_waypoint` | Bool | Avanza al siguiente waypoint de búsqueda |

**Parámetros clave:**

| Parámetro | Descripción | Default SITL |
|-----------|-------------|-------------|
| `camera_hfov_rad` | Campo de visión horizontal (rad) | 1.3963 (80°) |
| `merge_radius` | Radio de merge entre clusters (m) | 1.5 |
| `min_detections_to_confirm` | Detecciones mínimas para confirmar base | 3 |
| `search_altitude` | Altitud de vuelo durante mapeo (m) | 2.5 |
| `arena_x_min` / `arena_x_max` | Límites X del patrón de búsqueda | -3.5 / 3.5 |
| `arena_y_min` / `arena_y_max` | Límites Y del patrón de búsqueda | -3.5 / 3.5 |
| `search_spacing` | Separación entre pasadas (m) | 2.0 |
| `mapping_timeout` | Timeout máximo del mapeo (s) | 180.0 |
| `map_file_path` | Ruta del archivo JSON para persistencia | `~/petrobras_logs/base_map.json` |

**Persistencia cross-fase:**

El mapa confirmado se guarda automáticamente a disco (`map_file_path`) al completar el mapeo. Al arrancar, si el archivo existe, se publica inmediatamente en `/petrobras/base_map`. Esto permite que `petrobras_manager` cargue posiciones descubiertas en una sesión anterior y las use en Fase 2/3/4 sin re-mapear. Para forzar un re-mapeo, borrar `~/petrobras_logs/base_map.json`.

## arena_vision.py

Detección visual con OpenCV para el arena Petrobras. Procesa imágenes de la cámara inferior (downward).

**Detecciones:**

| Detector | Método | Publicación |
|----------|--------|-------------|
| **Bases (faixas amarelas)** | HSV yellow filter + contour → centroid offset | `/petrobras/vision/base_detected` (Bool), `/petrobras/vision/base_offset` (Float32) |
| **Oleoduto (tubo laranja)** | HSV orange filter + contour → lateral offset | `/petrobras/vision/pipeline_detected` (Bool), `/petrobras/vision/pipeline_offset` (Float32) |
| **Sensores (cuadrados 5cm)** | HSV red/green filter + contour aspect ratio | `/petrobras/vision/sensor_detected` (String: `color:cx,cy`) |

**Modos de operación** (controlado por `/petrobras/phase_command`):
- `idle`: solo detecta bases (para aterrizaje)
- `pipeline`: detecta bases + oleoduto + sensores
- `base_landing`: detecta bases (para aterrizaje de precisión)
- `general`: detección completa

**Detección de rojo** usa dos rangos de hue (0-10 y 170-180) para manejar el wrap-around de H en HSV.

**Debug image** (`/petrobras/vision/debug_image`): contornos de bases (amarillo), oleoduto (naranja), sensores (rojo/verde), modo activo.

## display_reader.py

Lector de displays digitales de gas (Fase 3). Lee mostradores de 7 segmentos con dos valores: porcentaje de gas CH4 y ajuste de ZERO.

**Pipeline de procesamiento:**
1. Detectar rectángulo blanco (display label de 11cm x 11cm) en imagen
2. Encontrar 4 esquinas y corregir perspectiva
3. Dividir en región superior (gas) e inferior (ZERO)
4. Binarizar con threshold configurable
5. Segmentar dígitos individuales por contornos
6. Reconocer cada dígito muestreando 7 regiones (segmentos)
7. Comparar con patrones de 7 segmentos (0-9) por distancia Hamming
8. Publicar valor numérico parseado

**Modos** (controlado por `/petrobras/phase_command`):
- `DISPLAY_READ:START` → lee valor de gas (región superior)
- `DISPLAY_READ:ZERO` → lee ajuste de ZERO (región inferior)

**Topics publicados:**

| Topic | Tipo | Descripción |
|-------|------|-------------|
| `/petrobras/display/detected` | Bool | Display encontrado en imagen |
| `/petrobras/display/gas_value` | Float32 | Valor de gas leído |
| `/petrobras/display/zero_value` | Float32 | Valor de ZERO leído |
| `/petrobras/display/debug_image` | Image | Debug overlay |

## package_handler.py

Detección y manejo de paquetes para transporte (Fase 4). Detecta cubos negros de 10cm, lee QR codes con destino (A-E), y coordina con gripper para pickup/delivery.

**Pipeline:**
1. Detectar cubo negro por threshold en escala de grises + contorno cuadrado
2. Extraer ROI del cubo
3. Leer QR code con pyzbar (fallback: OpenCV QRCodeDetector)
4. Parsear letra de destino (A-E)
5. Publicar destino para que el manager coordine transporte

**Topics publicados:**

| Topic | Tipo | Descripción |
|-------|------|-------------|
| `/petrobras/package/detected` | Bool | Paquete detectado |
| `/petrobras/package/destination` | String | Letra destino (A-E) |
| `/petrobras/package/picked_up` | Bool | Confirmación de pickup |
| `/petrobras/package/delivered` | Bool | Confirmación de delivery |
| `/petrobras/package/debug_image` | Image | Debug overlay |

## node_logger.py

Logger compartido con salida colorizada en consola y escritura a archivo. Copia adaptada de `vlm_mission/node_logger.py`.

- Directorio de log: `~/petrobras_logs/`
- Archivo: `~/petrobras_logs/mission.log`
- Se limpia automáticamente al iniciar la misión (desde el launch file)
- Timestamps ISO, sin códigos ANSI en el archivo

```python
from node_logger import NodeLogger
log = NodeLogger("MiNodo", "cyan")
log.info("mensaje")
log.warn("alerta")
log.error("error")
log.info("frecuente", throttle=1.0)  # max 1 vez por segundo
```

## vio_bridge.py

VIO Bridge que convierte odometría (Gazebo en SITL o ZED Mini en real) a `vision_pose/pose` de MAVROS para fusión EKF en PX4.

- **SITL/HITL**: suscribe a odometría de Gazebo (QoS RELIABLE)
- **Real**: suscribe a `/zedm/zed_node/odom` (QoS BEST_EFFORT)
- Auto-discovery de topics de odometría si el topic configurado no responde
- Sanitización de poses y quaterniones antes de enviar a MAVROS
- Publica también `vision_speed/send` (TwistStamped) para velocidad

| Parámetro | Descripción | Default |
|-----------|-------------|---------|
| `mavros_namespace` | Namespace de MAVROS | `/mavros` |
| `odometry_topic` | Topic de odometría fuente | `/model/x500_vlm_0/odometry` |
| `output_frame_id` | Frame ID de salida | `odom` |
| `odom_qos_reliable` | QoS RELIABLE para odometría | `true` |

## Componentes Basados en vlm_mission

Este paquete es **autosuficiente** (no requiere `vlm_mission` para ejecutar).
Los siguientes componentes fueron originalmente basados en patrones de `vlm_mission`:

| Componente | Fuente original | Adaptación |
|------------|----------------|------------|
| Secuencia startup (arm/takeoff/offboard) | `mission_manager_node.py` | Adaptada a 4 fases |
| Interface MAVROS (cmd_vel, services) | `navigation_node.py` | Navegación 3D waypoint |
| HSV color detection (OpenCV) | `vision_detector_node.py` | Detección arena Petrobras |
| QR code reading (pyzbar) | `qr_reader_node.py` | Lectura destino paquetes |
| Gripper control (MAV_CMD 187) | `mission_manager_node.py` | Transporte equipos |
| Logging | `node_logger.py` | Copia adaptada (~/petrobras_logs/) |
| VIO Bridge | `sim_vio_bridge.py` | Copia propia (`vio_bridge.py`) |
| Simulación (worlds, models) | `uav_simulator` | Usado tal cual |
