# Configuración y Parámetros

Todos los parámetros se configuran en archivos YAML. El mismo código funciona en simulación y dron real -- solo se cambia el YAML.

## Modos de Operación

| Modo | Launch | Config | Descripción |
|------|--------|--------|-------------|
| **SITL** | `vlm_mission_sitl.launch.py` | `mission_params_sitl.yaml` | Todo simulado (PX4 + cámaras en Gazebo) |
| **HITL** | `vlm_mission_hitl.launch.py` | `mission_params_hitl.yaml` | Cámaras de Gazebo + PX4 en Pixhawk real (requiere Gazebo Classic, ver nota) |
| **Real** | `vlm_mission_real.launch.py` | `mission_params_real.yaml` | Hardware real (ZED Mini + webcam + Pixhawk) |
| **Jetson** | `vlm_mission_jetson.launch.py` | `mission_params_jetson.yaml` | Jetson Orin Nano (ARM64) con optimizaciones de CPU/memoria |
| **Monitor** | `vlm_twin_monitor.launch.py` | -- | RViz + Digital Twin (ejecutar junto a cualquier modo) |

## Diferencias SITL vs Real

| Aspecto | SITL | Real |
|---------|------|------|
| QoS cámaras | RELIABLE | BEST_EFFORT |
| Visión adaptativa | OFF | CLAHE + adaptive threshold |
| Batería | Deshabilitada (0.0V) | Monitoreada (10.8V min, 3S LiPo) |
| Velocidad máxima | 2.0 m/s | 1.0 m/s |
| Coordenadas arena | Pre-definidas | Dinámicas (0,0 = takeoff) |
| EKF estabilización | 12s | 15s |
| Órbita tower | r=2.0m, 30s | r=1.5m, 45s |
| Gate avoidance | Configurable | Activado |
| Gate colisión | -0.5 pts (area ratio > 45%) | -0.5 pts |
| Delivery mode | Hover-release a 0.5m (caja cae en Gazebo) | Hover-release a 0.5m |
| Debug visual | Habilitado | Deshabilitado (CPU) |
| Gripper | Habilitado (drop visual en Gazebo) | Habilitado (servo FMU) |
| Paquete visual | Link `package_link` en modelo del dron | Paquete físico con servo |

## Parámetros Clave

### mission_manager

| Parámetro | Descripción | SITL | Real |
|-----------|-------------|------|------|
| `target_altitude` | Altitud de vuelo (m) | 1.5 | 1.5 |
| `tower_approach_distance` | Distancia approach antes de orbitar (m) | 3.0 | 2.5 |
| `tower_inspect_radius` | Radio de órbita (m) | 2.0 | 1.5 |
| `tower_inspect_duration` | Duración de órbita (s) | 30.0 | 45.0 |
| `orbit_max_position_error` | Error máximo antes de pausar órbita (m) | 1.5 | 1.5 |
| `setpoint_frame_id` | Frame TF para setpoints | map | map |
| `min_battery_voltage` | Voltaje mínimo batería (V, 0=deshabilitado) | 0.0 | 10.8 (3S LiPo) |
| `delivery_hover_release` | Hover-release a 0.5m (sin aterrizar ni re-armar) | true | true |
| `delivery_hover_altitude` | Altitud de hover para release (m) | 0.5 | 0.5 |
| `gripper_enabled` | Habilitar liberación de paquete (SITL: spawn visual, Real: servo) | true | true |
| `gripper_actuator_index` | Canal del actuador PX4 (1-6) | 1 | 1 |
| `gripper_open_value` | Valor normalizado para abrir (0.0-1.0) | 1.0 | 1.0 |
| `gripper_close_value` | Valor normalizado para cerrar (0.0-1.0) | 0.0 | 0.0 |
| `gripper_open_wait_seconds` | Tiempo para que el servo abra (s) | 2.0 | 2.5 |
| `gripper_confirm_seconds` | Tiempo de confirmación post-apertura (s) | 1.0 | 1.5 |
| `tower_inspect_arc_degrees` | Arco de órbita de inspección (grados, 360=completo, 180=medio) | 220.0 | 220.0 |
| `rc_safety_enabled` | Habilitar safety switch por RC | false | true |
| `rc_land_channel` | Canal RC para LAND inmediato (1-18) | 7 | 7 |
| `rc_rtl_channel` | Canal RC para RTL a punto de takeoff (1-18) | 8 | 8 |
| `rc_switch_pwm_threshold` | Umbral PWM para considerar switch activo | 1500 | 1500 |

### navigation

| Parámetro | Descripción | SITL | Real |
|-----------|-------------|------|------|
| `line_follow_speed` | Velocidad forward (m/s) | 0.5 | 0.4 |
| `line_lateral_gain` | Gain proporcional del PD lateral | 0.85 | 0.85 |
| `line_derivative_gain` | Gain derivativo del PD lateral | 0.04 | 0.04 |
| `line_integral_gain` | Gain integral para error persistente | 0.05 | 0.05 |
| `line_offset_smoothing` | Suavizado de offset (0-1, menor=más suave) | 0.35 | 0.35 |
| `line_angle_gain` | Gain de corrección angular | 0.3 | 0.3 |
| `line_centering_gain` | Gain para centrado post-giro | 0.07 | 0.07 |
| `max_line_yaw_rate` | Tasa máxima de corrección de yaw (rad/s) | 0.10 | 0.10 |
| `line_dead_zone` | Zona muerta para offset (evita micro-correcciones) | 0.02 | 0.02 |
| `twist_linear_max` | Velocidad lineal máxima (m/s) | 2.0 | 1.0 |
| `gate_fly_over_extra_alt` | Altitud extra para fly-over (m) | 0.8 | 0.8 |
| `gate_fly_through_speed` | Velocidad para pasar por gate amarilla (m/s) | 0.35 | 0.3 |
| `qr_fallback_enabled` | Fallback por proximidad si QRs de target ausentes | true | false |
| `qr_fallback_target_radius` | Radio de proximidad para detectar target sin QR (m) | 1.5 | 1.5 |
| `depth_avoidance_enabled` | Habilitar evasión de obstáculos por profundidad | true | true |

## Configuración Jetson Orin Nano

El archivo `mission_params_jetson.yaml` hereda de la config real con las siguientes optimizaciones para ARM64:

| Optimización | Cambio |
|-------------|--------|
| `vision_detector` | `processing_rate` limitado, `skip_qr_detection: true` (delega a `qr_reader`) |
| `qr_reader` | Rate reducido a 5 Hz |
| `obstacle_detector` | Rate reducido a 10 Hz |
| `depth_avoidance` | Rate reducido a 8 Hz |
| `vio_bridge` | Rate reducido a 20 Hz |
| Debug images | Todos deshabilitados (`publish_debug_image: false`) |

## QR Fallback (sin QR targets)

En la competencia real de VLM, los QR codes de target (`qr_t1`, `qr_t2`, `qr_t3`, `qr_t4`) no existen. El sistema opera en dos modos:

| Modo | `qr_fallback_enabled` | Comportamiento |
|------|:---------------------:|---------------|
| **Con QRs** (simulación) | `true` | Usa QR codes si están presentes, fallback por proximidad si ausentes |
| **Sin QRs** (real) | `false` | El dron sigue la ruta por line following puro, sin buscar QR targets |

Cuando `qr_fallback_enabled: true` y un QR target no existe, el sistema detecta la llegada al target por proximidad (`qr_fallback_target_radius`) a la posición conocida del target.

Para probar este escenario en simulación:

```bash
./ros2_ws/src/uav_simulator/scripts/remove_target_qrs.sh
```

## Cámaras (Dron Real)

El dron real usa dos cámaras:

| Cámara | Montaje | Driver | Topic | Uso |
|--------|---------|--------|-------|-----|
| ZED Mini | Frontal | `zed_wrapper` (SDK) | `/zedm/zed_node/left/image_rect_color` | Obstacle detection, QR inspección, depth, VIO |
| Webcam USB | Abajo | `v4l2_camera` | `/camera/down/image_raw` | Line following, QR navegación, T1/H markers |

La ZED Mini se identifica automáticamente por su SDK. La webcam USB se abre por device (`/dev/videoX`), que puede cambiar entre reinicios.

### Setup de la webcam (udev rule)

Para garantizar que la webcam siempre aparezca como `/dev/webcam_down`:

```bash
# 1. Conectar SOLO la webcam (desconectar ZED o otras cámaras)
# 2. Ejecutar el script interactivo:
./ros2_ws/src/vlm_mission/scripts/setup_webcam_udev.sh

# 3. El script detecta vendor/model ID y crea:
#    /etc/udev/rules.d/99-vlm-webcam.rules
#    Symlink: /dev/webcam_down -> /dev/videoX
```

Después de configurar, los launch files usan `/dev/webcam_down` automáticamente. Si necesitas un device distinto temporalmente:

```bash
ros2 launch vlm_mission vlm_mission_real.launch.py down_cam_device:=/dev/video2
```

## Conexión Pixhawk (MAVROS)

Los launch files reales se conectan a la Pixhawk via USB serial:

| Parámetro | Default | Descripción |
|-----------|---------|-------------|
| `fcu_url` | `/dev/ttyACM0:57600` | Puerto serial + baudrate para Pixhawk 6X/6C |

```bash
# Si la Pixhawk está en otro puerto:
ros2 launch vlm_mission vlm_mission_jetson.launch.py fcu_url:=/dev/ttyACM1:57600
```

## Batería (3S LiPo)

| Voltaje | Estado |
|---------|--------|
| 12.6V | 100% (3 × 4.2V) |
| 11.4V | ~50% |
| **10.8V** | **~20% — umbral de safety land** |
| 10.5V | ~10% — mínimo seguro |
| 9.9V | 0% — daño a celdas |

El sistema aterriza automáticamente (`AUTO.LAND`) después de 3 lecturas consecutivas por debajo de `min_battery_voltage`. Deshabilitado en SITL (`0.0`).

## Nota sobre HITL

PX4 HITL solo está soportado oficialmente con **Gazebo Classic** y **jMAVSim**, no con Gazebo Harmonic (gz-sim) que usa este proyecto. El modo HITL (`vlm_mission_hitl.launch.py`) existe pero requiere una instalación de Gazebo Classic por separado.

**Alternativa recomendada**: probar directamente con el dron real (sin hélices) usando el launch Jetson o Real. Ver sección "Pruebas con Dron Real" más abajo.

## Setup Jetson Orin Nano

### Pre-requisitos

```bash
# 1. Instalar dependencias ROS 2
sudo apt install ros-humble-v4l2-camera ros-humble-mavros ros-humble-mavros-extras

# 2. Instalar ZED SDK (desde stereolabs.com para JetPack)

# 3. Compilar zed-ros2-wrapper
cd ~/VLM_UAV_Sim/src
git clone --recursive https://github.com/stereolabs/zed-ros2-wrapper.git
cd ..
colcon build --symlink-install
source install/setup.bash

# 4. Configurar webcam (una sola vez)
./ros2_ws/src/vlm_mission/scripts/setup_webcam_udev.sh
```

### Lanzar

```bash
ros2 launch vlm_mission vlm_mission_jetson.launch.py
```

Esto levanta automáticamente: ZED Mini, MAVROS, webcam, VIO bridge, vision, QR reader, obstacle detector, depth avoidance, navigation y mission manager.

### Verificar que todo funciona

```bash
# ZED VIO publicando
ros2 topic hz /zedm/zed_node/odom          # ~60-100 Hz

# VIO Bridge reenviando a MAVROS
ros2 topic hz /mavros/odometry/out          # ~20 Hz

# PX4 fusionando VIO
ros2 topic echo /mavros/local_position/pose --once

# MAVROS conectado
ros2 topic echo /mavros/state --once        # connected: true

# Webcam publicando
ros2 topic hz /camera/down/image_raw        # ~30 Hz
```

## Pruebas con Dron Real (sin hélices)

Secuencia recomendada para validar el hardware antes de volar:

```bash
# 1. Conectar Pixhawk, ZED Mini y webcam
# 2. QUITAR TODAS LAS HÉLICES
# 3. Lanzar:
ros2 launch vlm_mission vlm_mission_jetson.launch.py

# 4. Esperar: "VLM MISSION SYSTEM — READY"

# 5. En otra terminal, verificar MAVROS:
ros2 topic echo /mavros/state --once
# → connected: true, armed: false

# 6. Probar servo/gripper manualmente:
ros2 service call /mavros/cmd/command mavros_msgs/srv/CommandLong \
  "{command: 187, param1: 1.0}"

# 7. Probar arming (motores giran sin hélices = seguro):
ros2 service call /mavros/cmd/arming mavros_msgs/srv/CommandBool "{value: true}"
```

## Iniciar una Misión

```bash
# Misión completa (T1 → T2 → T3 → T4)
ros2 topic pub --once /vlm/mission_start std_msgs/msg/Bool "{data: true}"

# Misiones individuales
ros2 topic pub --once /vlm/mission_1_start std_msgs/msg/Bool "{data: true}"  # Delivery
ros2 topic pub --once /vlm/mission_2_start std_msgs/msg/Bool "{data: true}"  # Tower
ros2 topic pub --once /vlm/mission_3_start std_msgs/msg/Bool "{data: true}"  # Building
ros2 topic pub --once /vlm/mission_4_start std_msgs/msg/Bool "{data: true}"  # Landing
```
