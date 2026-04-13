# Configuración y Parámetros

El mismo código funciona con diferentes YAMLs de configuración según el entorno:

| Archivo | Entorno | Descripción |
|---------|---------|-------------|
| `petrobras_params_sitl.yaml` | SITL | Simulación completa, velocidades normales, safety deshabilitado |
| `petrobras_params_hitl.yaml` | HITL | Gazebo + Pixhawk real, velocidades conservativas, battery monitor |
| `petrobras_params_real.yaml` | Real | Cámaras + Pixhawk reales, HSV más amplios, QoS BEST_EFFORT |

## Launchers Disponibles

| Launcher | Entorno | Descripción |
|----------|---------|-------------|
| `petrobras_sitl.launch.py` | SITL | Solo nodos de misión (lanzar Gazebo por separado) |
| `petrobras_hitl.launch.py` | HITL | Nodos + MAVROS serial, Gazebo cameras |
| `petrobras_real.launch.py` | Real | Nodos + MAVROS serial + driver webcam + VIO bridge |
| `petrobras_challenge.launch.py` | SITL | Todo en uno: simulador Gazebo + nodos de misión |

## Launch Arguments

### petrobras_sitl.launch.py

| Argumento | Default | Descripción |
|-----------|---------|-------------|
| `phase` | `1` | Fase activa (1-4) |
| `camera_topic` | `/camera/down/image_raw` | Topic de cámara inferior |
| `use_mavros` | `true` | Habilitar servicios MAVROS |

### petrobras_hitl.launch.py

| Argumento | Default | Descripción |
|-----------|---------|-------------|
| `fcu_url` | `/dev/ttyACM0:921600` | Puerto serial del Pixhawk |
| `phase` | `1` | Fase activa (1-4) |
| `camera_topic` | `/camera/down/image_raw` | Topic de cámara Gazebo |
| `use_mavros` | `true` | Habilitar servicios MAVROS |

### petrobras_real.launch.py

| Argumento | Default | Descripción |
|-----------|---------|-------------|
| `fcu_url` | `/dev/ttyACM0:921600` | Puerto serial del Pixhawk |
| `phase` | `1` | Fase activa (1-4) |
| `down_cam_topic` | `/camera/down/image_raw` | Topic webcam inferior |
| `forward_cam_topic` | `/camera/forward/image_raw` | Topic cámara frontal |
| `down_cam_device` | `/dev/video0` | Dispositivo V4L2 webcam |
| `odom_topic` | `/zedm/zed_node/odom` | Topic odometría VIO |

### petrobras_challenge.launch.py

| Argumento | Default | Descripción |
|-----------|---------|-------------|
| `phase` | `1` | Fase (1=Mapeo, 2=Inspección, 3=Gas, 4=Transporte) |
| `vehicle` | `x500_vlm` | Modelo de vehículo para Gazebo |
| `camera_topic` | `/camera/down/image_raw` | Topic cámara inferior |

```bash
# Ejemplos de uso
ros2 launch petrobras_mission petrobras_challenge.launch.py phase:=1
ros2 launch petrobras_mission petrobras_sitl.launch.py phase:=2 camera_topic:=/my_camera
ros2 launch petrobras_mission petrobras_hitl.launch.py fcu_url:=/dev/ttyUSB0:921600 phase:=3
ros2 launch petrobras_mission petrobras_real.launch.py phase:=4 down_cam_device:=/dev/video2
```

## Parámetros — petrobras_manager

| Parámetro | Descripción | Default SITL |
|-----------|-------------|-------------|
| `active_phase` | Fase a ejecutar (1-4) | 1 |
| `auto_start` | Arrancar misión automáticamente al lanzar | true (SITL) / false (HITL, Real) |
| `max_attempts` | Intentos máximos por fase | 3 |
| `phase_timeout` | Timeout de fase (s) | 600.0 |
| `target_altitude` | Altitud de crucero (m) | 1.8 |
| `land_altitude_threshold` | Umbral para considerar "aterrizado" (m) | 0.15 |
| `ekf_stabilization_seconds` | Tiempo estabilización EKF (s) | 12.0 |
| `pose_timeout_seconds` | Timeout sin pose antes de abort (s) | 5.0 |
| `min_battery_voltage` | Voltaje mínimo batería (0=disabled) | 0.0 |
| `gripper_enabled` | Habilitar gripper para Fase 4 | false |
| `gripper_actuator_index` | Canal actuador PX4 (1-6) | 1 |
| `gripper_open_value` | Valor normalizado para abrir | 1.0 |
| `gripper_close_value` | Valor normalizado para cerrar | 0.0 |
| `signal_duration` | Duración de señalización (s) | 10.0 |
| `use_mapping` | Activar mapeo autónomo en Fase 1 | true |
| `map_file_path` | Ruta del archivo JSON de mapa persistente | `~/petrobras_logs/base_map.json` |

### Posiciones del Arena

Coordenadas ENU (East-North-Up) con centro en el origen. Arena de 8m×8m, esquinas en (±4, ±4).

| Parámetro | X | Y | Z | Notas |
|-----------|---|---|---|-------|
| `coastal_base` | -3.0 | -3.25 | 0.52 | 2m×1.5m, flush con esquina inferior-izquierda |
| `ground_base_1` | -1.5 | 3.0 | 0.0 | 1m×1m, zona superior-izquierda |
| `ground_base_2` | 0.0 | 2.0 | 0.0 | 1m×1m, centro-superior |
| `ground_base_3` | 3.0 | 3.0 | 0.0 | 1m×1m, zona superior-derecha |
| `suspended_platform_1` | -2.0 | 1.0 | 1.27 | 1m×1m pad, pier hacia pared izquierda |
| `suspended_platform_2` | 2.0 | -3.0 | 1.27 | 1m×1m pad, pier hacia pared derecha |
| `pipeline_start` | -0.7 | -4.7 | — | Extremo inferior del oleoduto |
| `pipeline_end` | 2.7 | 4.7 | — | Extremo superior del oleoduto |
| `pipeline_altitude` | — | — | 0.65 | Altitud de seguimiento |

**Derivación de posiciones desde Figura 3:**
- Plataformas suspensas: "1m" de separación de la pared + "1.5m" ancho total (0.5m pier + 1.0m pad)
- SP1: pier izq. (-3 a -2.5), pad (-2.5 a -1.5), centro pad = **-2.0**
- SP2: pad (1.5 a 2.5), pier der. (2.5 a 3.0), centro pad = **2.0**; "0.5m" desde borde inferior
- Base costera: "2m" desde borde izq., flush con borde inferior

Las posiciones se extraen de los archivos SDF del arena en `uav_simulator`:
- `petrobras_arena.sdf` — arena completa
- `petrobras_phase2.sdf` — fase 2 (oleoduto con sensores)
- `petrobras_phase3.sdf` — fase 3 (displays en bases)
- `petrobras_phase4.sdf` — fase 4 (paquetes en bases)

### Conformidad Fase 3

| Parámetro | Valor |
|-----------|-------|
| `gas_min_conformity` | 45 |
| `gas_max_conformity` | 55 |
| `zero_min_conformity` | -5 |
| `zero_max_conformity` | 5 |
| `gas_read_timeout` | 30.0 s |
| `zero_wait_min` | 30.0 s |
| `zero_read_timeout` | 90.0 s |

## Parámetros — petrobras_nav

| Parámetro | Descripción | Default SITL |
|-----------|-------------|-------------|
| `cruise_altitude` | Altitud de crucero (m) | 1.8 |
| `landing_descent_speed` | Velocidad de descenso para landing (m/s) | 0.15 |
| `takeoff_climb_speed` | Velocidad de ascenso (m/s) | 0.4 |
| `position_tolerance_xy` | Tolerancia XY para waypoint reached (m) | 0.3 |
| `position_tolerance_z` | Tolerancia Z para waypoint reached (m) | 0.2 |
| `landing_tolerance` | Tolerancia XY para iniciar descenso (m) | 0.15 |
| `landed_altitude_threshold` | Altitud para considerar landed (m) | 0.12 |
| `max_horizontal_speed` | Velocidad horizontal máxima (m/s) | 0.5 |
| `max_vertical_speed` | Velocidad vertical máxima (m/s) | 0.3 |
| `position_p_gain` | Gain proporcional de posición XY | 0.6 |
| `position_d_gain` | Gain derivativo de posición XY | 0.2 |
| `altitude_p_gain` | Gain proporcional de altitud | 0.8 |
| `yaw_p_gain` | Gain proporcional de yaw | 1.0 |
| `pipeline_follow_speed` | Velocidad forward en pipeline (m/s) | 0.25 |
| `pipeline_lateral_gain` | Gain lateral para centrado en oleoduto | 1.0 |
| `hover_position_hold_gain` | Gain de position hold durante hover | 0.5 |
| `heartbeat_rate` | Frecuencia del control loop (Hz) | 20.0 |
| `twist_linear_max` | Velocidad lineal máxima (m/s) | 1.5 |
| `twist_angular_max` | Velocidad angular máxima (rad/s) | 2.0 |

## Parámetros — arena_vision

| Parámetro | Descripción | Default SITL |
|-----------|-------------|-------------|
| `camera_topic` | Topic cámara inferior | `/camera/down/image_raw` |
| `camera_qos_reliable` | QoS RELIABLE para cámara | true |
| `publish_debug_image` | Publicar imagen debug | true |
| **Yellow (bases)** | | |
| `yellow_h_min` / `yellow_h_max` | Rango Hue amarillo | 20 / 40 |
| `yellow_s_min` / `yellow_v_min` | Mínimo Saturation/Value | 100 / 100 |
| `base_min_area` | Área mínima contorno base (px) | 300 |
| **Orange (oleoduto)** | | |
| `orange_h_min` / `orange_h_max` | Rango Hue naranja | 5 / 25 |
| `orange_s_min` / `orange_v_min` | Mínimo Saturation/Value | 150 / 100 |
| `pipeline_min_area` | Área mínima contorno oleoduto (px) | 500 |
| **Red (sensores)** | | |
| `red_h_min` / `red_h_max` | Rango Hue rojo (bajo) | 0 / 10 |
| `red_h_min2` / `red_h_max2` | Rango Hue rojo (alto, wrap) | 170 / 180 |
| `red_s_min` / `red_v_min` | Mínimo S/V para rojo | 100 / 80 |
| **Green (sensores)** | | |
| `green_h_min` / `green_h_max` | Rango Hue verde | 35 / 85 |
| `green_s_min` / `green_v_min` | Mínimo S/V para verde | 80 / 60 |
| `sensor_min_area` / `sensor_max_area` | Rango área sensor (px) | 200 / 5000 |

## Parámetros — display_reader

| Parámetro | Descripción | Default SITL |
|-----------|-------------|-------------|
| `camera_topic` | Topic cámara inferior | `/camera/down/image_raw` |
| `camera_qos_reliable` | QoS RELIABLE | true |
| `display_min_area` | Área mínima display (px) | 500 |
| `digit_threshold` | Umbral binarización dígitos | 127 |
| `publish_debug_image` | Debug image | true |

## Parámetros — package_handler

| Parámetro | Descripción | Default SITL |
|-----------|-------------|-------------|
| `camera_topic` | Topic cámara inferior | `/camera/down/image_raw` |
| `camera_qos_reliable` | QoS RELIABLE | true |
| `cube_min_area` / `cube_max_area` | Rango área cubo (px) | 400 / 8000 |
| `cube_black_threshold` | Umbral gris para negro | 60 |
| `gripper_enabled` | Habilitar gripper | false |
| `publish_debug_image` | Debug image | true |

## Iniciar una Misión

**Auto-start (SITL):** Con `auto_start: true` en el YAML, la misión arranca automáticamente al lanzar los nodos. No requiere pub manual.

**Manual (HITL / Real):** Con `auto_start: false`, se necesita un pub:

```bash
# Opción 1: Iniciar con la fase configurada en active_phase
ros2 topic pub --once /petrobras/mission_start std_msgs/msg/Bool "{data: true}"

# Opción 2: Iniciar una fase específica (override de active_phase)
ros2 topic pub --once /petrobras/phase_1_start std_msgs/msg/Bool "{data: true}"  # Mapeamento
ros2 topic pub --once /petrobras/phase_2_start std_msgs/msg/Bool "{data: true}"  # Inspección
ros2 topic pub --once /petrobras/phase_3_start std_msgs/msg/Bool "{data: true}"  # Gas CH4
ros2 topic pub --once /petrobras/phase_4_start std_msgs/msg/Bool "{data: true}"  # Transporte
```

| Configuración | SITL | HITL | Real |
|---------------|------|------|------|
| `auto_start` | `true` | `false` | `false` |
| Inicio | Automático | Manual (pub) | Manual (pub) |

## Monitoreo

```bash
# Ver estado de misión
ros2 topic echo /petrobras/mission_status

# Ver estado de navegación
ros2 topic echo /petrobras/nav/state

# Ver score
ros2 topic echo /petrobras/score

# Ver log en tiempo real
tail -f ~/petrobras_logs/mission.log

# Ver imágenes debug
ros2 run rqt_image_view rqt_image_view
```
