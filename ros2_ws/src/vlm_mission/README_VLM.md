# VLM Air Mission - Documentacion del Sistema

Documentacion de la arquitectura, configuracion y uso del sistema de mision autonoma para la competencia VLM Air Emergency Service Indoor (Pro). Cubre simulacion (SITL con Gazebo Harmonic + PX4) y despliegue en hardware real.

## 1. Arquitectura de Software

El sistema esta compuesto por 6 nodos ROS 2 que orquestan percepcion, navegacion, scoring y gestion de mision:

- **Mission Manager (`mission_manager_node.py`)**: Maquina de estados principal. Coordina el flujo completo: Takeoff -> Navigation por QR -> T1 (Delivery + Landing + Resume) -> T2 (Tower Orbit Inspection) -> T3 (Building Orbit Scan) -> T4 (Return + Landing). Gestiona scoring por categoria (navigation, gates, delivery, tower QR, building QR, landing).
- **Navigation Node (`navigation_node.py`)**: Control de velocidad hibrido. Seguimiento de linea punteada con correccion lateral + yaw, giros en cruces, centrado post-giro sobre QR/linea, deduplicacion de QR (set, lectura unica), centrado visual bidimensional sobre T1 marker.
- **Vision Detector (`vision_detector_node.py`)**: Procesa camara inferior para detectar linea punteada, cruz roja T1, H marker de landing, QR codes. Publica debug overlay con compass, estado, scoring panel. Limpia historial de linea al cambiar de estado post-giro.
- **QR Reader (`qr_reader_node.py`)**: Lectura dedicada de QR codes con pyzbar a rate controlado (default 2 Hz).
- **VIO Bridge (`sim_vio_bridge.py`)**: Puente de odometria que sanitiza y remapea datos de vision (Gazebo o ZED Mini) hacia MAVROS.
- **Obstacle Detector (`obstacle_detector_node.py`)**: Deteccion de gates amarillas y rojas con camara frontal. Scoring de gates (+2 por gate pasado). Deteccion de colision (-0.5 pts) cuando el gate ocupa >45% de la imagen.

## 2. Configuracion y Parametros

Los parametros estan centralizados en archivos YAML dentro de `config/`:

| Archivo | Uso | Caracteristicas Clave |
| :--- | :--- | :--- |
| `mission_params_sitl.yaml` | Simulacion (Gazebo) | Coordenadas de Arena, tower/building orbit params |
| `mission_params_real.yaml` | Dron Real | Velocidades de seguridad, Orientacion ENU |

### Parametros clave en `mission_manager`:
- `target_altitude`: Altitud de vuelo (1.5m)
- `delivery_marker_t1_x/y`: Posicion del delivery marker (6.0, 10.5)
- `tower_t2_x/y`: Posicion de la torre (9.0, 6.0)
- `tower_inspect_radius/duration`: Radio (2m) y duracion (30s) del orbit
- `building_t3_x/y`: Posicion del edificio (6.0, -6.0)
- `landing_pad_x/y`: Posicion del landing pad (-10.5, -6.0)

### Parametros clave en `navigation`:
- `pose_yaw_enu`: `true` en SITL y en dron real (ENU)
- `line_follow_speed`: Velocidad crucero (0.5 m/s)
- `line_centering_gain` (4.5): Correccion yaw proporcional al offset de linea
- `line_lateral_gain` (0.5): Velocidad lateral para centrado
- `cmd_vel_after_turn_frame`: `world_enu` para SITL

## 3. Guia de Uso

### A. Simulacion (SITL)

1. **Lanzar Gazebo y PX4**:
   ```bash
   ros2 launch uav_simulator vlm_sim.launch.py world_mode:=arena
   ```

2. **Lanzar la Mision**:
   ```bash
   ros2 launch vlm_mission vlm_mission_sitl.launch.py
   ```

3. **Iniciar mision**:
   ```bash
   # Mision completa (T1 -> T2 -> T3 -> T4)
   ros2 topic pub --once /vlm/mission_start std_msgs/msg/Bool "{data: true}"

   # Mision individual
   ros2 topic pub --once /vlm/mission_1_start std_msgs/msg/Bool "{data: true}"  # Delivery
   ros2 topic pub --once /vlm/mission_2_start std_msgs/msg/Bool "{data: true}"  # Tower
   ros2 topic pub --once /vlm/mission_3_start std_msgs/msg/Bool "{data: true}"  # Building
   ros2 topic pub --once /vlm/mission_4_start std_msgs/msg/Bool "{data: true}"  # Landing
   ```

### B. Dron Real (Hardware)

1. **Asegurar Conectividad**: Verificar que la controladora este en `/dev/ttyACM0`.

2. **Lanzar Drivers de Camara** (ZED y Webcam).

3. **Lanzar la Mision**:
   ```bash
   ros2 launch vlm_mission vlm_mission_real.launch.py fcu_url:=/dev/ttyACM0:921600
   ```

## 4. Hardware Soportado

- **Camara Principal (Down)**: Webcam USB o similar para seguimiento de linea y QR.
- **Camara Frontal (Forward)**: ZED Mini para inspeccion de torre/edificio y VIO.
- **Controladora**: Compatible con PX4/MAVROS via puerto serie.

## 5. Flujo de Mision Detallado

```
STARTUP -> FCU_CONNECT -> EKF_WAIT -> ARM -> TAKEOFF -> OFFBOARD
  -> NAVIGATING (line following + QR reading)
  -> T1: CENTERING_ON_T1 (visual) -> HOVERING_OVER_T1 / LANDING_T1 -> RESUMING_AFTER_DELIVERY
  -> NAVIGATING (QR to T2)
  -> T2: INSPECTING_TOWER (orbit 360, camara frontal, 30s)
  -> NAVIGATING (QR to T3)
  -> T3: SCANNING_BUILDING (orbit 360, camara frontal, 30s)
  -> NAVIGATING (QR to T4/H)
  -> T4: CENTERING_ON_H (visual) -> LANDING_ON_H
  -> MISSION_COMPLETE
```

### Scoring (VLM Rules FA-3 / FA-7)

| Categoria | Puntos | Ka |
|-----------|--------|----|
| Navigation | +3 por destino alcanzado, -1 por penalizacion | 9 |
| Gates | +2 por gate pasado, -0.5 por colision | 9 |
| Delivery | +5 (dist < 20cm), +3 (dist < 50cm) | 9 |
| Tower QR | +2 por QR de aislador leido (max 3: A, B, C) | 9 |
| Building QR | +2 por QR de victima leido | 9 |
| Landing | +2 en pad, -0.5 fuera de pad | 9 |

Score visible en `/vlm/score` (JSON) y en debug image overlay.

## 6. Troubleshooting

- **"Landing at current position"**: Perdida de odometria. Revisar que `vio_bridge` publique en `/mavros/vision_pose/pose`.
- **Drone no centra en linea post-giro**: Verificar que `line_centering_gain` (4.5) y `line_lateral_gain` (0.5) estan configurados. El historial de linea se limpia automaticamente despues de TURNING_AT_CROSSROAD.
- **QR re-leido**: No deberia ocurrir. La deduplicacion por set impide re-lecturas.
- **Overshoot en T1**: El dron se detiene inmediatamente (nav_state=IDLE) al detectar target reached. Luego centra visualmente con offset X/Y del T1 marker.
- **Preflight Failures**: `apply_params.py` configura los parametros PX4 para vuelo indoor (sin GPS).

## 7. Debug Images

| Topico | Nodo | Contenido |
|--------|------|-----------|
| `/vlm/vision/debug_image` | vision_detector | Linea, T1, H, scoring panel, compass, nav state |
| `/vlm/qr_debug_image` | qr_reader | QR detection boxes y texto decodificado |
| `/vlm/obstacle_debug_image` | obstacle_detector | Deteccion de gates |

```bash
source install/setup.bash
ros2 run rqt_image_view rqt_image_view
```

Desactivar debug (ahorrar CPU): `vision_detector.ros__parameters.debug_view: false` en config.
