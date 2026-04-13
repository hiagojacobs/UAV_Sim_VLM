# VLM Autonomous Race

Paquete ROS 2 para la competencia **VLM Air Autonomous Race**. El dron sigue una linea guia en el suelo, atraviesa 5 gates magenta, completa la vuelta y aterriza en un pad con marca H.

Reutiliza nodos de `vlm_mission` (vision detector, VIO bridge) y agrega logica propia para deteccion de gates y maquina de estados de carrera.

## Arquitectura

```
┌──────────────────────────────────────────────────────────────────┐
│                        vlm_race.launch.py                       │
│                    (mode: sitl | hitl | real)                     │
├──────────────────────────────────────────────────────────────────┤
│                                                                  │
│  ┌─────────────┐  ┌──────────────────┐  ┌───────────────────┐   │
│  │  MAVROS      │  │ sim_vio_bridge   │  │ v4l2_camera_node  │   │
│  │  (PX4 link)  │  │ (vlm_mission)   │  │ (real mode only)  │   │
│  └──────┬───────┘  └────────┬─────────┘  └────────┬──────────┘   │
│         │                   │                      │              │
│  ┌──────┴───────────────────┴──────────────────────┴──────────┐  │
│  │                   race_manager_node                         │  │
│  │  State machine: IDLE → FCU → EKF → ARM → TAKEOFF → RACING │  │
│  │                 → RETURNING → LANDING → LANDED             │  │
│  └──────┬──────────────────┬──────────────────────────────────┘  │
│         │ subscribes       │ subscribes                          │
│  ┌──────┴───────┐  ┌──────┴───────────┐                         │
│  │ vision_      │  │ gate_detector_   │                         │
│  │ detector     │  │ node             │                         │
│  │ (vlm_mission│  │ (vlm_race)      │                         │
│  │  cam. down)  │  │  cam. forward)   │                         │
│  └──────────────┘  └──────────────────┘                         │
└──────────────────────────────────────────────────────────────────┘
```

## Nodos

### `race_manager_node.py`

Maquina de estados principal. Controla el ciclo completo de la carrera.

**Estado** | **Descripcion**
---|---
`IDLE` | Esperando inicio (auto_start o topic `/vlm/race/start`)
`WAITING_FOR_FCU` | Esperando conexion MAVROS con PX4
`EKF_STABILIZING` | Esperando convergencia del EKF (configurable, default 12s)
`ARMING` | Armando el dron y solicitando modo OFFBOARD
`TAKEOFF` | Ascenso a `target_altitude` (default 1.0m)
`RACING` | Line following + gate tracking. Controlador PD lateral
`RETURNING_TO_PAD` | Buscando el landing pad H tras completar las gates
`LANDING` | Centrado sobre el pad + descenso progresivo
`LANDED` | Mision completada, publica score final
`ABORTED` | Aborto por fallo de seguridad (bateria, pose timeout, RC override)

**Controlador de linea (PD):**
- Ganancia lateral (`line_lateral_gain`): corrige desplazamiento respecto a la linea
- Ganancia derivativa (`line_derivative_gain`): amortigua oscilaciones
- Ganancia de centrado (`line_centering_gain`): ajusta yaw suavemente
- Zona muerta (`line_dead_zone`): ignora offsets menores al threshold
- Reduccion de velocidad (`line_slow_when_off`): baja velocidad cuando el offset es grande

**Scoring VLM:**
- Puntos por gate atravesada
- Bonus de tiempo (velocidad)
- Coeficiente de autonomia Ka: `onboard` (1.5) o `offboard` (1.0)

### `gate_detector_node.py`

Detecta gates magenta desde la camara frontal usando filtrado HSV.

**Logica de deteccion de paso:**
1. Area del contorno crece al acercarse a una gate
2. Area cae abruptamente (o desaparece) al atravesarla
3. Se publica evento de paso si se supera `gate_pass_min_peak_area`
4. Cooldown configurable entre detecciones para evitar duplicados

**Parametros HSV (OpenCV):**
- Hue: `magenta_hue_min` - `magenta_hue_max` (default 140-170)
- Saturation min: `magenta_sat_min` (default 60)
- Value min: `magenta_val_min` (default 60)

## Topics

### Publicados por `race_manager_node`

| Topic | Tipo | Descripcion |
|-------|------|-------------|
| `/vlm/race/status` | `String` | Estado actual de la carrera (JSON) |
| `/vlm/race/score` | `String` | Score actual/final (JSON) |

### Publicados por `gate_detector_node`

| Topic | Tipo | Descripcion |
|-------|------|-------------|
| `/vlm/race/gate_detected` | `Bool` | Gate visible en frame actual |
| `/vlm/race/gate_center` | `Point` | Centro (x,y) del contorno de gate en pixeles |
| `/vlm/race/gate_area` | `Float64` | Area del contorno en px^2 |
| `/vlm/race/gate_passed` | `Bool` | Evento: el dron acaba de atravesar una gate |
| `/vlm/race/gate_info` | `String` | Info compuesta (JSON) |

### Consumidos (de `vlm_mission`)

| Topic | Tipo | Descripcion |
|-------|------|-------------|
| `/vlm/vision/line_detected` | `Bool` | Linea guia visible |
| `/vlm/vision/line_offset` | `Float64` | Offset lateral normalizado (-1 a 1) |
| `/vlm/vision/line_angle` | `Float64` | Angulo de la linea en radianes |
| `/vlm/vision/landing_pad_h_detected` | `Bool` | Pad H visible |
| `/vlm/vision/landing_pad_h_center` | `Point` | Centro del pad en pixeles |

### MAVROS

| Topic/Service | Tipo | Direccion |
|---------------|------|-----------|
| `/mavros/state` | `State` | Subscribe |
| `/mavros/local_position/pose` | `PoseStamped` | Subscribe |
| `/mavros/battery` | `BatteryState` | Subscribe |
| `/mavros/rc/in` | `RCIn` | Subscribe (si RC safety habilitado) |
| `/mavros/setpoint_position/local` | `PoseStamped` | Publish |
| `/mavros/setpoint_velocity/cmd_vel_unstamped` | `Twist` | Publish |
| `/mavros/cmd/arming` | `CommandBool` | Service client |
| `/mavros/set_mode` | `SetMode` | Service client |

## Safety Features

El `race_manager_node` incluye las siguientes protecciones (configurables por modo):

| Feature | Parametro | SITL | HITL/Real |
|---------|-----------|------|-----------|
| Voltaje minimo de bateria | `min_battery_voltage` | 0.0 (off) | 14.0 V |
| RC override para landing | `rc_safety_enabled` | false | true |
| Canal RC para AUTO.LAND | `rc_land_channel` | 7 | 7 |
| Canal RC para AUTO.RTL | `rc_rtl_channel` | 8 | 8 |
| Threshold switch RC (PWM) | `rc_switch_pwm_threshold` | 1500 | 1500 |
| Timeout sin pose | `pose_timeout_seconds` | 5.0 s | 5.0 s |
| Vel. lineal maxima | `twist_linear_max` | 2.0 m/s | 1.0 m/s |
| Vel. angular maxima | `twist_angular_max` | 2.0 rad/s | 1.0 rad/s |

Cuando se activa un trigger de seguridad, el nodo cambia a `AUTO.LAND` o `AUTO.RTL` y entra en estado `ABORTED`.

## Configuracion

Tres archivos de parametros en `config/`:

| Archivo | Modo | Descripcion |
|---------|------|-------------|
| `race_params_sitl.yaml` | Simulacion | use_sim_time=true, safety relajada, cameras Gazebo |
| `race_params_hitl.yaml` | HITL | use_sim_time=false, safety activa, cameras Gazebo, Pixhawk serial |
| `race_params_real.yaml` | Dron real | use_sim_time=false, safety activa, ZED Mini + webcam, ganancias conservadoras |

### Diferencias clave entre modos

| Parametro | SITL | HITL | Real |
|-----------|------|------|------|
| `fcu_url` | `udp://:14540@` | `/dev/ttyACM0:921600` | `/dev/ttyACM0:921600` |
| `use_sim_time` | true | false | false |
| `line_lateral_gain` | 1.2 | 0.8 | 0.35 |
| `race_speed` | 0.5 | 0.4 | 0.35 |
| Camera forward | `/camera/forward/image_raw` | `/camera/forward/image_raw` | `/zedm/zed_node/left/image_rect_color` |
| Camera down | `/camera/down/image_raw` | `/camera/down/image_raw` | `/camera/down/image_raw` (v4l2) |
| `publish_debug_image` | true | true | false |

## Launch

Launch unificado que selecciona el modo con un solo argumento:

```bash
# SITL (default): PX4 simulado + Gazebo
ros2 launch vlm_race vlm_race.launch.py

# HITL: Pixhawk real via USB + Gazebo (REMOVER HELICES!)
ros2 launch vlm_race vlm_race.launch.py mode:=hitl

# Real: Pixhawk + ZED Mini + webcam
ros2 launch vlm_race vlm_race.launch.py mode:=real

# Real con puerto serial custom
ros2 launch vlm_race vlm_race.launch.py mode:=real fcu_url:=/dev/ttyUSB0:921600
```

**Argumentos:**

| Argumento | Default | Descripcion |
|-----------|---------|-------------|
| `mode` | `sitl` | Modo de despliegue: `sitl`, `hitl`, `real` |
| `fcu_url` | `/dev/ttyACM0:921600` | URL de conexion MAVROS (ignorado en SITL) |
| `down_cam_device` | `/dev/video0` | Dispositivo V4L2 para webcam inferior (solo en modo `real`) |

## Simulacion Completa

Para correr la race en simulacion:

**Terminal 1 - Simulador:**
```bash
cd ros2_ws
source install/setup.bash
ros2 launch uav_simulator vlm_sim.launch.py world_mode:=race
```

**Terminal 2 - Nodos de carrera:**
```bash
cd ros2_ws
source install/setup.bash
ros2 launch vlm_race vlm_race.launch.py mode:=sitl
```

**Monitoreo:**
```bash
# Estado de la carrera
ros2 topic echo /vlm/race/status

# Score en tiempo real
ros2 topic echo /vlm/race/score

# Visualizar camaras + debug
ros2 run rqt_image_view rqt_image_view
# Seleccionar: /vlm/vision/debug_image, /vlm/race/gate_debug_image
```

## Build

```bash
cd ros2_ws
colcon build --symlink-install --packages-select vlm_race
source install/setup.bash
```

Dependencias: `vlm_mission` (vision_detector, sim_vio_bridge), `mavros`, `cv_bridge`, `v4l2_camera` (modo real).
