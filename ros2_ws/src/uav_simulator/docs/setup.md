# Setup y Troubleshooting

## Setup Inicial

### 1. Configurar PX4

```bash
chmod +x ros2_ws/src/uav_simulator/scripts/*.sh
./ros2_ws/src/uav_simulator/scripts/setup_px4.sh
```

### 2. Build del paquete ROS 2

```bash
cd ros2_ws
colcon build --symlink-install --packages-select uav_simulator
source install/setup.bash
```

### 3. Instalar bridge Gazebo-ROS

```bash
./ros2_ws/src/uav_simulator/scripts/install_ros_gz_harmonic.sh
```

## Lanzar Simulación

### VLM Arena

```bash
# ROS 2 launch
ros2 launch uav_simulator vlm_sim.launch.py world_mode:=arena

# Bash directo
./ros2_ws/src/uav_simulator/scripts/launch_vlm.sh x500_vlm [arena|challenge|moving]
```

### PETROBRAS

```bash
ros2 launch uav_simulator petrobras_sim.launch.py vehicle:=x500_vlm phase:=phase1
```

## Matar Procesos

```bash
# Script automático
./ros2_ws/src/uav_simulator/scripts/clean_sim.sh

# Manual
pkill -9 -f px4
pkill -9 -f "gz sim"
pkill -9 -f image_bridge
pkill -9 -f ros_gz_bridge
rm -rf /tmp/px4* /tmp/gz*
```

## Custom Drone: x500_vlm

Drone basado en x500 con:
- **Forward Camera** (640x480): Para inspección de torre/edificio (orbit) y obstacle avoidance
- **Downward Camera** (640x480): Para line following, QR reading, T1/H marker detection
- **GPS-Denied Configuration**: EKF2 con Visual Odometry fusion (`EKF2_EV_CTRL`)
- **Autonomous Ready**: Parámetros configurados para arming sin RC ni GPS
- **Package Link**: Link visual `package_link` del paquete de delivery, fijado al `base_link` con offset `-0.025m` en Z. Se remueve dinámicamente para misiones individuales 2/3/4 y al soltar el paquete en Misión 1.

## Probar sin QR Targets (escenario competencia real)

En la competencia real de VLM, los QR codes `qr_t1`..`qr_t4` no existen. Para simular este escenario:

```bash
# Después de que la simulación esté completamente cargada
./ros2_ws/src/uav_simulator/scripts/remove_target_qrs.sh
```

Esto elimina los modelos `qr_t1`..`qr_t4` de Gazebo. El sistema usará detección por proximidad (`qr_fallback_target_radius`) si `qr_fallback_enabled: true`.

## Troubleshooting

### Arming Issues

1. Verificar que los bridges Gazebo→ROS están corriendo
2. Esperar mensaje `✓ Local position estimate OK`
3. Si falla EKF origin: `../PX4-Autopilot/build/px4_sitl_default/bin/px4-commander set_ekf_origin 0 0 0`

### Clean PX4 build (host vs devcontainer)

```bash
rm -rf PX4-Autopilot/build/px4_sitl_default
cd PX4-Autopilot && make px4_sitl gz_x500_vlm_arena
```

### Camera: no data on `/camera/down/image_raw`

```bash
# Comprobar dependencias
./ros2_ws/src/uav_simulator/scripts/check_camera_bridge_deps.sh

# Instalar bridge compatible
./ros2_ws/src/uav_simulator/scripts/install_ros_gz_harmonic.sh

# Verificar topics
gz topic -l | grep -i image
ros2 topic info /camera/down/image_raw
ros2 topic hz /camera/down/image_raw

# Reiniciar bridges manualmente
pkill -f ros_gz_image
ros2 run ros_gz_image image_bridge /camera/down/image_raw &
```

### Bridge de Cámaras (compatibilidad gz-transport)

El bridge debe usar la misma versión de **gz-transport** que la simulación (gz-sim 8 usa transport 13). Si está instalado **ros-humble-ros-gz** (Fortress, transport 11), es incompatible.

**Solución:** instalar **ros-humble-ros-gzharmonic** (Harmonic, transport 13):
```bash
./ros2_ws/src/uav_simulator/scripts/install_ros_gz_harmonic.sh
```

## Scripts Utilitarios

| Script | Descripción |
|--------|-------------|
| `regenerate_arena.py` | Regenera `vlm_arena.sdf` con la cuadrícula de calles |
| `generate_qr_codes.py` | Genera texturas PNG de los QR de navegación (RGB, 400x400px) |
| `generate_challenge.py` | Genera mundo challenge con obstáculos |
| `generate_petrobras_world.py` | Genera mundos Petrobras |
| `apply_params.py` | Aplica parámetros PX4 desde `config/vlm_drone.yaml` vía MAVLink |
| `clean_sim.sh` | Mata todos los procesos de PX4, Gazebo y bridges |
| `verify_camera.sh` | Verifica que los topics de cámara están publicando |
| `test_takeoff_land.py` | Test básico de takeoff y landing vía MAVSDK |
| `remove_target_qrs.sh` | Elimina QR targets (`qr_t1`..`qr_t4`) de Gazebo (simula competencia real) |

## Requirements

### PC (SITL)

- **OS**: Ubuntu 22.04 or 24.04
- **Software**: Gazebo Harmonic (or Fortress), PX4 v1.14+
- **ROS 2**: Humble (or Jazzy)
- **Bridges**: `ros-humble-ros-gz-image`, `ros-humble-ros-gz-bridge`
- **Python**: `mavsdk`, `asyncio`

### Jetson Orin Nano (Real)

- **OS**: Ubuntu 22.04 (JetPack 6.x)
- **ROS 2**: Humble
- **Paquetes**: `ros-humble-v4l2-camera`, `ros-humble-mavros`, `ros-humble-mavros-extras`
- **ZED SDK**: v4.x (desde stereolabs.com para JetPack)
- **zed-ros2-wrapper**: compilado desde source (`git clone --recursive`)
- **Pixhawk**: Conectada por USB, baudrate 57600
- **Cámaras**: ZED Mini (USB 3.0, frontal), Webcam USB (abajo)
