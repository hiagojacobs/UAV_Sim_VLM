# VLM Air ROS2 Workspace

Espacio de trabajo ROS2 Humble para la competencia VLM Air Emergency Service Indoor (Pro). Contiene la logica de mision autonoma del dron (navegacion, vision, scoring) y el entorno de simulacion con Gazebo Harmonic + PX4 SITL.

## Paquetes

### `vlm_mission`
Paquete principal de inteligencia del dron:

| Nodo | Descripcion |
|------|-------------|
| `mission_manager_node.py` | Maquina de estados principal, scoring, puente con MAVROS |
| `navigation_node.py` | Control de velocidad, seguimiento de linea, centrado, giros |
| `vision_detector_node.py` | Deteccion de linea, cruz roja T1, H marker, QR, debug overlay con scoring |
| `qr_reader_node.py` | Lectura de QR codes (pyzbar) a rate controlado |
| `obstacle_detector_node.py` | Deteccion de gates (amarillas/rojas) |
| `sim_vio_bridge.py` | Bridge VIO para simulacion |

Mas detalles en [`ros2_ws/src/vlm_mission/README.md`](src/vlm_mission/README.md).

### `uav_simulator`
Entorno de simulacion (Gazebo Harmonic + PX4 SITL):

- Mundos: `vlm_arena.sdf`, `vlm_challenge.sdf`, `vlm_moving_landing.sdf`, Petrobras (phase 1-4)
- Modelos: drone x500_vlm, QR markers (0.3x0.3m PBR), torre electrica, edificio, delivery marker, landing pad H, calles con linea punteada, gates
- Scripts: setup PX4, launch simulacion, generate QR codes, apply params, clean sim

Mas detalles en [`ros2_ws/src/uav_simulator/README.md`](src/uav_simulator/README.md).

## Instalacion y Construccion

### Opcion A: Devcontainer (Recomendado)
1. Abre la carpeta en VS Code / Cursor.
2. Presiona `F1` y selecciona "Dev Containers: Reopen in Container".
3. El entorno se construira y configurara automaticamente.

### Opcion B: Manual
1. Dependencias del sistema:
   ```bash
   sudo apt update
   sudo apt install -y libzbar0 ros-humble-mavros-msgs ros-humble-cv-bridge ros-humble-image-transport
   pip install pyzbar
   ```

2. Compilar:
   ```bash
   cd ros2_ws
   colcon build --symlink-install --packages-select vlm_mission uav_simulator
   source install/setup.bash
   ```

## Ejecucion

### 1. Entorno de Simulacion
Lanza PX4 + Gazebo (en una terminal distinta):
```bash
cd ros2_ws
source install/setup.bash
ros2 launch uav_simulator vlm_sim.launch.py
```

### 2. Nodos de Mision ROS2
Espera a que PX4 reporte "Ready for takeoff", luego:
```bash
source ros2_ws/install/setup.bash
ros2 launch vlm_mission vlm_mission.launch.py
```

### 3. Iniciar Mision
```bash
# Mision completa (T1 -> T2 -> T3 -> T4)
ros2 topic pub --once /vlm/mission_start std_msgs/msg/Bool "{data: true}"
```

### 4. Misiones individuales (Target 1-4)
```bash
ros2 topic pub --once /vlm/mission_1_start std_msgs/msg/Bool "{data: true}"  # Delivery
ros2 topic pub --once /vlm/mission_2_start std_msgs/msg/Bool "{data: true}"  # Tower
ros2 topic pub --once /vlm/mission_3_start std_msgs/msg/Bool "{data: true}"  # Building
ros2 topic pub --once /vlm/mission_4_start std_msgs/msg/Bool "{data: true}"  # Landing
```

Cada comando publica el target solicitado en `/vlm/requested_target` y luego inicia la mision.

## Flujo de Mision VLM

El dron sigue los QR codes del suelo para navegar la cuadricula de calles:

```
Takeoff (H)
  -> Lee QR -> Sigue linea punteada -> Gira segun QR -> ...
  -> T1: Centrado visual sobre cruz roja + Landing (delivery)
  -> Resume (re-arm + takeoff)
  -> T2: Orbit 360 de torre electrica (camara frontal, lee QR aisladores)
  -> T3: Orbit 360 de edificio (camara frontal, lee QR victimas)
  -> T4: Return to H + Centrado sobre H + Landing final
```

### Scoring

| Categoria | Puntos |
|-----------|--------|
| Navigation | +3 por destino alcanzado |
| Gates | +2 por gate pasado |
| Delivery | +5 (dist < 20cm), +3 (dist < 50cm) |
| Tower QR | +2 por QR de aislador leido |
| Building QR | +2 por QR de victima leido |
| Landing | +2 en pad, -0.5 fuera de pad |

Score visible en `/vlm/score` (JSON) y en el debug image overlay.

## Retorno a H (perdida de linea)

Si el dron pierde la linea punteada durante mas de `off_path_return_seconds` (default 2s), el navigation_node publica en `/vlm/return_to_h`. El mission_manager recibe la senal y hace volar al dron al landing pad para aterrizar.

Posicion del landing pad (deben coincidir con `vlm_arena.sdf`):
- `landing_pad_x`: -10.5
- `landing_pad_y`: -6.0

## Debug y Monitoreo

### Topics de debug image
```bash
ros2 run rqt_image_view rqt_image_view
```

| Topic | Contenido |
|-------|-----------|
| `/vlm/vision/debug_image` | Linea, T1, H, scoring panel, compass, nav state |
| `/vlm/qr_debug_image` | QR detection boxes y texto |
| `/vlm/obstacle_debug_image` | Detecciones de gates |

### Topics de estado
```bash
ros2 topic echo /vlm/mission_status    # Estado actual de la mision
ros2 topic echo /vlm/score             # Scoring JSON
ros2 topic echo /vlm/nav_state         # Estado de navegacion
```

## Notas Importantes (Python Environment)

Si usas Conda o Miniconda, los scripts usan el shebang `#!/usr/bin/python3` para forzar el Python del sistema (3.10), compatible con ROS2 Humble.

Se recomienda desactivar conda antes de lanzar los nodos:
```bash
conda deactivate
```
