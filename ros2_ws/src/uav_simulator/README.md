# UAV Simulator Package

Paquete de simulacion para la competencia VLM Air Emergency Service Indoor y PETROBRAS Robotics Challenge. Gestiona mundos Gazebo Harmonic, modelos custom del drone (`x500_vlm`), modelos de la arena (QRs, torre electrica, edificio, delivery marker, landing pad) y scripts de automatizacion.

## Package Structure

```
uav_simulator/
  launch/           # ROS 2 launch files
  models/            # Modelos Gazebo custom
    x500_vlm/       # Drone con camaras down + forward
    qr_marker/       # QR codes de navegacion (0.3x0.3m, PBR)
    electrical_tower/# Torre electrica tipo pilon (Mission 2)
    tall_building/   # Edificio alto (Mission 3)
    delivery_marker/ # Cruz roja para entrega (Mission 1)
    landing_pad/     # Pad H de aterrizaje (Mission 4)
    street_section/  # Secciones de calle con linea punteada
    gate_obstacle/   # Gates roja y amarilla (obstaculos)
    coastal_base/    # Base costeira Petrobras (2m×1.5m, elevada 0.5m)
    ground_base/     # Base terrestre Petrobras (1m×1m, suelo)
    suspended_platform/ # Plataforma suspensa Petrobras (1m×1m pad + pier, 1.25m)
    orange_pipeline/ # Oleoduto PVC Ø300mm (10m, diagonal)
    gas_display/     # Display digital gas CH4 (Fase 3)
    package_cube/    # Cubo negro con QR (Fase 4)
  worlds/            # Mundos Gazebo (.sdf)
  scripts/           # Bash/Python automation
  config/            # PX4 parameter files
  docs/
    arena_layout.md  # Mapa de arena, targets, QR codes, modelos custom
    setup.md         # Setup inicial, troubleshooting, scripts utilitarios
```

## Launchers

### VLM Simulation (`vlm_sim.launch.py`)

Launches PX4 SITL + Gazebo Harmonic with the VLM Air arena. Internally calls `scripts/launch_vlm.sh`.

**ROS 2 launch:**
```bash
ros2 launch uav_simulator vlm_sim.launch.py vehicle:=x500_vlm world_mode:=arena
```

**Bash directo:**
```bash
./scripts/launch_vlm.sh x500_vlm [arena|challenge|moving|outdoor|race] [vlm_drone|vlm_drone_gps]
```

**Argumentos:**

| Argumento | Default | Descripcion |
|-----------|---------|-------------|
| `vehicle` | `x500_vlm` | Modelo del drone a spawnear |
| `world_mode` | `arena` | Modo del mundo (ver tabla abajo) |
| `drone_config` | `vlm_drone` | Archivo de parametros PX4 (`vlm_drone` = vision-only, `vlm_drone_gps` = GPS habilitado) |

**Modos de mundo disponibles:**

| Modo | World SDF | Spawn position | Descripcion |
|------|-----------|----------------|-------------|
| `arena` | `vlm_arena.sdf` | (-10.5, -6, 0.05) | Arena principal VLM con cuadricula de calles, QRs de navegacion y targets |
| `challenge` | `vlm_challenge.sdf` | (-3, 0, 1.0) | Modo con obstaculos moviles |
| `moving` | `vlm_moving_landing.sdf` | (-3, 0, 1.0) | Landing pad en movimiento |
| `outdoor` | `vlm_outdoor.sdf` | (-40, -40, 0.05) | Arena outdoor Emergency Service (100x100m, GPS waypoints) |
| `race` | `vlm_autonomous_race.sdf` | (0, -6, 0.05) | Autonomous Race (5 gates magenta, guide line, 30x30m) |

**Configuraciones de drone:**

| Config | Archivo | Descripcion |
|--------|---------|-------------|
| `vlm_drone` | `config/vlm_drone.yaml` | GPS-denied, vision-only (EKF2 con VIO, sin magnetometro, indoor) |
| `vlm_drone_gps` | `config/vlm_drone_gps.yaml` | GPS habilitado (EKF2 con GPS + baro + magnetometro, outdoor) |

**Ejemplos:**
```bash
# Indoor sin GPS (default)
ros2 launch uav_simulator vlm_sim.launch.py

# Outdoor con GPS
ros2 launch uav_simulator vlm_sim.launch.py world_mode:=outdoor drone_config:=vlm_drone_gps

# Race (indoor, vision-only)
ros2 launch uav_simulator vlm_sim.launch.py world_mode:=race
```

**Que hace `launch_vlm.sh` al ejecutarse:**
1. Limpia procesos anteriores de PX4/Gazebo (`clean_sim.sh`)
2. Configura `GZ_SIM_RESOURCE_PATH` para que Gazebo encuentre modelos y mundos
3. Detecta GPU NVIDIA y activa offload para renderizado
4. Lanza PX4 SITL con `make px4_sitl gz_<vehicle>_<world>`
5. En background: espera 25s y levanta los bridges de camaras (ros_gz_image) para publicar en `/camera/down/image_raw` y `/camera/forward/image_raw`
6. En background: espera 12s y aplica parametros PX4 (`apply_params.py --config <drone_config>`)

---

### VLM Challenges (`vlm_challenge.launch.py`)

Launcher dedicado para los distintos challenges VLM. Usa el mismo `launch_vlm.sh` pero expone el argumento `challenge` de forma explicita.

```bash
ros2 launch uav_simulator vlm_challenge.launch.py challenge:=arena
ros2 launch uav_simulator vlm_challenge.launch.py challenge:=challenge
ros2 launch uav_simulator vlm_challenge.launch.py challenge:=moving
```

**Argumentos:**

| Argumento | Default | Descripcion |
|-----------|---------|-------------|
| `vehicle` | `x500_vlm` | Modelo del drone |
| `challenge` | `arena` | Challenge a cargar (ver tabla abajo) |

**Challenges disponibles:**

| Challenge | World SDF | Spawn | Descripcion |
|-----------|-----------|-------|-------------|
| `arena` | `vlm_arena.sdf` | (-10.5, -6, 0.05) | Arena principal con cuadricula, QRs y targets |
| `challenge` | `vlm_challenge.sdf` | (-3, 0, 1.0) | Arena con gate obstacles moviles |
| `moving` | `vlm_moving_landing.sdf` | (-3, 0, 1.0) | Arena con landing pad en movimiento |

---

### PETROBRAS Simulation (`petrobras_sim.launch.py`)

Launches PX4 SITL + Gazebo Harmonic con los mundos de la competencia Petrobras. Internamente llama a `scripts/launch_petrobras.sh`, que se encarga de:

- Lanzar PX4 SITL con el modelo `x500_vlm` y el mundo de la fase seleccionada
- Levantar el Gazebo-ROS bridge (image_bridge + parameter_bridge) para cámaras y odometría
- Configurar parámetros PX4 del EKF vía `apply_params.py`
- Limpiar procesos previos con `clean_sim.sh`
- Posicionar el dron en el spawn point correcto

**ROS 2 launch:**
```bash
ros2 launch uav_simulator petrobras_sim.launch.py vehicle:=x500_vlm phase:=phase1
```

**Bash directo:**
```bash
./scripts/launch_petrobras.sh x500_vlm [phase1|phase2|phase3|phase4]
```

**Argumentos:**

| Argumento | Default | Descripcion |
|-----------|---------|-------------|
| `vehicle` | `x500_vlm` | Modelo del drone |
| `phase` | `phase1` | Fase de la competencia |

**Fases disponibles:**

| Fase | World SDF | Descripcion |
|------|-----------|-------------|
| `phase1` (o vacio) | `petrobras_arena.sdf` | Localization and Mapping |
| `phase2` | `petrobras_phase2.sdf` | Defect Detection |
| `phase3` | `petrobras_phase3.sdf` | Gas Monitoring |
| `phase4` | `petrobras_phase4.sdf` | Equipment Transport |

---

## Setup Inicial

### 1. Configurar PX4
```bash
./scripts/setup_px4.sh
```

### 2. Build del paquete ROS 2
```bash
cd ros2_ws
colcon build --symlink-install --packages-select uav_simulator
source install/setup.bash
```

### 3. Instalar bridge Gazebo-ROS (si no esta instalado)
```bash
./scripts/install_ros_gz_harmonic.sh
```

## Matar todos los procesos

Si la simulacion queda colgada o necesitas reiniciar limpio, usa `clean_sim.sh` o los comandos manuales:

```bash
# Opcion 1: Script automatico (mata todo y limpia /tmp)
./scripts/clean_sim.sh

# Opcion 2: Comandos manuales con pkill
pkill -9 -f px4              # PX4 SITL
pkill -9 -f "gz sim"         # Gazebo Harmonic
pkill -9 -f gz               # Procesos gz restantes
pkill -9 -f gazebo           # Gazebo clasico
pkill -9 -f mavsdk_server    # MAVSDK
pkill -9 -f image_bridge     # Bridge de camaras Gazebo->ROS
pkill -9 -f ros_gz_bridge    # Bridge generico Gazebo->ROS
pkill -9 -f mavros_node      # MAVROS
pkill -9 -f mission_manager_node.py
pkill -9 -f navigation_node.py
pkill -9 -f qr_reader_node.py
pkill -9 -f obstacle_detector_node.py
pkill -9 -f vision_detector_node.py

# Limpiar temporales
rm -rf /tmp/px4* /tmp/gz*
```

## Scripts Utilitarios

| Script | Descripcion |
|--------|-------------|
| `regenerate_arena.py` | Regenera `vlm_arena.sdf` con la cuadricula de calles |
| `generate_qr_codes.py` | Genera texturas PNG de los QR de navegacion (RGB, 400x400px) |
| `generate_challenge.py` | Genera mundo challenge con obstaculos |
| `generate_petrobras_world.py` | Genera mundos Petrobras |
| `apply_params.py` | Aplica parametros PX4 via MAVLink. Uso: `python3 apply_params.py [--config vlm_drone_gps]` |
| `apply_params.sh` | Wrapper bash para `apply_params.py` |
| `clean_sim.sh` | Mata todos los procesos de PX4, Gazebo y bridges |
| `verify_camera.sh` | Verifica que los topics de camara estan publicando |
| `view_cameras.sh` | Abre visualizacion de las camaras del drone |
| `test_takeoff_land.py` | Test basico de takeoff y landing via MAVSDK |
| `test_mission.py` | Test de una mision completa |
| `move_landing_pad.py` | Mueve el landing pad (para modo moving) |
| `move_cone.py` | Mueve un cono en el mundo |

## Arena VLM - Layout

El mundo `vlm_arena.sdf` tiene una cuadricula de calles con QRs de navegacion en cada interseccion:

```
                                              T1(6,10.5)
                                              Delivery marker
                                                  |
         NW(-6,6)---N(0,6)---NE(6,6)         T2(9,6)
          |          |          |              Tower
         W(-6,0)---C(0,0)---E(6,0)
          |          |          |
H(-10.5,-6)--SW(-6,-6)--S(0,-6)--SE(6,-6)
Landing pad                         Building T3(6,-6)
```

### Targets

| Target | Posicion | Modelo | Mision |
|--------|----------|--------|--------|
| T1 | (6, 10.5) | `delivery_marker` (cruz roja) | First Aid Kit delivery + landing |
| T2 | (9, 6) | `electrical_tower` (pilon electrico) | Orbit inspection de aisladores |
| T3 | (6, -6) | `tall_building` | Orbit scan de victimas |
| T4 | (-10.5, -6) | `landing_pad` (H azul/blanca) | Return home + landing final |

### QR Codes de Navegacion

QR codes en el suelo (0.3x0.3m) en cada interseccion. Material PBR con roughness=1.0, metalness=0.0 para maxima legibilidad.

Formato de datos: `DIR_T1,DIR_T2,DIR_T3,DIR_T4,TARGET`

Para regenerar los QR codes:
```bash
cd ros2_ws/src/uav_simulator
python3 scripts/generate_qr_codes.py
```

### Modelos Custom

- **electrical_tower**: Pilon electrico tipo torre de transmision (4 patas, travesanos, aisladores). Basado en Figura 4 del reglamento VLM. Incluye QR codes en los aisladores para Mission 2.
- **tall_building**: Edificio de 3m de altura. QR codes de victimas en las caras laterales para Mission 3.
- **delivery_marker**: Cruz roja en el suelo (1x1m) para centrado visual de entrega.
- **landing_pad**: Pad con letra H blanca sobre fondo azul para landing final.
- **x500_vlm**: Drone X500 con camara downward (640x480) y camara forward (640x480).
- **street_section**: Secciones de calle con linea punteada central negra para line following.

## Documentación Extendida

| Documento | Contenido |
|-----------|-----------|
| [docs/arena_layout.md](docs/arena_layout.md) | Mapa de la arena, posición de targets, QR codes, modelos custom, mundos disponibles |
| [docs/setup.md](docs/setup.md) | Setup inicial, troubleshooting (arming, cámaras, bridges), scripts utilitarios, requirements |
