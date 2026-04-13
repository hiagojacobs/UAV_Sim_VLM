# Visualización Remota — Gazebo Headless + GUI en PC Remota

Este documento describe cómo ejecutar la simulación **sin pantalla** en un
host embebido (Jetson Orin Nano u otro) y conectar el visualizador 3D de
Gazebo desde **otra PC** en la misma red local.

```
┌───────────────────────────────┐         ┌────────────────────────────┐
│  SERVIDOR (Jetson / PC sim)   │   LAN   │  CLIENTE (PC de desarrollo) │
│                               │ ──────► │                            │
│  PX4 SITL                     │         │  gz sim -g  (ventana 3D)   │
│  Gazebo server (sin GUI)      │         │  RViz2      (topics ROS2)  │
│  MAVROS + vlm_copilot nodes      │         │  rqt_image_view (cámaras)  │
│  Ollama (VLM)                 │         │  vlm_prompt_cli.py         │
└───────────────────────────────┘         └────────────────────────────┘
```

---

## Arquitectura

El visualizador de Gazebo está dividido en dos procesos independientes:

| Proceso | Flag | Rol |
|---------|------|-----|
| `gz sim -s` | servidor | Física, plugins, sensores — corre en el Jetson |
| `gz sim -g` | cliente GUI | Ventana 3D — corre en la PC remota |

La comunicación entre ambos usa **Gazebo Transport** (ZeroMQ sobre TCP/UDP),
que funciona en redes locales sin configuración de middleware adicional.

ROS2 usa **DDS** (CycloneDDS recomendado), que también es nativo en LAN con
el mismo `ROS_DOMAIN_ID`.

---

## Requisitos

### En el servidor (Jetson / host de simulación)

| Componente | Versión |
|---|---|
| Ubuntu | 22.04 LTS |
| ROS 2 | Humble |
| Gazebo | Harmonic (gz-sim 8) |
| PX4-Autopilot | compilado con target `gz_*` |
| `rmw_cyclonedds_cpp` | `sudo apt install ros-humble-rmw-cyclonedds-cpp` |

### En la PC remota (solo visualiza)

| Componente | Notas |
|---|---|
| Ubuntu 22.04 | o derivada |
| **Gazebo Harmonic** | `sudo apt install gz-harmonic` — **misma versión que el servidor** |
| ROS 2 Humble | `sudo apt install ros-humble-desktop` — opcional, para RViz2 / rqt |
| `rmw_cyclonedds_cpp` | `sudo apt install ros-humble-rmw-cyclonedds-cpp` |

> **Importante:** El cliente y el servidor deben tener la **misma versión
> mayor de Gazebo** (ambos Harmonic = gz-sim 8.x). Versiones distintas son
> incompatibles a nivel de protocolo de transporte.

---

## Instalación rápida en la PC remota

```bash
# Gazebo Harmonic
sudo apt install lsb-release wget gnupg curl
sudo curl https://packages.osrfoundation.org/gazebo.gpg \
    --output /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) \
    signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] \
    http://packages.osrfoundation.org/gazebo/ubuntu-stable \
    $(lsb_release -cs) main" \
    | sudo tee /etc/apt/sources.list.d/gazebo-stable.list
sudo apt update && sudo apt install gz-harmonic

# ROS 2 Humble (si no está instalado)
sudo apt install ros-humble-desktop ros-humble-rmw-cyclonedds-cpp

# Herramientas de visualización
sudo apt install ros-humble-rqt-image-view ros-humble-rviz2
```

---

## Paso a paso

### 1 — En el servidor: lanzar la simulación headless

```bash
cd ~/Desarrollo/uav_sim

# Opción A — script dedicado (recomendado)
./ros2_ws/src/uav_simulator/scripts/launch_vlm_headless.sh moving

# Opción B — equivalente manual con variables explícitas
export GZ_HEADLESS_RENDERING=1
export GZ_IP=$(ip -4 route get 8.8.8.8 | grep -oP 'src \K[\d.]+')
export GZ_PARTITION=vlm_remote
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
unset DISPLAY
./ros2_ws/src/uav_simulator/scripts/launch_vlm.sh x500_vlm moving
```

El script imprime la IP del servidor al arrancar:

```
========================================================
  VLM Headless Simulation Server
========================================================
  Host IP     : 192.168.1.50        ← esta IP necesitas en la PC remota
  GZ_PARTITION: vlm_remote
  ...
```

### 2 — En el servidor: lanzar el stack ROS2

En otra terminal del servidor:

```bash
cd ~/Desarrollo/uav_sim
source ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

# Misión VLM
ros2 launch vlm_copilot vlm_copilot.launch.py

# O misión clásica
ros2 launch vlm_mission vlm_challenge.launch.py
```

### 3 — En la PC remota: conectar el GUI de Gazebo

Copia el script al equipo remoto o ejecútalo directamente desde el repo
montado en red:

```bash
# Descarga o copia el script
scp usuario@jetson-ip:~/Desarrollo/uav_sim/ros2_ws/src/uav_simulator/scripts/gz_remote_gui.sh .
chmod +x gz_remote_gui.sh

# Conectar (reemplaza con la IP real del servidor)
./gz_remote_gui.sh 192.168.1.50
```

Se abre la ventana 3D de Gazebo con el mundo y el dron en tiempo real.

### 4 — En la PC remota: herramientas ROS2 adicionales

En terminales adicionales, primero carga las variables guardadas por el script:

```bash
source /tmp/vlm_remote_env.sh   # generado automáticamente por gz_remote_gui.sh
source /opt/ros/humble/setup.bash
```

Luego puedes usar cualquier herramienta ROS2:

```bash
# Ver todos los topics del servidor
ros2 topic list

# Monitorear decisiones del VLM
ros2 topic echo /vlm/vlm/action
ros2 topic echo /vlm/vlm/reasoning

# Ver cámaras (forward + debug annotated)
ros2 run rqt_image_view rqt_image_view
# Seleccionar: /camera/forward/image_raw  o  /vlm/vlm/debug_image

# RViz2 completo
rviz2

# Enviar instrucción al VLM desde la PC remota
ros2 topic pub /vlm/vlm/user_prompt std_msgs/msg/String \
    "data: 'busca el marcador rojo a la derecha'" --once

# Si tienes vlm_copilot instalado en la PC remota
ros2 run vlm_copilot vlm_prompt_cli.py
```

---

## Variables de entorno — referencia completa

| Variable | Servidor | PC remota | Descripción |
|---|---|---|---|
| `GZ_IP` | IP de red del Jetson | IP del servidor | IP donde escucha Gazebo Transport |
| `GZ_PARTITION` | `vlm_remote` | `vlm_remote` | **Debe coincidir** en ambos lados |
| `GZ_RELAY` | — | IP del servidor | Conexión directa sin multicast |
| `GZ_HEADLESS_RENDERING` | `1` | — | Deshabilita ventana en el servidor |
| `ROS_DOMAIN_ID` | `42` | `42` | **Debe coincidir** en ambos lados |
| `ROS_LOCALHOST_ONLY` | `0` | `0` | Permite topics en red local |
| `RMW_IMPLEMENTATION` | `rmw_cyclonedds_cpp` | `rmw_cyclonedds_cpp` | Mejor soporte LAN |

---

## Troubleshooting

### El GUI de Gazebo se abre pero está vacío / no carga el mundo

**Causa:** Versiones de Gazebo incompatibles, o `GZ_PARTITION` no coincide.

```bash
# Verificar versiones en ambas máquinas (deben coincidir en major.minor)
gz sim --version

# Verificar partición
echo $GZ_PARTITION   # debe ser "vlm_remote" en ambos lados
```

### No se ven topics ROS2 desde la PC remota

```bash
# Verificar ROS_DOMAIN_ID igual en ambas máquinas
echo $ROS_DOMAIN_ID

# Verificar ROS_LOCALHOST_ONLY desactivado
echo $ROS_LOCALHOST_ONLY   # debe ser 0

# Probar con ping primero
ping ip-del-servidor

# Si el router bloquea multicast DDS, usar unicast explícito:
export CYCLONEDDS_URI="<CycloneDDS><Domain><Discovery>
  <ParticipantIndex>auto</ParticipantIndex>
  <Peers><Peer address=\"IP_DEL_SERVIDOR\"/></Peers>
</Discovery></Domain></CycloneDDS>"
```

### Las imágenes de cámara no llegan (ancho de banda)

```bash
# En el servidor: comprimir antes de publicar en red
ros2 run image_transport republish raw compressed \
    --ros-args -r in:=/camera/forward/image_raw \
               -r out/compressed:=/camera/forward/image_raw

# En la PC remota: usar el topic comprimido
ros2 run rqt_image_view rqt_image_view
# Seleccionar: /camera/forward/image_raw/compressed
```

### Gazebo en el servidor intenta abrir ventana (error DISPLAY)

```bash
# Asegurarse de que DISPLAY esté vacía antes de lanzar
unset DISPLAY
export GZ_HEADLESS_RENDERING=1
```

### El servidor no escucha en la IP de red (solo en loopback)

```bash
# Verificar que GZ_IP es la IP de red, no 127.0.0.1
echo $GZ_IP   # debe ser 192.168.x.x

# Si es 127.0.0.1, establecerla manualmente:
export GZ_IP=$(ip -4 route get 8.8.8.8 | grep -oP 'src \K[\d.]+')
```

---

## Mundos disponibles

| Argumento | Mundo Gazebo | Descripción |
|---|---|---|
| `moving` | `vlm_moving_landing` | Pad de aterrizaje móvil (misión VLM) |
| `race` | `vlm_autonomous_race` | Carrera con gates |
| `challenge` | `vlm_challenge` | Arena de desafío |
| `arena` | `vlm_arena` | Arena genérica |
| `outdoor` | `vlm_outdoor` | Escenario exterior |

```bash
# Ejemplos
./launch_vlm_headless.sh moving           # pad móvil
./launch_vlm_headless.sh race             # carrera
./launch_vlm_headless.sh challenge        # desafío
```

---

## Diagrama de red

```
LAN (misma subred)
│
├── SERVIDOR (Jetson / PC con simulación)
│   ├── IP: 192.168.1.50
│   ├── Gazebo server  ← TCP/UDP 11345  (Gazebo Transport)
│   ├── DDS/CycloneDDS ← UDP 7400-7500 (ROS2 topics)
│   └── PX4 SITL       ← UDP 14540     (MAVROS)
│
└── PC REMOTA
    ├── gz sim -g      → TCP 192.168.1.50:11345
    ├── rviz2          → DDS discovery automático
    └── rqt_image_view → DDS discovery automático
```

Los únicos puertos que necesitas abrir en el firewall del servidor:

```bash
# En el servidor (si hay ufw activo)
sudo ufw allow 11345/tcp    # Gazebo Transport (GUI)
sudo ufw allow 11345/udp    # Gazebo Transport (descubrimiento)
sudo ufw allow 7400:7500/udp  # DDS / ROS2 topics
```
