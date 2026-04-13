#!/bin/bash
# =============================================================================
# launch_vlm_headless.sh — Simulación VLM sin GUI (modo servidor remoto)
# =============================================================================
#
# Lanza PX4 SITL + Gazebo en modo servidor puro (sin ventana).
# El visualizador 3D puede conectarse desde otra PC con:
#
#   ./gz_remote_gui.sh <IP_DE_ESTE_HOST>
#
# Uso:
#   ./launch_vlm_headless.sh [mundo] [vehiculo] [config_dron]
#
#   Mundos disponibles: arena | challenge | moving | race | outdoor
#
# Ejemplos:
#   ./launch_vlm_headless.sh moving                  # pad móvil (default)
#   ./launch_vlm_headless.sh race x500_vlm          # carrera
#   ./launch_vlm_headless.sh moving x500_vlm vlm_drone
#
# Variables de entorno opcionales:
#   GZ_PARTITION   Nombre de partición Gazebo Transport (default: vlm_remote)
#                  Debe coincidir con el de gz_remote_gui.sh en la PC remota.
#   NET_IFACE      Interfaz de red para detectar IP (default: auto-detect)
#
# Requiere: Gazebo Harmonic (gz-sim >= 8), PX4-Autopilot, ROS 2 Humble/Jazzy
# =============================================================================

set -e

REAL_SCRIPT_PATH=$(readlink -f "${BASH_SOURCE[0]}")
SCRIPT_DIR=$(dirname "$REAL_SCRIPT_PATH")

# ---- Argumentos ----
WORLD_ARG="${1:-moving}"
VEHICLE="${2:-x500_vlm}"
DRONE_CONFIG="${3:-vlm_drone}"

# ---- Detectar IP de red del host (para Gazebo Transport) ----
if [ -n "${NET_IFACE:-}" ]; then
    HOST_IP=$(ip -4 addr show "$NET_IFACE" 2>/dev/null \
              | grep -oP '(?<=inet\s)\d+\.\d+\.\d+\.\d+' | head -1)
else
    # Preferir interfaz cableada (eth0, enp*) sobre WiFi (wlan*, wlp*)
    HOST_IP=$(ip -4 route get 8.8.8.8 2>/dev/null \
              | grep -oP 'src \K[\d.]+' | head -1)
fi

if [ -z "$HOST_IP" ]; then
    echo "[Headless] ERROR: No se pudo detectar la IP de red."
    echo "  Establece la IP manualmente: export HOST_IP=192.168.x.x"
    exit 1
fi

# ---- Partición Gazebo Transport ----
# Una partición aísla este servidor para que solo el GUI correcto se conecte.
GZ_PARTITION="${GZ_PARTITION:-vlm_remote}"

echo "========================================================"
echo "  VLM Headless Simulation Server"
echo "========================================================"
echo "  Mundo       : $WORLD_ARG"
echo "  Vehículo    : $VEHICLE"
echo "  Host IP     : $HOST_IP"
echo "  GZ_PARTITION: $GZ_PARTITION"
echo ""
echo "  Para ver en PC remota:"
echo "    ./gz_remote_gui.sh $HOST_IP"
echo ""
echo "  Para ver topics ROS2 en PC remota:"
echo "    export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}"
echo "    ros2 topic list"
echo "========================================================"
echo ""

# ---- Variables de entorno para Gazebo sin GUI ----

# Deshabilitar renderizado de pantalla (Gazebo Harmonic soporta renderizado
# offscreen para sensores de cámara sin necesitar display físico).
export GZ_HEADLESS_RENDERING=1

# Sin display X11 (evita intentos de abrir ventana en Jetson sin monitor)
unset DISPLAY

# IP de red para que Gazebo Transport escuche en la interfaz correcta
# (no solo en loopback 127.0.0.1)
export GZ_IP="$HOST_IP"

# Partición de transporte: aísla este servidor Gazebo
export GZ_PARTITION="$GZ_PARTITION"

# ROS2 visible en red local
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export ROS_LOCALHOST_ONLY=0

# Forzar RMW a CycloneDDS (mejor soporte multicast en LAN)
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"

echo "[Headless] GZ_IP=$GZ_IP  GZ_PARTITION=$GZ_PARTITION"
echo "[Headless] ROS_DOMAIN_ID=$ROS_DOMAIN_ID  RMW=$RMW_IMPLEMENTATION"
echo "[Headless] Iniciando simulación (sin ventana)..."
echo ""

# ---- Imprimir info de conexión cada 30 s en background ----
(
    sleep 35
    while true; do
        echo ""
        echo "─── Servidor activo ─────────────────────────────────────"
        echo "  PC remota → ./gz_remote_gui.sh $HOST_IP"
        echo "  ROS2      → export ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
        echo "              ros2 topic list"
        echo "─────────────────────────────────────────────────────────"
        sleep 60
    done
) &
INFO_PID=$!
trap "kill $INFO_PID 2>/dev/null; exit" INT TERM EXIT

# ---- Delegar al launcher principal ----
# Pasamos SKIP_CLEAN para evitar doble limpieza si se llama desde otro script.
exec "$SCRIPT_DIR/launch_vlm.sh" "$VEHICLE" "$WORLD_ARG" "$DRONE_CONFIG"
