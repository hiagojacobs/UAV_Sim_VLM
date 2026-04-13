#!/bin/bash
# =============================================================================
# gz_remote_gui.sh — Conectar visualizador Gazebo a servidor remoto
# =============================================================================
#
# Ejecutar en la PC REMOTA (no en el Jetson) para ver el mundo 3D de Gazebo
# corriendo en el servidor headless.
#
# Prerrequisito en la PC remota:
#   sudo apt install gz-harmonic       # misma versión que el servidor
#   sudo apt install ros-humble-desktop  # opcional, para RViz2 / rqt
#
# Uso:
#   ./gz_remote_gui.sh <IP_DEL_SERVIDOR>
#   ./gz_remote_gui.sh 192.168.1.50
#
# Variables de entorno opcionales:
#   GZ_PARTITION   Debe coincidir con launch_vlm_headless.sh (default: vlm_remote)
#   ROS_DOMAIN_ID  Para ver topics ROS2 del servidor (default: 42)
#
# El script también configura ROS2 para que puedas abrir RViz2 o
# rqt_image_view en otra terminal sin configuración adicional.
# =============================================================================

set -e

SERVER_IP="${1:-}"

if [ -z "$SERVER_IP" ]; then
    echo "Uso: $0 <IP_del_servidor>"
    echo "Ejemplo: $0 192.168.1.50"
    echo ""
    echo "La IP la muestra launch_vlm_headless.sh al arrancar."
    exit 1
fi

GZ_PARTITION="${GZ_PARTITION:-vlm_remote}"
ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"

# ---- Verificar que gz está instalado ----
if ! command -v gz &>/dev/null; then
    echo "[Error] 'gz' no encontrado. Instala Gazebo Harmonic:"
    echo ""
    echo "  Ubuntu 22.04 (Humble):"
    echo "    sudo apt install gz-harmonic"
    echo ""
    echo "  O sigue: https://gazebosim.org/docs/harmonic/install_ubuntu"
    exit 1
fi

GZ_VERSION=$(gz sim --version 2>&1 | grep -oP '\d+\.\d+' | head -1 || echo "?")
echo "========================================================"
echo "  Gazebo Remote GUI"
echo "========================================================"
echo "  Servidor IP  : $SERVER_IP"
echo "  GZ_PARTITION : $GZ_PARTITION"
echo "  Versión gz   : $GZ_VERSION"
echo "  ROS_DOMAIN_ID: $ROS_DOMAIN_ID  (para topics ROS2)"
echo "========================================================"
echo ""
echo "  Controles Gazebo:"
echo "    Rotar vista    : clic izquierdo + arrastrar"
echo "    Hacer zoom     : rueda del ratón"
echo "    Mover vista    : clic central + arrastrar"
echo "    Seleccionar    : clic en modelo"
echo ""
echo "  Para abrir RViz2 en otra terminal:"
echo "    export ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
echo "    export ROS_LOCALHOST_ONLY=0"
echo "    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp"
echo "    rviz2"
echo ""
echo "  Para ver cámaras en otra terminal:"
echo "    export ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
echo "    export ROS_LOCALHOST_ONLY=0"
echo "    ros2 run rqt_image_view rqt_image_view"
echo "========================================================"
echo ""
echo "[GUI] Conectando a $SERVER_IP ..."

# ---- Variables Gazebo Transport para conexión remota ----
export GZ_IP="$SERVER_IP"
export GZ_PARTITION="$GZ_PARTITION"

# Desactivar descubrimiento multicast local (conectamos directamente por IP)
export GZ_RELAY="$SERVER_IP"

# ---- Variables ROS2 (útiles si abres más terminales desde este shell) ----
export ROS_DOMAIN_ID="$ROS_DOMAIN_ID"
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"

# Guardar env en archivo temporal para que otras terminales puedan sourcear
ENV_FILE="/tmp/vlm_remote_env.sh"
cat > "$ENV_FILE" << EOF
# Generado por gz_remote_gui.sh — source este archivo en nuevas terminales
export GZ_IP=$SERVER_IP
export GZ_PARTITION=$GZ_PARTITION
export GZ_RELAY=$SERVER_IP
export ROS_DOMAIN_ID=$ROS_DOMAIN_ID
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}
EOF
echo "[GUI] Variables de entorno guardadas en $ENV_FILE"
echo "      Para nuevas terminales: source $ENV_FILE"
echo ""

# ---- Lanzar solo el cliente GUI (-g = GUI only) ----
# -g indica a gz sim que NO inicie un servidor propio, sino que se conecte
# al servidor ya corriendo en GZ_IP.
exec gz sim -g
