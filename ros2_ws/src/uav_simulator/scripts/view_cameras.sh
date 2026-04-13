#!/bin/bash
# View drone camera feeds (forward and down) in ROS2.
# Run after the simulation and bridge are up (e.g. after launch_vlm.sh).

set -e

# ROS 2 Humble uses Python 3.10; conda's Python 3.13 breaks rclpy. Deactivate conda for this script.
if [ -n "${CONDA_DEFAULT_ENV:-}" ]; then
    echo "Conda activo ($CONDA_DEFAULT_ENV). Desactivando para usar ROS 2 (Python 3.10)..."
    _CONDA_BASE="$(conda info --base 2>/dev/null)"
    if [ -n "$_CONDA_BASE" ] && [ -f "$_CONDA_BASE/etc/profile.d/conda.sh" ]; then
        source "$_CONDA_BASE/etc/profile.d/conda.sh"
        conda deactivate
    fi
    unset CONDA_DEFAULT_ENV CONDA_PREFIX
fi

if [ -f /opt/ros/humble/setup.bash ]; then
    source /opt/ros/humble/setup.bash
elif [ -f /opt/ros/jazzy/setup.bash ]; then
    source /opt/ros/jazzy/setup.bash
fi

if ! command -v ros2 &>/dev/null; then
    echo "ROS 2 no encontrado. Ejecuta: source /opt/ros/humble/setup.bash"
    exit 1
fi

echo "Comprobando topics de cámara..."
if ! ros2 topic list | grep -q '/camera/'; then
    echo "No se ven topics /camera/*. Asegúrate de:"
    echo "  1. Tener la simulación en marcha (scripts/launch_vlm.sh)"
    echo "  2. Que el bridge de imágenes esté activo (se lanza con launch_vlm.sh)"
    echo ""
    read -p "¿Continuar de todos modos? [y/N] " -n 1 -r; echo
    [[ ! $REPLY =~ ^[Yy]$ ]] && exit 1
fi

# Comprobar si cada topic tiene publicador (bridge conectado)
for topic in /camera/down/image_raw /camera/forward/image_raw; do
    if ros2 topic list | grep -q "^${topic}$"; then
        PUB=$(ros2 topic info "$topic" 2>/dev/null | grep "Publisher count" || true)
        if echo "$PUB" | grep -q "Publisher count: 0"; then
            echo "Aviso: $topic no tiene publicador (bridge de cámara delantera puede usar otro nombre en gz)."
            echo "  Si la cámara delantera no se ve: gz topic -l | grep -i image  (con sim en marcha)"
        fi
    fi
done

echo ""
echo "Abriendo visor de imágenes (rqt_image_view)."
echo "En el desplegable superior elige:"
echo "  - /camera/down/image_raw      (cámara inferior)"
echo "  - /camera/forward/image_raw   (cámara delantera)"
echo "Para ver las dos a la vez: Plugins -> Visualization -> Image View (añade otro panel)."
echo ""
echo "Si la cámara delantera no aparece o no muestra imagen, el bridge puede estar"
echo "suscrito a un topic gz que no existe. launch_vlm.sh prueba IMX214 y StereoOV7251."
echo ""

exec ros2 run rqt_image_view rqt_image_view
