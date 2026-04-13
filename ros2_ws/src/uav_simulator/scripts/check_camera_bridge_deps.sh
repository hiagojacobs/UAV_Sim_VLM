#!/bin/bash
# Comprueba dependencias para el bridge de cámaras (Gazebo -> ROS 2).
# El bridge ros_gz_image usa gz-transport 11 (Fortress); gz-sim 8 (Harmonic) usa transport 13.
# Si no coinciden, el bridge no puede recibir temas de la simulación.

set -e

echo "=========================================="
echo "Comprobación de dependencias (bridge cámaras)"
echo "=========================================="

# ROS 2
echo ""
echo "1. ROS 2 Humble"
if [ -f /opt/ros/humble/setup.bash ]; then
    source /opt/ros/humble/setup.bash
    echo "   OK: /opt/ros/humble encontrado"
else
    echo "   FALTA: source /opt/ros/humble/setup.bash (o instalar ros-humble-desktop)"
    exit 1
fi

echo ""
echo "2. Bridge de imágenes (ros_gz)"
HARMONIC_IMAGE=""
if ros2 pkg list 2>/dev/null | grep -q ros_gzharmonic_image; then
    echo "   OK: ros_gzharmonic_image instalado (Harmonic, transport 13)"
    HARMONIC_IMAGE=1
elif ros2 pkg list 2>/dev/null | grep -q ros_gz_image; then
    echo "   ros_gz_image instalado (Fortress, transport 11)"
    echo "   Usa: $(ldd /opt/ros/humble/lib/ros_gz_image/image_bridge 2>/dev/null | grep -o 'libignition-transport[0-9]*' | head -1 || echo 'lib ignición/transport')"
else
    echo "   FALTA: instalar bridge. Opción recomendada: ./scripts/install_ros_gz_harmonic.sh"
    exit 1
fi

echo ""
echo "3. Versión de Gazebo Transport (crítico)"
GZ_SIM_VERSION=$(gz sim --versions 2>/dev/null | head -1 || echo "gz no en PATH")
echo "   gz sim por defecto: $GZ_SIM_VERSION"

if [ -n "$HARMONIC_IMAGE" ]; then
    if echo "$GZ_SIM_VERSION" | grep -q "8\."; then
        echo "   OK: ros_gzharmonic_image (transport 13) y gz-sim 8 (Harmonic) son compatibles."
    else
        echo "   Comprueba: gz-sim 8 recomendado con ros_gzharmonic."
    fi
elif echo "$GZ_SIM_VERSION" | grep -q "8\."; then
    echo ""
    echo "   *** INCOMPATIBILIDAD DETECTADA ***"
    echo "   gz-sim 8 (Harmonic) usa transport 13; ros_gz_image (Fortress) usa transport 11."
    echo ""
    echo "   SOLUCIÓN: instalar ros_gz para Harmonic (mismo Humble):"
    echo "   ./scripts/install_ros_gz_harmonic.sh"
    echo ""
elif echo "$GZ_SIM_VERSION" | grep -q "7\."; then
    echo "   OK: gz-sim 7 (Fortress) coincide con ros_gz_image (transport 11)."
else
    echo "   Comprueba manualmente: gz sim --versions."
fi

echo ""
echo "4. Paquetes recomendados"
for pkg in ros-humble-image-transport; do
    if dpkg -l "$pkg" 2>/dev/null | grep -q "^ii"; then echo "   OK: $pkg"; else echo "   FALTA: $pkg"; fi
done
if [ -n "$HARMONIC_IMAGE" ]; then
    for pkg in ros-humble-ros-gzharmonic-image ros-humble-ros-gzharmonic-bridge; do
        if dpkg -l "$pkg" 2>/dev/null | grep -q "^ii"; then echo "   OK: $pkg"; else echo "   (Harmonic) $pkg"; fi
    done
else
    for pkg in ros-humble-ros-gz-image ros-humble-ros-gz-bridge; do
        if dpkg -l "$pkg" 2>/dev/null | grep -q "^ii"; then echo "   OK: $pkg"; else echo "   (Fortress) $pkg"; fi
    done
fi

echo ""
echo "=========================================="
