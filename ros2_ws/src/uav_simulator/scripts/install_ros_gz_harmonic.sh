#!/bin/bash
# Instala ros_gz para ROS 2 Humble + Gazebo Harmonic (gz-transport 13).
# Resuelve la incompatibilidad: el bridge podrá recibir temas de gz-sim 8.
# Ver: https://gazebosim.org/docs/harmonic/ros_installation
#
# En amd64: instala paquetes binarios ros-humble-ros-gzharmonic (conflictan con ros-humble-ros-gz).
# En aarch64 (Jetson): compila ros_gz desde fuente con GZ_VERSION=harmonic.

set -e

ARCH=$(dpkg --print-architecture)

echo "=========================================="
echo "Instalar ros_gz para Humble + Harmonic"
echo "Arquitectura: $ARCH"
echo "=========================================="

# ---------- Repositorio Gazebo (por si no está) ----------
if ! grep -q "packages.osrfoundation.org" /etc/apt/sources.list.d/*.list 2>/dev/null; then
    echo "Añadiendo repositorio Gazebo (packages.osrfoundation.org)..."
    sudo curl -sSL https://packages.osrfoundation.org/gazebo.gpg \
        -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
    echo "deb [arch=$ARCH signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] \
https://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
        | sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null
    sudo apt-get update
fi

# =====================================================
#  amd64: binarios precompilados
# =====================================================
if [ "$ARCH" = "amd64" ]; then
    echo ""
    echo "Los paquetes ros-humble-ros-gz* (Fortress) serán reemplazados por ros-humble-ros-gzharmonic* (Harmonic)."
    echo "Esto permite que el bridge de imágenes funcione con gz-sim 8."
    read -p "¿Continuar? [y/N] " -n 1 -r; echo
    [[ ! $REPLY =~ ^[Yy]$ ]] && exit 0

    echo ""
    echo "Desinstalando ros-humble-ros-gz (Fortress)..."
    sudo apt-get remove -y ros-humble-ros-gz-image ros-humble-ros-gz-bridge \
        ros-humble-ros-gz-sim ros-humble-ros-gz 2>/dev/null || true

    echo ""
    echo "Instalando ros-humble-ros-gzharmonic (Harmonic, transport 13)..."
    sudo apt-get update
    sudo apt-get install -y ros-humble-ros-gzharmonic

# =====================================================
#  aarch64 (Jetson): compilar desde fuente
# =====================================================
elif [ "$ARCH" = "arm64" ]; then
    echo ""
    echo "No hay binarios ros-humble-ros-gzharmonic para arm64."
    echo "Se compilará ros_gz desde fuente con GZ_VERSION=harmonic."
    echo "Esto puede tardar 10-20 min en una Jetson Orin Nano."
    read -p "¿Continuar? [y/N] " -n 1 -r; echo
    [[ ! $REPLY =~ ^[Yy]$ ]] && exit 0

    source /opt/ros/humble/setup.bash
    export GZ_VERSION=harmonic

    # Dependencias de compilación
    sudo apt-get update
    sudo apt-get install -y \
        python3-colcon-common-extensions python3-vcstool \
        libgz-transport13-dev libgz-sim8-dev libgz-msgs10-dev \
        libgz-math7-dev libgz-rendering8-dev \
        ros-humble-cv-bridge ros-humble-image-transport \
        ros-humble-rclcpp ros-humble-sensor-msgs ros-humble-std-msgs \
        ros-humble-tf2-ros ros-humble-rosgraph-msgs 2>/dev/null || true

    # Directorio de compilación (fuera del workspace ROS principal)
    BUILD_DIR="$HOME/ros_gz_harmonic_ws"
    mkdir -p "$BUILD_DIR/src"
    cd "$BUILD_DIR/src"

    if [ -d "ros_gz" ]; then
        echo "Actualizando ros_gz..."
        cd ros_gz && git fetch && git checkout humble && git pull && cd ..
    else
        echo "Clonando ros_gz (rama humble)..."
        git clone https://github.com/gazebosim/ros_gz.git -b humble
    fi

    cd "$BUILD_DIR"

    # Instalar dependencias con rosdep
    sudo rosdep init 2>/dev/null || true
    rosdep update --rosdistro=humble 2>/dev/null || true
    rosdep install -r --from-paths src -i -y --rosdistro humble 2>/dev/null || true

    echo ""
    echo "Compilando ros_gz (bridge + image)..."
    colcon build \
        --packages-up-to ros_gz_bridge ros_gz_image ros_gz_sim \
        --cmake-args -DCMAKE_BUILD_TYPE=Release \
        --parallel-workers "$(nproc)" \
        --event-handlers console_direct+

    echo ""
    echo "======================================="
    echo "  Compilación completa."
    echo "  Workspace: $BUILD_DIR"
    echo "======================================="
    echo ""
    echo "Para usar, agrega a tu ~/.bashrc:"
    echo "  source $BUILD_DIR/install/setup.bash"
    echo ""

    # Agregar a bashrc si no está
    SETUP_LINE="source $BUILD_DIR/install/setup.bash"
    if ! grep -qF "$SETUP_LINE" "$HOME/.bashrc" 2>/dev/null; then
        read -p "¿Agregar a ~/.bashrc automáticamente? [y/N] " -n 1 -r; echo
        if [[ $REPLY =~ ^[Yy]$ ]]; then
            echo "" >> "$HOME/.bashrc"
            echo "# ros_gz Harmonic bridge (compilado desde fuente)" >> "$HOME/.bashrc"
            echo "$SETUP_LINE" >> "$HOME/.bashrc"
            echo "Agregado a ~/.bashrc"
        fi
    fi
else
    echo "Arquitectura '$ARCH' no soportada."
    exit 1
fi

# ---------- Verificación ----------
echo ""
echo "Comprobando paquetes ros_gz disponibles..."
source /opt/ros/humble/setup.bash
# Source the built workspace if it exists
if [ -f "$HOME/ros_gz_harmonic_ws/install/setup.bash" ]; then
    source "$HOME/ros_gz_harmonic_ws/install/setup.bash"
fi

if ros2 pkg list 2>/dev/null | grep -q ros_gzharmonic; then
    echo "   OK: paquetes ros_gzharmonic (binarios) instalados."
elif ros2 pkg list 2>/dev/null | grep -q ros_gz_image; then
    echo "   OK: ros_gz_image disponible (compilado desde fuente para Harmonic)."
else
    echo "   WARN: no se encontraron paquetes ros_gz. Revisa los errores de compilación."
fi

echo ""
echo "Vuelve a lanzar la simulación:"
echo "   ros2 launch uav_simulator vlm_sim.launch.py"
echo "=========================================="
