#!/bin/bash
# VLM Air Simulation - PX4 Setup Script
# This script clones and configures PX4-Autopilot for the VLM simulation

set -e

# Resolve the actual script directory
REAL_SCRIPT_PATH=$(readlink -f "${BASH_SOURCE[0]}")
SCRIPT_DIR=$(dirname "$REAL_SCRIPT_PATH")

# Find Project Root (uav_sim/) by looking for PX4-Autopilot upwards
PROJECT_DIR=""
CUR_DIR="$SCRIPT_DIR"
while [ "$CUR_DIR" != "/" ]; do
    if [ -d "$CUR_DIR/PX4-Autopilot" ]; then
        PROJECT_DIR="$CUR_DIR"
        break
    fi
    CUR_DIR=$(dirname "$CUR_DIR")
done

if [ -z "$PROJECT_DIR" ]; then
    echo "Error: Could not find Project Root (uav_sim/) containing PX4-Autopilot."
    exit 1
fi

PKG_DIR="$(dirname "$SCRIPT_DIR")"
PX4_DIR="$PROJECT_DIR/PX4-Autopilot"

echo "========================================"
echo "VLM Air Simulation - PX4 Setup"
echo "========================================"

# Check Ubuntu version
if ! command -v lsb_release &> /dev/null; then
    echo "Error: lsb_release not found. Please install lsb-release package."
    exit 1
fi

UBUNTU_VERSION=$(lsb_release -rs)
echo "Detected Ubuntu version: $UBUNTU_VERSION"

if [[ "$UBUNTU_VERSION" != "22.04" && "$UBUNTU_VERSION" != "24.04" ]]; then
    echo "Warning: This script is designed for Ubuntu 22.04 or 24.04."
    echo "Gazebo Harmonic may not work correctly on Ubuntu $UBUNTU_VERSION."
    read -p "Continue anyway? (y/n) " -n 1 -r
    echo
    if [[ ! $REPLY =~ ^[Yy]$ ]]; then
        exit 1
    fi
fi

# Clone PX4-Autopilot if not exists
if [ ! -d "$PX4_DIR" ]; then
    echo ""
    echo "Cloning PX4-Autopilot repository..."
    git clone https://github.com/PX4/PX4-Autopilot.git --recursive "$PX4_DIR"
else
    echo ""
    echo "PX4-Autopilot already exists at $PX4_DIR"
    echo "Updating submodules..."
    cd "$PX4_DIR"
    git submodule update --init --recursive
fi

# Run Ubuntu setup script
echo ""
echo "Running PX4 Ubuntu setup script..."
echo "This will install required dependencies and Gazebo."
bash "$PX4_DIR/Tools/setup/ubuntu.sh"

# Create symlinks to custom world and models
echo ""
echo "Setting up VLM custom world and models..."

# Ensure gz submodule exists (e.g. after make distclean)
if [ ! -d "$PX4_DIR/Tools/simulation/gz/worlds" ]; then
    echo "Initializing PX4 gz submodule..."
    (cd "$PX4_DIR" && git submodule update --init Tools/simulation/gz)
fi
# Link custom worlds to PX4 worlds directory
echo "Linking custom worlds..."
mkdir -p "$PX4_DIR/Tools/simulation/gz/worlds"
for sdf in "$PKG_DIR"/worlds/*.sdf; do
    [ -f "$sdf" ] || continue
    LINK="$PX4_DIR/Tools/simulation/gz/worlds/$(basename "$sdf")"
    if [ ! -e "$LINK" ]; then
        ln -sfr "$sdf" "$LINK"
        echo "[Symlink] $(basename "$sdf") -> worlds/"
    else
        echo "[OK] $(basename "$sdf") already linked"
    fi
done

# Link x500_vlm model
if [ -d "$PKG_DIR/models/x500_vlm" ]; then
    LINK="$PX4_DIR/Tools/simulation/gz/models/x500_vlm"
    mkdir -p "$(dirname "$LINK")"
    if [ ! -e "$LINK" ]; then
        ln -sfr "$PKG_DIR/models/x500_vlm" "$LINK"
        echo "[Symlink] x500_vlm -> models/"
    else
        echo "[OK] x500_vlm already linked"
    fi
fi

# Setup custom airframe 4030_gz_x500_vlm
echo ""
echo "Configuring custom VLM airframe in PX4..."
AIRFRAME_FILE="$PX4_DIR/ROMFS/px4fmu_common/init.d-posix/airframes/4030_gz_x500_vlm"
cat > "$AIRFRAME_FILE" <<EOF
#!/bin/sh
#
# @name Gazebo x500 vlm
#
# @type Quadrotor
#

PX4_SIM_MODEL=x500_vlm

. \${R}etc/init.d-posix/airframes/4001_gz_x500
EOF
chmod +x "$AIRFRAME_FILE"
echo "Created airframe file: 4030_gz_x500_vlm"

# Register airframe in CMakeLists.txt
CMAKE_FILE="$PX4_DIR/ROMFS/px4fmu_common/init.d-posix/airframes/CMakeLists.txt"
if ! grep -q "4030_gz_x500_vlm" "$CMAKE_FILE"; then
    # Insert before the closing parenthesis if possible, or just append
    # A safe way is to replace the last line before the closing parenthesis
    sed -i '/4001_gz_x500/a \	4030_gz_x500_vlm' "$CMAKE_FILE"
    echo "Registered airframe in CMakeLists.txt"
fi

# Add VLM models to Gazebo resource path
echo ""
echo "Adding VLM models to Gazebo resource path..."
GAZEBO_PATH_EXPORT="export GZ_SIM_RESOURCE_PATH=\"\$GZ_SIM_RESOURCE_PATH:$PKG_DIR/models\""

if ! grep -q "uav_sim/models" ~/.bashrc; then
    echo "" >> ~/.bashrc
    echo "# VLM Air Simulation - Gazebo models path" >> ~/.bashrc
    echo "$GAZEBO_PATH_EXPORT" >> ~/.bashrc
    echo "Added Gazebo resource path to ~/.bashrc"
fi

# Source the updated bashrc
export GZ_SIM_RESOURCE_PATH="$GZ_SIM_RESOURCE_PATH:$PKG_DIR/models"

echo ""
echo "========================================"
echo "Setup complete!"
echo "========================================"
echo ""
echo "Next steps:"
echo "1. Restart your terminal or run: source ~/.bashrc"
echo "2. Test basic simulation: cd $PX4_DIR && make px4_sitl gz_x500"
echo "3. Once custom world is ready: make px4_sitl gz_x500_vlm_arena"
echo ""
