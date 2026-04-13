#!/bin/bash
# Launch script for PETROBRAS Robotics Challenge worlds
# Usage: ./scripts/launch_petrobras.sh <drone_model> [phase]
# Example: ./scripts/launch_petrobras.sh x500_vlm phase2

set -e

DRONE_MODEL=${1:-x500_vlm}
PHASE=${2:-""}

# Determine which world to load
case "$PHASE" in
  "phase1"|"1"|"")
    WORLD="petrobras_arena"
    SPAWN_X="-3.0"
    SPAWN_Y="-3.25"
    SPAWN_Z="0.55"
    SPAWN_YAW="0"
    echo "Loading PETROBRAS Phase 1 - Localization and Mapping"
    ;;
  "phase2"|"2")
    WORLD="petrobras_phase2"
    SPAWN_X="-3.0"
    SPAWN_Y="-3.25"
    SPAWN_Z="0.55"
    SPAWN_YAW="0"
    echo "Loading PETROBRAS Phase 2 - Defect Detection"
    ;;
  "phase3"|"3")
    WORLD="petrobras_phase3"
    SPAWN_X="-3.0"
    SPAWN_Y="-3.25"
    SPAWN_Z="0.55"
    SPAWN_YAW="0"
    echo "Loading PETROBRAS Phase 3 - Gas Monitoring"
    ;;
  "phase4"|"4")
    WORLD="petrobras_phase4"
    SPAWN_X="-3.0"
    SPAWN_Y="-3.25"
    SPAWN_Z="0.55"
    SPAWN_YAW="0"
    echo "Loading PETROBRAS Phase 4 - Equipment Transport"
    ;;
esac

# Resolve the actual script directory
REAL_SCRIPT_PATH=$(readlink -f "${BASH_SOURCE[0]}")
SCRIPT_DIR=$(dirname "$REAL_SCRIPT_PATH")

# Find Project Root (uav_sim/) by looking for PX4-Autopilot upwards
PROJECT_ROOT=""
CUR_DIR="$SCRIPT_DIR"
while [ "$CUR_DIR" != "/" ]; do
    if [ -d "$CUR_DIR/PX4-Autopilot" ]; then
        PROJECT_ROOT="$CUR_DIR"
        break
    fi
    CUR_DIR=$(dirname "$CUR_DIR")
done

if [ -z "$PROJECT_ROOT" ]; then
    echo "Error: Could not find Project Root (uav_sim/) containing PX4-Autopilot."
    exit 1
fi

SIM_PKG_DIR="$(dirname "$SCRIPT_DIR")"
PX4_DIR="$PROJECT_ROOT/PX4-Autopilot"

# Check PX4 exists
if [ ! -d "$PX4_DIR" ]; then
    echo "Error: PX4-Autopilot not found. Run setup_px4.sh first."
    exit 1
fi

# Handle custom model x500_vlm
if [ "$DRONE_MODEL" == "x500_vlm" ]; then
    export PX4_SIM_MODEL="x500_vlm"
    echo "Using custom model: x500_vlm"
fi

echo "========================================"
echo "PETROBRAS Robotics Challenge"
echo "========================================"
echo "Vehicle: $DRONE_MODEL"
echo "World: $WORLD"
echo "Spawn: ($SPAWN_X, $SPAWN_Y, $SPAWN_Z) yaw=$SPAWN_YAW"
echo ""

# Set Gazebo resource path
export GZ_SIM_RESOURCE_PATH="$SIM_PKG_DIR/models:$SIM_PKG_DIR/worlds:$GZ_SIM_RESOURCE_PATH"
export GZ_SIM_PATH="$SIM_PKG_DIR/worlds:$GZ_SIM_PATH"
export GZ_MODEL_PATH="$SIM_PKG_DIR/models:$GZ_MODEL_PATH"
export GZ_IP="${GZ_IP:-127.0.0.1}"
export PX4_GZ_WORLD="$WORLD"

# Usar GPU discreta para el renderizado de Gazebo (NVIDIA)
if command -v nvidia-smi &>/dev/null; then
    export __NV_PRIME_RENDER_OFFLOAD=1
    export __GLX_VENDOR_LIBRARY_NAME=nvidia
    echo "[GPU] Usando NVIDIA para el renderizado de Gazebo"
fi

# Set PX4 spawn position environment variables
export PX4_GZ_MODEL_POSE="$SPAWN_X,$SPAWN_Y,$SPAWN_Z,0,0,$SPAWN_YAW"

# Kill any leftover PX4/Gazebo/bridges
if [ -z "${SKIP_CLEAN:-}" ]; then
    "$SCRIPT_DIR/clean_sim.sh" 2>/dev/null || true
    sleep 2
fi

# Navigate to PX4 directory
cd "$PX4_DIR" || {
  echo "Error: PX4-Autopilot directory not found!"
  exit 1
}

echo "Starting PX4 SITL with Gazebo Harmonic..."
echo ""

# Launch Gazebo-ROS bridge in background
(
    if [ -f /opt/ros/humble/setup.bash ]; then
        source /opt/ros/humble/setup.bash
    elif [ -f /opt/ros/jazzy/setup.bash ]; then
        source /opt/ros/jazzy/setup.bash
    fi
    if ! command -v ros2 &>/dev/null; then
        echo "[Bridge] ROS 2 not found. Source your ROS install."
        exit 1
    fi
    # Detect bridge package
    if ros2 pkg list 2>/dev/null | grep -q ros_gzharmonic_image; then
        IMG_PKG="ros_gzharmonic_image"
        BRIDGE_PKG="ros_gzharmonic_bridge"
        echo "[Bridge] Using ros_gzharmonic (Harmonic, gz-sim 8 compatible)"
    elif ros2 pkg list 2>/dev/null | grep -q ros_gz_image; then
        IMG_PKG="ros_gz_image"
        BRIDGE_PKG="ros_gz_bridge"
        echo "[Bridge] Using ros_gz (Fortress). Si gz-sim 8, instala: ./scripts/install_ros_gz_harmonic.sh"
    else
        echo "[Bridge] No bridge found. Run: ./scripts/install_ros_gz_harmonic.sh"
        exit 1
    fi
    export GZ_IP="${GZ_IP:-127.0.0.1}"
    echo "[Bridge] Waiting for Gazebo and model to spawn (25s)..."
    sleep 25
    BRIDGE_LOG="/tmp/petrobras_bridge.log"
    IMG_LOG="/tmp/petrobras_image_bridge.log"
    echo "[Bridge] Bridge log: $BRIDGE_LOG, image bridge log: $IMG_LOG"
    QOS_ARGS="--ros-args -p qos:=sensor_data"
    # Down camera
    ros2 run $IMG_PKG image_bridge /camera/down/image_raw $QOS_ARGS 2>>"$IMG_LOG" &
    # Forward camera
    ros2 run $IMG_PKG image_bridge /camera/forward/image_raw $QOS_ARGS 2>>"$IMG_LOG" &
    # CameraInfo and Odometry bridges
    ros2 run $BRIDGE_PKG parameter_bridge \
        '/camera/down/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo' \
        '/camera/forward/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo' \
        '/model/x500_vlm_0/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry' \
        "/world/${WORLD}/model/x500_vlm_0/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry" 2>>"$BRIDGE_LOG" &
) &

# Auto-configure PX4 parameters in background
(
    echo "[Config] Waiting for PX4 to start (12s)..."
    sleep 12

    echo "[Config] Setting EKF Origin..."
    COMMANDER_PATH="$PX4_DIR/build/px4_sitl_default/bin/px4-commander"
    if [ -f "$COMMANDER_PATH" ]; then
        "$COMMANDER_PATH" set_ekf_origin 0 0 0 || echo "[Config] Origin set failed"
    fi

    python3 "$SCRIPT_DIR/apply_params.py"
) &

# Launch PX4 with Gazebo (world is selected via PX4_GZ_WORLD env var)
make px4_sitl gz_${DRONE_MODEL}

echo ""
echo "=========================================="
echo "PETROBRAS Arena launched successfully!"
echo "World: $WORLD"
echo "=========================================="
