#!/bin/bash
# VLM Air Simulation - Launch with correct spawn position
# Spawns the drone at the landing pad (SW corner)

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

# Check PX4 exists
if [ ! -d "$PX4_DIR" ]; then
    echo "Error: PX4-Autopilot not found. Run setup_px4.sh first."
    exit 1
fi

# Detect ARM64 (Jetson Orin Nano, etc.)
IS_ARM64=false
if [ "$(uname -m)" = "aarch64" ]; then
    IS_ARM64=true
    echo "[GPU] ARM64/Jetson detectado"
fi

# Symlink (or copy on ARM64) worlds and custom models into PX4 if needed
PX4_GZ_DIR="$PX4_DIR/Tools/simulation/gz"
PKG_WORLDS="$PKG_DIR/worlds"
PKG_MODELS="$PKG_DIR/models"

if [ -d "$PKG_WORLDS" ] && [ -d "$PX4_GZ_DIR/worlds" ]; then
    for sdf in "$PKG_WORLDS"/*.sdf; do
        [ -f "$sdf" ] || continue
        LINK="$PX4_GZ_DIR/worlds/$(basename "$sdf")"
        rm -f "$LINK"
        ln -sfr "$sdf" "$LINK"
    done
fi

if [ -d "$PKG_MODELS/x500_vlm" ] && [ -d "$PX4_GZ_DIR/models" ]; then
    LINK="$PX4_GZ_DIR/models/x500_vlm"
    rm -f "$LINK"
    ln -sfr "$PKG_MODELS/x500_vlm" "$LINK"
fi

# Kill any leftover PX4/Gazebo/bridges
if [ -z "${SKIP_CLEAN:-}" ]; then
    "$SCRIPT_DIR/clean_sim.sh" 2>/dev/null || true
    sleep 2
fi

# Vehicle, world and drone config
VEHICLE="${1:-x500}"
PARAM_WORLD="${2:-arena}"
DRONE_CONFIG="${3:-vlm_drone}"
NO_TARGET_QRS="${4:-false}"

if [ "$PARAM_WORLD" == "challenge" ]; then
    WORLD="vlm_challenge"
    SPAWN_X="-3"; SPAWN_Y="0"; SPAWN_Z="1.0"; SPAWN_YAW="0"
elif [ "$PARAM_WORLD" == "moving" ]; then
    WORLD="vlm_moving_landing"
    SPAWN_X="-3"; SPAWN_Y="0"; SPAWN_Z="1.0"; SPAWN_YAW="0"
elif [ "$PARAM_WORLD" == "outdoor" ]; then
    WORLD="vlm_outdoor"
    SPAWN_X="-40"; SPAWN_Y="-40"; SPAWN_Z="0.05"; SPAWN_YAW="0"
elif [ "$PARAM_WORLD" == "race" ]; then
    WORLD="vlm_autonomous_race"
    SPAWN_X="0"; SPAWN_Y="-6"; SPAWN_Z="0.05"; SPAWN_YAW="0"
elif [ "$PARAM_WORLD" == "lab" ]; then
    WORLD="lab_robotica"
    SPAWN_X="1.3"; SPAWN_Y="0"; SPAWN_Z="0.1"; SPAWN_YAW="0"
else
    WORLD="vlm_arena"
    SPAWN_X="-10.5"; SPAWN_Y="-6"; SPAWN_Z="0.05"; SPAWN_YAW="0"
fi

if [ "$VEHICLE" == "x500_vlm" ]; then
    export PX4_SIM_MODEL="x500_vlm"
fi

echo "========================================"
echo "VLM Air Simulation"
echo "Vehicle: $VEHICLE | World: $WORLD"
echo "========================================"

# Resource paths
export GZ_SIM_RESOURCE_PATH="$PKG_DIR/models:$PKG_DIR/worlds:$GZ_SIM_RESOURCE_PATH"
export GZ_SIM_PATH="$PKG_DIR/worlds:$GZ_SIM_PATH"
export GZ_MODEL_PATH="$PKG_DIR/models:$GZ_MODEL_PATH"
export GZ_IP="${GZ_IP:-127.0.0.1}"
export GZ_VERSION=harmonic

# GPU Offload
if command -v nvidia-smi &>/dev/null && ! $IS_ARM64; then
    export __NV_PRIME_RENDER_OFFLOAD=1
    export __GLX_VENDOR_LIBRARY_NAME=nvidia
    export MESA_LOADER_DRIVER_OVERRIDE=nvidia 2>/dev/null || true
fi

# Set PX4 spawn position
export PX4_GZ_MODEL_POSE="$SPAWN_X,$SPAWN_Y,$SPAWN_Z,0,0,$SPAWN_YAW"

# ARM64/Jetson combined mode
if $IS_ARM64; then
    export PX4_GZ_STANDALONE=1
    export GZ_SIM_RESOURCE_PATH="$PX4_DIR/Tools/simulation/gz/models:$PX4_DIR/Tools/simulation/gz/worlds:$GZ_SIM_RESOURCE_PATH"
    export GZ_SIM_SYSTEM_PLUGIN_PATH="${PX4_DIR}/build/px4_sitl_default/src/modules/simulation/gz_plugins:${GZ_SIM_SYSTEM_PLUGIN_PATH}"
    GZ_WORLD_FILE="$PX4_DIR/Tools/simulation/gz/worlds/${WORLD}.sdf"
    gz sim -v1 -r "$GZ_WORLD_FILE" &
    GZ_PID=$!
    sleep 5
fi

# Environment Setup for ROS2 Bridge
if [ -f /opt/ros/humble/setup.bash ]; then
    source /opt/ros/humble/setup.bash
elif [ -f /opt/ros/jazzy/setup.bash ]; then
    source /opt/ros/jazzy/setup.bash
fi
if [ -f "$HOME/ros_gz_harmonic_ws/install/setup.bash" ]; then
    source "$HOME/ros_gz_harmonic_ws/install/setup.bash"
fi

# Bridge Launching Action
if ! command -v ros2 &>/dev/null; then
    echo "[Bridge] WARN: ROS 2 not found. Bridge skipped."
else
    # Find Bridge packages
    if ros2 pkg list 2>/dev/null | grep -q ros_gzharmonic_bridge; then
        IMG_PKG="ros_gzharmonic_image"
        BRIDGE_PKG="ros_gzharmonic_bridge"
    elif ros2 pkg list 2>/dev/null | grep -q ros_gz_bridge; then
        IMG_PKG="ros_gz_image"
        BRIDGE_PKG="ros_gz_bridge"
    fi

    if [ -n "$BRIDGE_PKG" ]; then
        (
            echo "[Bridge] Waiting for Gazebo topics to appear (max 90s)..."
            # Dynamic discovery loop
            ATTEMPTS=45
            MODEL_FOUND=false
            while [ $ATTEMPTS -gt 0 ]; do
                # Look for odometry topic
                ODOM_GZ=$(gz topic -l | grep -E "/model/x500_vlm_0/odometry|/world/.*/model/x500_vlm_0/odometry" | head -n 1)
                CAM_GZ=$(gz topic -l | grep -E "/camera/down/image_raw|/world/.*/camera/down/image_raw" | head -n 1)
                
                if [ -n "$ODOM_GZ" ]; then
                    echo "[Bridge] ✓ Found Gazebo odometry: $ODOM_GZ"
                    MODEL_FOUND=true
                    break
                fi
                ATTEMPTS=$((ATTEMPTS - 1))
                sleep 2
            done

            if [ "$MODEL_FOUND" = "false" ]; then
                echo "[Bridge] ERROR: Could not find model topics in Gazebo. Bridge might fail."
                ODOM_GZ="/model/x500_vlm_0/odometry"
                CAM_GZ="/camera/down/image_raw"
            fi

            BRIDGE_LOG="/tmp/vlm_bridge.log"
            echo "[Bridge] Starting unified bridge... (logs: $BRIDGE_LOG)"
            
            # Identify Depth topics
            DEPTH_GZ=$(gz topic -l | grep "StereoOV7251/depth_image" | head -n 1)
            [ -z "$DEPTH_GZ" ] && DEPTH_GZ="/world/${WORLD}/model/x500_vlm_0/link/camera_link/sensor/StereoOV7251/depth_image"
            
            # Unified Bridge Launch
            if $IS_ARM64; then
                FWD_GZ=$(gz topic -l | grep "IMX214/image" | head -n 1)
                FWD_INFO_GZ=$(gz topic -l | grep "IMX214/camera_info" | head -n 1)
                echo "[Bridge] Launching unified parameter_bridge (ARM64 mode)..."
                ros2 run $BRIDGE_PKG parameter_bridge \
                    "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock" \
                    "${FWD_GZ}@sensor_msgs/msg/Image[gz.msgs.Image" \
                    "${FWD_INFO_GZ}@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo" \
                    "${DEPTH_GZ}@sensor_msgs/msg/Image[gz.msgs.Image" \
                    "${ODOM_GZ}@nav_msgs/msg/Odometry[gz.msgs.Odometry" \
                    "${CAM_GZ}@sensor_msgs/msg/Image[gz.msgs.Image" \
                    "/camera/down/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo" \
                    --ros-args \
                    -r "${FWD_GZ}:=/camera/forward/image_raw" \
                    -r "${FWD_INFO_GZ}:=/camera/forward/camera_info" \
                    -r "${DEPTH_GZ}:=/camera/depth/image_raw" \
                    -r "${ODOM_GZ}:=/model/x500_vlm_0/odometry" \
                    -r "${CAM_GZ}:=/camera/down/image_raw" 2>>"$BRIDGE_LOG" &
            else
                # x86
                FWD_GZ=$(gz topic -l | grep "/camera/forward/image_raw" | head -n 1)
                [ -z "$FWD_GZ" ] && FWD_GZ="/camera/forward/image_raw"
                # CAM_GZ may be empty if odometry appeared before the camera topic in gz topic -l
                # The <topic> in x500_vlm/model.sdf is /camera/down/image_raw so we can always hardcode it
                [ -z "$CAM_GZ" ] && CAM_GZ="/camera/down/image_raw"
                echo "[Bridge] Down cam topic: $CAM_GZ | Fwd cam topic: $FWD_GZ"

                echo "[Bridge] Launching unified parameter_bridge (x86 mode)..."
                ros2 run $BRIDGE_PKG parameter_bridge \
                    "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock" \
                    "${CAM_GZ}@sensor_msgs/msg/Image[gz.msgs.Image" \
                    "/camera/down/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo" \
                    "${FWD_GZ}@sensor_msgs/msg/Image[gz.msgs.Image" \
                    "/camera/forward/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo" \
                    "${DEPTH_GZ}@sensor_msgs/msg/Image[gz.msgs.Image" \
                    "${ODOM_GZ}@nav_msgs/msg/Odometry[gz.msgs.Odometry" \
                    --ros-args \
                    -r "${CAM_GZ}:=/camera/down/image_raw" \
                    -r "${FWD_GZ}:=/camera/forward/image_raw" \
                    -r "${DEPTH_GZ}:=/camera/depth/image_raw" \
                    -r "${ODOM_GZ}:=/model/x500_vlm_0/odometry" 2>>"$BRIDGE_LOG" &
            fi
        ) &
    fi
fi

# Remove target QR codes if requested
if [ "$NO_TARGET_QRS" = "true" ]; then
    (
        sleep 15
        for qr_model in qr_t1 qr_t2 qr_t3 qr_t4; do
            gz service -s "/world/${WORLD}/remove" \
                --reqtype gz.msgs.Entity \
                --reptype gz.msgs.Boolean \
                --timeout 2000 \
                --req "name: \"${qr_model}\", type: MODEL" 2>/dev/null || true
        done
        echo "[QR] Target QRs removed."
    ) &
fi

# Navigate to PX4 and launch
cd "$PX4_DIR"

# Auto-configure parameters in background
(
    sleep 15
    echo "[Config] Setting EKF Origin..."
    COMMANDER_PATH="$PX4_DIR/build/px4_sitl_default/bin/px4-commander"
    if [ -f "$COMMANDER_PATH" ]; then
        "$COMMANDER_PATH" set_ekf_origin 0 0 0 || true
    fi
    
    if python3 -c "import mavsdk" 2>/dev/null; then
        python3 "$SCRIPT_DIR/apply_params.py" --config "$DRONE_CONFIG"
    else
        echo "[Config] MAVSDK missing, using ROS2 fallback..."
        if [ -f /opt/ros/humble/setup.bash ]; then
            source /opt/ros/humble/setup.bash
            ws_root=$(dirname $(dirname $(dirname "$SCRIPT_DIR")))
            [ -f "$ws_root/install/setup.bash" ] && source "$ws_root/install/setup.bash"
            ros2 run vlm_mission param_config_node.py --ros-args -p config_file:="$DRONE_CONFIG" &
        fi
    fi
) &

make px4_sitl gz_${VEHICLE}_${WORLD}