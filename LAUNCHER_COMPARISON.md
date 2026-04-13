# VLM Launcher Comparison Matrix

## All Available Launchers

Located in: `/home/ubuntu/VLM_UAV_Sim/ros2_ws/src/vlm_mission/launch/`

### 1. Main Mission Launchers

| Launcher | Mode | Purpose | Camera | RViz | Notes |
|----------|------|---------|--------|------|-------|
| **vlm_mission.launch.py** | SITL | Default simulation | Gazebo down/fwd | ✓ | Recommended for basic testing |
| **vlm_mission_real.launch.py** | REAL | Real drone hardware | ZED Mini + webcam | ✓ | Includes depth avoidance |
| **vlm_mission_sitl.launch.py** | SITL | Alternative SITL variant | Gazebo down/fwd | ✓ | Similar to vlm_mission.py |
| **vlm_mission_hitl.launch.py** | HITL | Hardware-in-loop | Simulated in PX4-SITL | ✓ | PX4 runs in sim, FC connects real |
| **vlm_mission_jetson.launch.py** | REAL | Jetson-optimized | ZED Mini + webcam | ✓ | ARM64, reduced rates (10Hz vs 20Hz) |

### 2. Challenge Launchers

| Launcher | Mode | Challenge | RViz | Differences from Mission |
|----------|------|-----------|------|------------------------|
| **vlm_challenge.launch.py** | SITL | Challenge variants | ✓ | Includes cone_detector_node |
| **vlm_challenge_real.launch.py** | REAL | Challenge hardware | ✓ | Real + challenge nodes |

### 3. Utility/Test Launchers

| Launcher | Purpose | Nodes |
|----------|---------|-------|
| **vlm_twin_monitor.launch.py** | Digital twin visualization | digital_twin_node + optional rviz2 |
| **param_config.launch.py** | Parameter configuration only | param_config_node |
| **simple_move.launch.py** | Minimal movement test | mavros_node + mission_manager (basic) |
| **test_flight.launch.py** | Flight testing | Core nodes (minimal config) |
| **waypoint_mission.launch.py** | Waypoint navigation | navigation_node + mission_manager |
| **vlm_test.launch.py** | General testing | subset of nodes |

---

## Default Launcher: vlm_mission.launch.py

### Launch Arguments
```bash
ros2 launch vlm_mission vlm_mission.launch.py [ARG1:=VALUE1] [ARG2:=VALUE2]
```

| Argument | Default | Type | Description |
|----------|---------|------|-------------|
| `camera_topic` | `/camera/down/image_raw` | string | Topic for downward camera |
| `use_mavros` | `true` | bool | Whether to use MAVROS services |
| `launch_rviz` | `true` | bool | Launch RViz2 with VLM config |

### Example Variations
```bash
# No RViz (headless)
ros2 launch vlm_mission vlm_mission.launch.py launch_rviz:=false

# Different camera topic
ros2 launch vlm_mission vlm_mission.launch.py camera_topic:=/usb_cam/image_raw

# Without MAVROS (direct PX4 control - advanced)
ros2 launch vlm_mission vlm_mission.launch.py use_mavros:=false
```

---

## Real Hardware Launcher: vlm_mission_real.launch.py

### Launch Arguments
```bash
ros2 launch vlm_mission vlm_mission_real.launch.py [ARG1:=VALUE1]
```

| Argument | Default | Type | Description |
|----------|---------|------|-------------|
| `fcu_url` | `/dev/ttyACM0:57600` | string | Flight controller serial/network address |
| `down_cam_topic` | `/camera/down/image_raw` | string | Downward webcam output topic |
| `zed_cam_topic` | `/zedm/zed_node/left/image_rect_color` | string | Forward ZED camera output topic |
| `zed_odom_topic` | `/zedm/zed_node/odom` | string | ZED odometry topic |
| `down_cam_device` | `/dev/webcam_down` | string | V4L2 device for downward camera |
| `launch_rviz` | `true` | bool | Launch RViz2 |

### Example Configurations
```bash
# Standard real hardware
ros2 launch vlm_mission vlm_mission_real.launch.py

# Custom FCU port
ros2 launch vlm_mission vlm_mission_real.launch.py fcu_url:='/dev/ttyUSB0:921600'

# Custom camera device
ros2 launch vlm_mission vlm_mission_real.launch.py down_cam_device:=/dev/video1

# Jetson-optimized
ros2 launch vlm_mission vlm_mission_jetson.launch.py

# No RViz (onboard processing only)
ros2 launch vlm_mission vlm_mission_real.launch.py launch_rviz:=false
```

---

## HITL Launcher: vlm_mission_hitl.launch.py

### Setup
- PX4 must be running in SITL mode (separate process)
- Real flight controller connects to PX4-SITL via MAVLink
- Ground station gets simulated position feedback

### Launch Arguments
Similar to SITL but connects to real FC instead of Gazebo

```bash
# Terminal 1: Start PX4-SITL
cd ~/VLM_UAV_Sim/PX4-Autopilot
make px4_sitl

# Terminal 2: Start HITL launcher (after PX4-SITL initialized)
ros2 launch vlm_mission vlm_mission_hitl.launch.py
```

---

## Challenge Launchers

### vlm_challenge.launch.py (SITL)
```bash
ros2 launch vlm_mission vlm_challenge.launch.py
```

**Additional nodes** (vs vlm_mission.launch.py):
- `cone_detector_node` - Orange cone detection (Challenge 1)
- `challenge_node` - Challenge-specific state machine
- Base mission nodes still present

### vlm_challenge_real.launch.py (Hardware)
```bash
ros2 launch vlm_mission vlm_challenge_real.launch.py
```

**Configuration**: Real hardware + challenge nodes

---

## Digital Twin Monitor (Visualization Only)

### Purpose
Visualize drone in RViz without running full mission

### Launch
```bash
# Monitor mode (view only)
ros2 launch vlm_mission vlm_twin_monitor.launch.py

# Digital twin mode (sync with Gazebo model)
ros2 launch vlm_mission vlm_twin_monitor.launch.py sync_gazebo:=true

# Without RViz (publish markers only)
ros2 launch vlm_mission vlm_twin_monitor.launch.py launch_rviz:=false
```

### Publishes
- `/vlm/rviz/markers` - Drone sphere + arena visualization
- `/vlm/rviz/path` - Flight trajectory
- `/vlm/rviz/setpoint` - Current navigation target

---

## Configuration Files (Parameter Sets)

Each launcher loads a YAML parameter file:

| Mode | File | Camera Settings | Vision Rates | Notes |
|------|------|-----------------|--------------|-------|
| SITL | `mission_params_sitl.yaml` | Gazebo cameras | 20+ Hz | Default test params |
| REAL | `mission_params_real.yaml` | ZED Mini + webcam | 20 Hz | Production params |
| HITL | `mission_params_hitl.yaml` | Simulated | 20 Hz | HITL-specific |
| JETSON | `mission_params_jetson.yaml` | ZED Mini + webcam | 8-10 Hz | ARM64 optimized |
| CHALLENGE SITL | `mission_params_challenge_sitl.yaml` | Gazebo + cone | 10 Hz | Challenge detection |
| CHALLENGE REAL | `mission_params_challenge_real.yaml` | Hardware + cone | 10 Hz | Real challenge |

---

## Node Composition by Launcher

### vlm_mission.launch.py (SITL - 9 nodes)
```
1. sim_vio_bridge
2. vision_detector          ← /vlm/vision/debug_image
3. qr_reader               ← /vlm/qr_debug_image (not in RViz)
4. obstacle_detector       ← /vlm/obstacle_debug_image
5. navigation_node
6. mission_manager_node
7. mavros_node
8. param_config_node
9. rviz2                   ← RViz visualization
```

### vlm_mission_real.launch.py (HARDWARE - 12 nodes)
```
1. zed_wrapper             ← Real ZED Mini
2. down_camera (v4l2)      ← Real webcam
3. real_vio_bridge
4. vision_detector         ← /vlm/vision/debug_image
5. qr_reader              ← /vlm/qr_debug_image (not in RViz)
6. obstacle_detector      ← /vlm/obstacle_debug_image
7. depth_avoidance_node   ← Extra: ZED depth processing
8. navigation_node
9. mission_manager_node
10. mavros_node
11. param_config_node
12. rviz2                 ← RViz visualization
```

### vlm_challenge.launch.py (SITL - 11 nodes)
```
1-9. Same as vlm_mission.launch.py
10. cone_detector_node    ← /vlm/challenge/cone_debug_image
11. challenge_node        ← Challenge state machine
(rviz2 still included)
```

---

## RViz Config Files

| Launcher | RViz Config | Location | Purpose |
|----------|-------------|----------|---------|
| All mission/challenge | `vlm_rviz.rviz` | `config/` | Main visualization (enables Vision + Obstacle debug) |
| Digital twin monitor | `vlm_rviz.rviz` (same) | `config/` | Same config, just marker-focused |

### What's Shown in RViz Config
- **ENABLED** ✓: Drone trail, markers, Vision Debug, Obstacle Debug
- **DISABLED** ❌: Raw cameras, TF frames, velocity arrows
- **MISSING**: QR debug image (published but not displayed)

---

## Quick Decision Tree

```
Do you want to...

├─ Test in simulation (SITL)?
│  ├─ Basic mission with line following?
│  │  └─ → ros2 launch vlm_mission vlm_mission.launch.py ✓
│  ├─ Challenge mode (cones)?
│  │  └─ → ros2 launch vlm_mission vlm_challenge.launch.py
│  └─ Jetson optimization test?
│     └─ → (need real hardware anyway for Jetson)
│
├─ Run on real drone?
│  ├─ Standard mission?
│  │  └─ → ros2 launch vlm_mission vlm_mission_real.launch.py ✓
│  ├─ Challenge mode?
│  │  └─ → ros2 launch vlm_mission vlm_challenge_real.launch.py
│  └─ Jetson onboard?
│     └─ → ros2 launch vlm_mission vlm_mission_jetson.launch.py
│
├─ Test hardware-in-loop?
│  └─ → ros2 launch vlm_mission vlm_mission_hitl.launch.py
│
├─ Just visualize drone trajectory?
│  └─ → ros2 launch vlm_mission vlm_twin_monitor.launch.py
│
└─ Run basic motion tests?
   ├─ Waypoint navigation?
   │  └─ → ros2 launch vlm_mission waypoint_mission.launch.py
   └─ Simple movement?
      └─ → ros2 launch vlm_mission simple_move.launch.py
```

---

## Environment Setup

### Common Setup Steps
```bash
# 1. Source ROS 2
source /opt/ros/humble/setup.bash  # or jazzy

# 2. Navigate to workspace
cd ~/VLM_UAV_Sim/ros2_ws

# 3. Source workspace
source install/setup.bash

# 4. Launch
ros2 launch vlm_mission vlm_mission.launch.py
```

### For Real Hardware (Additional)
```bash
# 1. Set up camera symlinks (if needed)
cd ~/VLM_UAV_Sim/ros2_ws/src/uav_simulator/scripts
./setup_webcam_udev.sh

# 2. Verify ZED SDK installed
which zed-python
apt list --installed | grep zed

# 3. Set serialport permissions
sudo usermod -a -G dialout $USER
newgrp dialout
```

---

## Monitoring During Launch

```bash
# Terminal 1: Launch
ros2 launch vlm_mission vlm_mission.launch.py

# Terminal 2: Monitor nodes
watch -n 1 'ros2 node list | wc -l'

# Terminal 3: Monitor topics
ros2 topic list | grep -E "(camera|vlm|mavros)" | wc -l

# Terminal 4: Check specific topic rate
watch 'ros2 topic hz /vlm/vision/debug_image'
```

---

**Reference Version**: 2.1  
**Last Updated**: 2026-03-25  
**Tested Versions**: ROS 2 Humble, Jazzy  
