# VLM ROS2 Quick Reference - Camera Display Troubleshooting

## 🎯 Quick Status Check

Run these commands to verify camera pipeline status:

```bash
# 1. Check if launcher is running the right nodes
ros2 node list | grep -E "(vision|obstacle|qr|camera)"

# 2. Check camera topic activity
ros2 topic hz /camera/down/image_raw       # Should be ~30-60 Hz
ros2 topic hz /vlm/vision/debug_image     # Should be ~20-30 Hz
ros2 topic hz /vlm/obstacle_debug_image   # Should be ~10-20 Hz

# 3. Check for errors in nodes
ros2 topic echo /vlm/mission_status

# 4. View images independently
ros2 run rqt_image_view rqt_image_view     # Select topics from dropdown
```

---

## 📊 What's Configured in RViz

| Display Name | Topic | Status | Visibility |
|---|---|---|---|
| **Vision Debug** | `/vlm/vision/debug_image` | ✅ **ON** | Shows line detection, T1 marker, scoring |
| **Obstacle Debug** | `/vlm/obstacle_debug_image` | ✅ **ON** | Shows gate detections |
| **Down Camera** | `/camera/down/image_raw` | ❌ OFF | Raw camera (intentionally disabled) |
| **Forward Camera** | `/camera/forward/image_raw` | ❌ OFF | Raw ZED camera (intentionally disabled) |
| **Mission Markers** | `/vlm/rviz/markers` | ✅ **ON** | Drone, arena, gates visualization |
| **Drone Path** | `/vlm/rviz/path` | ✅ **ON** | Flight trajectory trail |

---

## 🔴 If RViz Shows Nothing

### Check 1: Verify Nodes Are Running
```bash
ros2 node list
# Expected: /vision_detector, /obstacle_detector, /qr_reader, /mission_manager, /mavros, /rviz2
```

### Check 2: Verify Topics Publishing
```bash
ros2 topic list | grep vlm
# Expected: /vlm/vision/debug_image, /vlm/obstacle_debug_image, etc.
```

### Check 3: Check Topic Rate
```bash
ros2 topic hz /vlm/vision/debug_image
# Expected: average rate: 10.000 Hz (or similar)
# If "No new messages", publishers/subscribers are disconnected
```

### Check 4: View Image Directly
```bash
ros2 run rqt_image_view rqt_image_view
# Select /vlm/vision/debug_image from dropdown
# If this works but RViz doesn't, issue is RViz config
```

### Check 5: Look at Node Warnings
```bash
# From obstacle_detector if no images received:
# "No images received on forward camera! Check camera driver/connection."

# This means the camera driver (Gazebo bridge or ZED wrapper) isn't running
```

---

## 🚀 Launch Commands

### Start SITL (Simulation)
```bash
cd ~/VLM_UAV_Sim/ros2_ws
source install/setup.bash

# Default SITL with RViz
ros2 launch vlm_mission vlm_mission.launch.py

# SITL without RViz
ros2 launch vlm_mission vlm_mission.launch.py launch_rviz:=false

# SITL with specific camera topic
ros2 launch vlm_mission vlm_mission.launch.py camera_topic:=/camera/down/image_raw
```

### Start Real Hardware
```bash
# Real drone with ZED Mini + webcam
ros2 launch vlm_mission vlm_mission_real.launch.py

# Real without RViz
ros2 launch vlm_mission vlm_mission_real.launch.py launch_rviz:=false

# Real with custom device paths
ros2 launch vlm_mission vlm_mission_real.launch.py \
  down_cam_device:=/dev/video0 \
  fcu_url:='/dev/ttyUSB0:921600'
```

---

## 📋 Node Publishing Map

```
SITL MODE:
  Gazebo Bridge
    ├─ /camera/down/image_raw (30+ Hz)
    └─ /camera/forward/image_raw (30+ Hz)
         ↓
    vision_detector_node ────→ /vlm/vision/debug_image (20+ Hz) ✅️ RViz
    obstacle_detector_node ──→ /vlm/obstacle_debug_image (10+ Hz) ✅️ RViz
    qr_reader_node ──────────→ /vlm/qr_debug_image (10 Hz) ❌ NOT in RViz

REAL MODE:
  ZED Wrapper + v4l2_camera
    ├─ /camera/down/image_raw (30+ Hz)
    └─ /zedm/zed_node/left/image_rect_color (30+ Hz)
         ↓
    vision_detector_node ────→ /vlm/vision/debug_image ✅️ RViz
    obstacle_detector_node ──→ /vlm/obstacle_debug_image ✅️ RViz
    qr_reader_node ──────────→ /vlm/qr_debug_image ❌ NOT in RViz
    depth_avoidance_node ────→ /vlm/depth_zones (10 Hz)
```

---

## 🛠️ Common Fixes

### Problem: RViz Doesn't Show Any Images

**Solution 1: Check if a launcher is running**
```bash
# Is a launcher terminal open?
# Check: ps aux | grep launch
ps aux | grep -E "(vlm_mission|python)" | grep -v grep
```

**Solution 2: Manually start nodes if launcher crashed**
```bash
# In separate terminals:
Terminal 1: ros2 launch vlm_mission vlm_mission.launch.py
Terminal 2: ros2 run rviz2 rviz2 -d ~/VLM_UAV_Sim/ros2_ws/src/vlm_mission/config/vlm_rviz.rviz
```

### Problem: Shows "No Image" in RViz Window

**Causes & Fixes:**
1. Topic not publishing:
   ```bash
   ros2 topic hz /vlm/vision/debug_image
   # If rate=0.000, nodes not running
   ```

2. RViz display disabled:
   - Open RViz → Displays panel
   - Check if "Vision Debug" has checkmark next to it
   - Uncheck and recheck if stuck

3. QoS mismatch:
   - Check error console in RViz
   - May need to restart RViz and nodes together

### Problem: SITL Launch Fails

**Check Gazebo:**
```bash
# Gazebo may not be installed or running
# Verify bridge is started by checking:
ros2 topic list | grep camera
# No output? Gazebo not launching

# Try starting Gazebo separately:
gazebo ~/VLM_UAV_Sim/models/...
```

### Problem: Real Hardware Launch Fails

**Check drivers:**
```bash
# 1. ZED wrapper
ros2 node list | grep zed

# 2. v4l2_camera
ls /dev/webcam_down
# If device doesn't exist, symlink setup failed (run setup_webcam_udev.sh)

# 3. MAVROS
ros2 node list | grep mavros
ros2 topic hz /mavros/state  # Should get periodic messages
```

---

## 📂 File Locations

| File | Purpose | Location |
|---|---|---|
| **RViz Config** | Main visualization settings | `src/vlm_mission/config/vlm_rviz.rviz` |
| **SITL Launcher** | Simulation launch script | `src/vlm_mission/launch/vlm_mission.launch.py` |
| **Real Launcher** | Hardware launch script | `src/vlm_mission/launch/vlm_mission_real.launch.py` |
| **SITL Params** | Simulation parameters | `src/vlm_mission/config/mission_params_sitl.yaml` |
| **Real Params** | Hardware parameters | `src/vlm_mission/config/mission_params_real.yaml` |
| **Vision Detector** | Line/marker detection | `src/vlm_mission/scripts/vision_detector_node.py` |
| **Obstacle Detector** | Gate detection | `src/vlm_mission/scripts/obstacle_detector_node.py` |
| **QR Reader** | QR code detection | `src/vlm_mission/scripts/qr_reader_node.py` |

---

## 🔍 Understanding Topic Flow

### What Each Display Shows

**Vision Debug** (`/vlm/vision/debug_image`)
- Output of `vision_detector_node`
- Contains: detected line (black dotted), T1 marker (red), H landing pad (blue)
- Overlay: compass, mission status, gate state, scoring panel
- Update rate: ~20 Hz (configurable: `debug_rate`)

**Obstacle Debug** (`/vlm/obstacle_debug_image`)
- Output of `obstacle_detector_node`
- Contains: bounding boxes around yellow/red gates
- Color-coded: Yellow = fly-through, Red = fly-over
- Update rate: ~10-20 Hz

**Mission Markers** (`/vlm/rviz/markers`)
- Output of `digital_twin_node` (if running)
- Shows: drone as sphere, velocity arrow, arena bounds, gate models
- Frame: "map" (ground reference)

**Drone Path** (`/vlm/rviz/path`)
- Output of `digital_twin_node`
- Shows: trailing line of drone's flight path
- Max points: 2000 (configurable)

---

## 🧪 Testing Individual Components

### Test 1: Gazebo Bridge (SITL only)
```bash
# Check if bridge is active
ros2 topic list | grep camera
# Should show: /camera/down/image_raw, /camera/forward/image_raw

# Check publish rate
ros2 topic hz /camera/down/image_raw
# Should show: average rate: 30.000 Hz (or close)
```

### Test 2: Vision Detector Node
```bash
# Check if node is running
ros2 node info /vision_detector
# Should show: Subscribers: /camera/down/image_raw
#             Publishers: /vlm/vision/debug_image

# Check publish rate
ros2 topic hz /vlm/vision/debug_image
# Should show: average rate: 20.000 Hz
```

### Test 3: View Debug Image Directly
```bash
# Launch rqt_image_view (independent of RViz)
ros2 run rqt_image_view rqt_image_view

# In the dropdown, select /vlm/vision/debug_image
# Should display in real-time

# If this works but RViz doesn't, RViz config needs fixing
```

### Test 4: Check RViz File
```bash
# Verify RViz config has the displays
grep -A 5 "Vision Debug" ~/VLM_UAV_Sim/ros2_ws/src/vlm_mission/config/vlm_rviz.rviz
# Should show: Enabled: true
```

---

## 📞 Common Error Messages & Solutions

| Error | Cause | Fix |
|-------|-------|-----|
| "No images received on forward camera" | ZED driver not running / camera not publishers | Start zed_wrapper or check device |
| "Cannot map topic /vlm/vision/debug_image" | RViz QoS incompatible | Restart RViz and nodes together |
| "No publisher for /camera/down/image_raw" | Gazebo bridge failed | Stop and restart launcher |
| "Timeout waiting for camera frames" | Camera driver crashed | Check dmesg for USB errors |
| "QoS Incompatibility" | Publisher/subscriber mismatch | Check QoS profiles in node code |

---

## 🎬 Typical Workflow

1. **Start launcher** (in Terminal 1)
   ```bash
   ros2 launch vlm_mission vlm_mission.launch.py
   ```

2. **Verify nodes running** (Terminal 2)
   ```bash
   ros2 node list | wc -l
   # Should show ~10+ nodes
   ```

3. **Check camera topics** (Terminal 3)
   ```bash
   ros2 topic hz /vlm/vision/debug_image
   # Should show non-zero Hz
   ```

4. **View in RViz**
   - RViz should auto-launch
   - Vision Debug and Obstacle Debug should be visible
   - Check Displays panel on right

5. **If not visible**: Follow troubleshooting steps above

---

**Last Updated**: 2026-03-25  
**Project**: VLM Air - Indoor Emergency Service UAV  
**ROS 2 Distribution**: Humble/Jazzy  
