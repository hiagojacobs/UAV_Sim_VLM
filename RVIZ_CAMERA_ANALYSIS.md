# VLM ROS2 RViz Camera Display Analysis

## Executive Summary

The VLM project has a sophisticated multi-node vision pipeline with several image topics. **RViz is correctly configured to show debug images**, but there are specific patterns that explain visibility and potential issues.

---

## 1. Camera Topics Architecture

### Raw Camera Topics (Lowest Level)
These come from **camera drivers** and are unprocessed:

| Topic | Source | SITL | REAL |
|-------|--------|------|------|
| `/camera/down/image_raw` | Gazebo or v4l2_camera | ✓ | ✓ |
| `/camera/forward/image_raw` | Gazebo or ZED | ✓ | ✓ (if ZED driver running) |

**In RViz Config**: Both are **DISABLED** (`Enabled: false`)

### Processed/Debug Image Topics (Higher Level)
These are **OUTPUT** from vision processing nodes:

| Topic | Publisher | Content | RViz Status |
|-------|-----------|---------|------------|
| `/vlm/vision/debug_image` | vision_detector_node | Line detection, T1 marker, H pad, scoring overlay, compass | ✅ ENABLED |
| `/vlm/obstacle_debug_image` | obstacle_detector_node | Gate detection boxes, color labels | ✅ ENABLED |
| `/vlm/qr_debug_image` | qr_reader_node | QR detection boxes, decoded text | ❌ MISSING |
| `/vlm/challenge/debug_image` | challenge_node | (Challenge-specific) | ❌ MISSING |
| `/vlm/challenge/cone_debug_image` | cone_detector_node | (Challenge 1) | ❌ MISSING |

---

## 2. Vision Processing Nodes - Full Flow

```
SITL Mode (vlm_mission.launch.py):
│
├─ Gazebo Bridge
│  ├─ /camera/down/image_raw (Gazebo camera)
│  └─ /camera/forward/image_raw (Gazebo camera)
│
├─ vision_detector_node (subscribes to /camera/down/image_raw)
│  └─ Publishes: /vlm/vision/debug_image ✓
│
├─ qr_reader_node (subscribes to /camera/down/image_raw and /camera/forward/image_raw)
│  └─ Publishes: /vlm/qr_debug_image ✓ (NOT in RViz config)
│
├─ obstacle_detector_node (subscribes to /camera/forward/image_raw)
│  └─ Publishes: /vlm/obstacle_debug_image ✓
│
└─ rviz2 (displays enabled topics)
   ├─ /vlm/vision/debug_image ✓ SHOWS
   ├─ /vlm/obstacle_debug_image ✓ SHOWS
   └─ /vlm/qr_debug_image ✗ MISSING (display not configured)

REAL Mode (vlm_mission_real.launch.py):
│
├─ zed_wrapper (ZED Mini driver)
│  └─ /zedm/zed_node/left/image_rect_color (Forward camera)
│
├─ v4l2_camera_node (USB Webcam driver)
│  └─ /camera/down/image_raw
│
├─ vision_detector_node → /vlm/vision/debug_image ✓
├─ qr_reader_node → /vlm/qr_debug_image ✓ (NOT displayed)
├─ obstacle_detector_node → /vlm/obstacle_debug_image ✓
├─ depth_avoidance_node (ZED depth processing)
│
└─ rviz2 (same as SITL)
```

---

## 3. Why RViz Might NOT Show Cameras

### A. Configuration-Based Issues

1. **Raw camera displays are EXPLICITLY DISABLED**
   ```yaml
   - Class: rviz_default_plugins/Image
     Name: Down Camera
     Enabled: false  # <-- Won't display even if topic publishing
     Topic:
       Value: /camera/down/image_raw
   ```
   - **Fix**: Change `Enabled: false` to `Enabled: true` in `vlm_rviz.rviz`

2. **Missing display configurations**
   - `/vlm/qr_debug_image` has NO display in config (even though qr_reader_node publishes it)
   - Challenge nodes' debug images also missing
   - **Fix**: Add Image displays for these topics

### B. Runtime/Driver Issues

1. **Gazebo bridge not running (SITL)**
   - Camera drivers publish to Gazebo-specific topics
   - If Gazebo bridge doesn't connect, topics remain empty
   - **Symptoms**: Queue shows `Depth: 5` but no frames arrive
   - **Check**: `ros2 topic echo /camera/down/image_raw` (check message frequency)

2. **Camera drivers not started (REAL)**
   - ZED wrapper must be running before obstacle_detector subscribes
   - v4l2_camera must find `/dev/webcam_down` (or configured device)
   - **Symptoms**: "No images received on forward camera!" warning in logs
   - **Check**: `ros2 topic list | grep camera`

3. **Vision nodes crashed or not running**
   - Even if cameras publish, nodes must subscribe and process
   - Node failures won't show debug images
   - **Check**: `ros2 node list` and `ros2 node info vision_detector`

### C. QoS Profile Mismatches

Look at each node's subscription QoS:
```python
# From vision_detector_node.py
qos_camera = QoSProfile(
    reliability=QoSReliabilityPolicy.RELIABLE,  # <-- Important
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=5,
)
self.create_subscription(Image, camera_topic, callback, qos_camera)
```

**Potential mismatch**: 
- If publisher uses `BEST_EFFORT`, but subscriber expects `RELIABLE`
- No messages will flow until QoS is reconciled

### D. Parameter Disable Flags

Check YAML configuration files for disable flags:

```bash
# From mission_params_sitl.yaml or mission_params_real.yaml
publish_debug_image: true  # Must be true to publish debug overlay
publish_debug: true        # Obstacle detector debug flag
```

If set to `false`, nodes won't publish their debug images.

---

## 4. Step-by-Step Debugging Guide

### Step 1: Check Topic Publishing

```bash
# List all active topics
ros2 topic list | grep -E "(camera|vlm)"

# Check specific camera topics
ros2 topic info /camera/down/image_raw --verbose
ros2 topic info /vlm/vision/debug_image --verbose

# Check publishing rate
ros2 topic hz /camera/down/image_raw
ros2 topic hz /vlm/vision/debug_image
```

**Expected output**:
- `/camera/down/image_raw`: 1+ publisher, ~30-60 Hz
- `/vlm/vision/debug_image`: 1 publisher, ~20-30 Hz

### Step 2: Check Node Status

```bash
# List all running nodes
ros2 node list | grep -E "(vision|obstacle|qr|camera)"

# Check specific node info
ros2 node info vision_detector

# Check node logs
ros2 topic echo /vlm/mission_status
```

**Expected**:
- `vision_detector`, `obstacle_detector`, `qr_reader` all running
- No "No images received" warnings

### Step 3: Verify RViz Configuration

```bash
# Check if RViz config is loaded correctly
cat /home/ubuntu/VLM_UAV_Sim/ros2_ws/src/vlm_mission/config/vlm_rviz.rviz | grep -A 5 "Vision Debug"
```

Should show:
```yaml
- Class: rviz_default_plugins/Image
  Name: Vision Debug
  Enabled: true
  Topic:
    Value: /vlm/vision/debug_image
```

### Step 4: Test Manual Topic Viewing

```bash
# Use rqt_image_view to verify images are transmitting
ros2 run rqt_image_view rqt_image_view

# In GUI: Select /vlm/vision/debug_image from dropdown
# If visible here but not in RViz, the issue is RViz configuration
```

### Step 5: Check RViz Logs

```bash
# RViz may log errors to console during startup
# Look for messages like:
# - "Cannot map topic /vlm/vision/debug_image"
# - "No Image display for topic"
# - QoS mismatch errors
```

---

## 5. Common Failure Patterns

### Pattern 1: Gazebo Bridge Not Connected
**Symptom**: 
- `/camera/down/image_raw` and `/camera/forward/image_raw` show 0 publishers
- RViz shows "No image received"

**Root Cause**:
- Gazebo simulator not running
- ROS2-Gazebo bridge not started
- Bridge connection timeout

**Solution**:
```bash
# Ensure Gazebo is running and bridge is active
# The launcher should start this, but verify:
ros2 topic list | grep "/camera/"
ros2 topic hz /camera/down/image_raw
```

### Pattern 2: Vision Nodes Exited Silently
**Symptom**:
- Topics exist initially, then stop publishing
- Nodes listed in `ros2 node list` but no output

**Root Cause**:
- Segfault or exception in node (OpenCV issue, memory)
- Node hit timeout and exited
- Parameter loading failed

**Solution**:
```bash
# Check node logs
ros2 node info vision_detector
# Look for exit code or errors in launch output
```

### Pattern 3: RViz Display Disabled by Default
**Symptom**:
- Topics publishing correctly
- rqt_image_view shows images fine
- RViz shows nothing

**Root Cause**:
- `Enabled: false` in `vlm_rviz.rviz`

**Solution**:
- Toggle display ON in RViz UI or edit config file

### Pattern 4: QoS Mismatch
**Symptom**:
- One publisher, one subscriber on same topic
- But no messages flow

**Root Cause**:
- Publisher: `BEST_EFFORT + depth=1`
- Subscriber: `RELIABLE + depth=5`
- Incompatible QoS policies

**Solution**:
- Modify subscription QoS in node or camera driver
- Align history depth and reliability

### Pattern 5: Missing RViz Display Config
**Symptom**:
- `/vlm/qr_debug_image` is published
- But no way to display it in RViz

**Root Cause**:
- Display entry never added to `vlm_rviz.rviz`

**Solution**:
- Add Image display for `/vlm/qr_debug_image` manually in RViz
- Or edit `vlm_rviz.rviz` directly

---

## 6. RViz Configuration File Structure

### Current Configuration (vlm_rviz.rviz)

**Location**: `/home/ubuntu/VLM_UAV_Sim/ros2_ws/src/vlm_mission/config/vlm_rviz.rviz`

**Key sections**:
```yaml
Panels:
  - Class: rviz_common/Displays
  - Class: rviz_common/Views

Visualization Manager:
  Displays:
    - Grid (enabled)
    - TF Frames (disabled)
    - Drone Path (enabled) → /vlm/rviz/path
    - Drone Trail (enabled) → /mavros/local_position/odom
    - Drone Pose (enabled)
    - Target Setpoint (enabled)
    - Mission Markers (enabled) → /vlm/rviz/markers
    
    - Down Camera (DISABLED) → /camera/down/image_raw
    - Vision Debug (ENABLED) ✓ → /vlm/vision/debug_image
    - Obstacle Debug (ENABLED) ✓ → /vlm/obstacle_debug_image
    - Forward Camera (DISABLED) → /camera/forward/image_raw
    - IMU Orientation (DISABLED)
```

**Saved views**:
- Follow Drone (3rd person, 12m distance)
- Top Down (Full Arena, 25m scale)
- Top Down (Close, 60m scale)
- Follow Drone (8m distance)
- Side View (15m distance)

---

## 7. How to Enable Missing Camera Displays

### Option A: Edit RViz Config File Directly

Edit `/home/ubuntu/VLM_UAV_Sim/ros2_ws/src/vlm_mission/config/vlm_rviz.rviz`:

1. Find the line with raw camera displays
2. Change `Enabled: false` to `Enabled: true`
3. Save
4. Restart RViz

Example:
```yaml
- Class: rviz_default_plugins/Image
  Name: Down Camera
  Enabled: true  # Changed from false
  Topic:
    Value: /camera/down/image_raw
```

### Option B: Add Missing Display from RViz UI

While RViz is running:
1. In **Displays** panel → **Add** button
2. Select `Image` from plugins
3. Set `Topic` to `/vlm/qr_debug_image`
4. Adjust window position/size using drag handles
5. Save config to update file

### Option C: Programmatically Enable via Python

```python
from rviz_common.msg import Display

# Send display enable command (advanced)
```

---

## 8. Key Files Reference

### Launcher Files
- [vlm_mission.launch.py](vlm_mission/launch/vlm_mission.launch.py) - SITL (default)
- [vlm_mission_real.launch.py](vlm_mission/launch/vlm_mission_real.launch.py) - Real hardware
- [vlm_mission_sitl.launch.py](vlm_mission/launch/vlm_mission_sitl.launch.py) - SITL variant

### RViz Config
- [vlm_rviz.rviz](vlm_mission/config/vlm_rviz.rviz) - Main visualization config

### Node Scripts
- [vision_detector_node.py](vlm_mission/scripts/vision_detector_node.py) - `/vlm/vision/debug_image`
- [obstacle_detector_node.py](vlm_mission/scripts/obstacle_detector_node.py) - `/vlm/obstacle_debug_image`
- [qr_reader_node.py](vlm_mission/scripts/qr_reader_node.py) - `/vlm/qr_debug_image`
- [digital_twin_node.py](vlm_mission/scripts/digital_twin_node.py) - Markers & path

### Parameter Files
- [mission_params_sitl.yaml](vlm_mission/config/mission_params_sitl.yaml)
- [mission_params_real.yaml](vlm_mission/config/mission_params_real.yaml)

---

## 9. Summary Table: Camera Topics vs RViz Display

| Topic | Publisher | Published? | RViz Display | Enabled? | Will Show? |
|-------|-----------|-----------|--------------|----------|-----------|
| `/camera/down/image_raw` | Gazebo/v4l2 | ✓ (if driver running) | Yes | ❌ NO | ❌ NO |
| `/camera/forward/image_raw` | Gazebo/ZED | ✓ (if ZED running) | Yes | ❌ NO | ❌ NO |
| `/vlm/vision/debug_image` | vision_detector | ✓ (if node running) | Yes | ✓ YES | ✓ YES |
| `/vlm/obstacle_debug_image` | obstacle_detector | ✓ (if node running) | Yes | ✓ YES | ✓ YES |
| `/vlm/qr_debug_image` | qr_reader | ✓ (if node running) | ❌ NO | N/A | ❌ NO |
| `/vlm/rviz/markers` | digital_twin | ✓ (optional) | Yes | ✓ YES | ✓ YES |
| `/vlm/rviz/path` | digital_twin | ✓ (optional) | Yes | ✓ YES | ✓ YES |

---

## 10. Recommendations

1. **For Raw Camera Display**
   - Enable raw camera displays in `vlm_rviz.rviz` if you want to see unprocessed images
   - Ensure camera drivers are running

2. **For QR Debug Display**
   - Add QR debug image display to RViz config
   - Useful for debugging QR detection failures

3. **For Performance**
   - Processing debug images (vision, obstacle) has higher reliability
   - Raw cameras depend on driver availability
   - Consider disabling unnecessary displays if FPS drops

4. **For Troubleshooting**
   - Always check `ros2 node list` and `ros2 topic list` first
   - Use rqt_image_view to verify image publishing independently
   - Check node logs for error messages (watchdog warnings, etc.)

---

**End of Analysis**
