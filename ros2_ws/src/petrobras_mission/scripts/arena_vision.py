#!/usr/bin/python3
"""
Petrobras Robotics Challenge - Arena Vision Node

Visual detection for the Petrobras arena:
  - Base detector: yellow stripes on landing pads (HSV yellow filter)
  - Pipeline detector: orange pipe (HSV orange filter, lateral offset)
  - Sensor detector: red/green 5cm squares on pipeline
  - Landing confirmation: MDF base surface detection

Full debug HUD with mission state, navigation, position, detections,
score, and offset bars (similar to VLM vision_detector_node).

Reuses OpenCV patterns from vlm_mission vision_detector_node.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy
from std_msgs.msg import String, Bool, Float32
from sensor_msgs.msg import Image, BatteryState
from geometry_msgs.msg import PoseStamped
from cv_bridge import CvBridge
import cv2
import numpy as np
import math
import time
import json
from node_logger import NodeLogger

_log = NodeLogger("ArenaVision", "green")
log_info = _log.info
log_warn = _log.warn
log_error = _log.error

FONT = cv2.FONT_HERSHEY_SIMPLEX


class ArenaVisionNode(Node):
    def __init__(self):
        super().__init__('arena_vision')

        self.declare_parameter('camera_topic', '/camera/down/image_raw')
        self.declare_parameter('forward_camera_topic', '/camera/forward/image_raw')
        self.declare_parameter('camera_qos_reliable', True)
        self.declare_parameter('publish_debug_image', True)
        self.declare_parameter('detection_rate', 10.0)
        self.declare_parameter('mavros_namespace', '/mavros')
        self.declare_parameter('pose_qos_reliable', False)
        # Yellow (cross / stripes on base pads)
        self.declare_parameter('yellow_h_min', 20)
        self.declare_parameter('yellow_h_max', 40)
        self.declare_parameter('yellow_s_min', 100)
        self.declare_parameter('yellow_v_min', 100)
        self.declare_parameter('base_min_area', 300)
        # Blue circle (landing target background)
        self.declare_parameter('blue_h_min', 90)
        self.declare_parameter('blue_h_max', 130)
        self.declare_parameter('blue_s_min', 60)
        self.declare_parameter('blue_v_min', 50)
        self.declare_parameter('blue_min_area', 150)
        self.declare_parameter('blue_circularity_min', 0.45)
        self.declare_parameter('cross_yellow_ratio_min', 0.04)
        self.declare_parameter('cross_yellow_ratio_max', 0.45)
        # Orange pipeline
        self.declare_parameter('orange_h_min', 5)
        self.declare_parameter('orange_h_max', 25)
        self.declare_parameter('orange_s_min', 150)
        self.declare_parameter('orange_v_min', 100)
        self.declare_parameter('pipeline_min_area', 500)
        # Sensor squares
        self.declare_parameter('sensor_min_area', 200)
        self.declare_parameter('sensor_max_area', 5000)
        self.declare_parameter('red_h_min', 0)
        self.declare_parameter('red_h_max', 10)
        self.declare_parameter('red_h_min2', 170)
        self.declare_parameter('red_h_max2', 180)
        self.declare_parameter('red_s_min', 100)
        self.declare_parameter('red_v_min', 80)
        self.declare_parameter('green_h_min', 35)
        self.declare_parameter('green_h_max', 85)
        self.declare_parameter('green_s_min', 80)
        self.declare_parameter('green_v_min', 60)
        # Base surface
        self.declare_parameter('base_surface_gray_min', 140)
        self.declare_parameter('base_surface_gray_max', 220)
        # Camera model for world projection (same as base_mapper)
        self.declare_parameter('camera_hfov_rad', 1.3962)
        self.declare_parameter('camera_axis_flip_u', False)
        self.declare_parameter('camera_axis_flip_v', True)

        self.bridge = CvBridge()
        self._active_mode = 'idle'
        self.publish_debug = self.get_parameter('publish_debug_image').value
        det_rate = self.get_parameter('detection_rate').value
        self._min_frame_interval = 1.0 / max(1.0, det_rate)
        self._last_frame_time = 0.0

        # HUD state (updated via subscriptions)
        self._mission_state = ''
        self._mission_mode = ''
        self._mission_alt = ''
        self._nav_state = ''
        self._pose_x = 0.0
        self._pose_y = 0.0
        self._pose_z = 0.0
        self._current_yaw = 0.0
        self._battery_voltage = 0.0
        self._score_data = {}
        self._active_phase = 0
        self._mapping_status = {}

        # Detection state for HUD
        self._base_detected = False
        self._base_offset = 0.0
        self._pipeline_detected = False
        self._pipeline_offset = 0.0
        self._sensors_red = 0
        self._sensors_green = 0
        self._sensors_this_frame_red = 0
        self._sensors_this_frame_green = 0
        self._fps_counter = 0
        self._fps_time = time.time()
        self._fps = 0.0

        # Publishers
        self.base_detected_pub = self.create_publisher(Bool, '/petrobras/vision/base_detected', 10)
        self.base_offset_pub = self.create_publisher(Float32, '/petrobras/vision/base_offset', 10)
        self.base_centroid_pub = self.create_publisher(String, '/petrobras/vision/base_centroid', 10)
        self.base_world_pub = self.create_publisher(String, '/petrobras/vision/base_world_pos', 10)
        self.pipeline_detected_pub = self.create_publisher(Bool, '/petrobras/vision/pipeline_detected', 10)
        self.pipeline_offset_pub = self.create_publisher(Float32, '/petrobras/vision/pipeline_offset', 10)
        self.sensor_detected_pub = self.create_publisher(String, '/petrobras/vision/sensor_detected', 10)
        self.debug_pub = self.create_publisher(Image, '/petrobras/vision/debug_image', 10)

        # Camera subscription
        cam_reliable = self.get_parameter('camera_qos_reliable').value
        rel = QoSReliabilityPolicy.RELIABLE if cam_reliable else QoSReliabilityPolicy.BEST_EFFORT
        qos_cam = QoSProfile(
            reliability=rel,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5,
            durability=QoSDurabilityPolicy.VOLATILE)

        cam_topic = self.get_parameter('camera_topic').value
        self.down_cam_sub = self.create_subscription(
            Image, cam_topic, self._down_image_callback, qos_cam)

        # Phase command
        self.phase_sub = self.create_subscription(
            String, '/petrobras/phase_command', self._phase_command_callback, 10)

        # HUD data subscriptions
        self.create_subscription(
            String, '/petrobras/mission_status', self._mission_status_cb, 10)
        self.create_subscription(
            String, '/petrobras/nav/state', self._nav_state_cb, 10)
        self.create_subscription(
            String, '/petrobras/score', self._score_cb, 10)
        self.create_subscription(
            String, '/petrobras/mapping/status', self._mapping_status_cb, 10)

        ns = self.get_parameter('mavros_namespace').value
        if ns and not ns.startswith('/'):
            ns = '/' + ns
        pose_reliable = self.get_parameter('pose_qos_reliable').value
        pose_rel = QoSReliabilityPolicy.RELIABLE if pose_reliable else QoSReliabilityPolicy.BEST_EFFORT
        qos_pose = QoSProfile(
            reliability=pose_rel,
            history=QoSHistoryPolicy.KEEP_LAST, depth=5)
        qos_mavros = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST, depth=5)

        self.create_subscription(
            PoseStamped, f'{ns}/local_position/pose', self._pose_cb, qos_pose)
        self.create_subscription(
            BatteryState, f'{ns}/battery', self._battery_cb, qos_mavros)

        log_info(f'Arena Vision ready. Camera: {cam_topic}, debug={self.publish_debug}')

    # ── Subscription callbacks ──────────────────────────────────────────

    def _mission_status_cb(self, msg):
        parts = msg.data.split('|')
        for p in parts:
            if p.startswith('STATE:'):
                self._mission_state = p[6:]
            elif p.startswith('MODE:'):
                self._mission_mode = p[5:]
            elif p.startswith('ALT:'):
                self._mission_alt = p[4:]
            elif p.startswith('PHASE:'):
                try:
                    self._active_phase = int(p[6:])
                except ValueError:
                    pass

    def _nav_state_cb(self, msg):
        self._nav_state = msg.data

    def _score_cb(self, msg):
        try:
            self._score_data = json.loads(msg.data)
        except (json.JSONDecodeError, TypeError):
            pass

    def _mapping_status_cb(self, msg):
        try:
            self._mapping_status = json.loads(msg.data)
        except (json.JSONDecodeError, TypeError):
            pass

    def _pose_cb(self, msg):
        p = msg.pose.position
        if math.isfinite(p.x):
            self._pose_x = p.x
        if math.isfinite(p.y):
            self._pose_y = p.y
        if math.isfinite(p.z):
            self._pose_z = p.z
        q = msg.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self._current_yaw = math.atan2(siny, cosy)

    def _battery_cb(self, msg):
        if math.isfinite(msg.voltage):
            self._battery_voltage = msg.voltage

    def _phase_command_callback(self, msg):
        cmd = msg.data.strip()
        if cmd == 'MAPPING:START':
            self._active_mode = 'mapping'
            log_info('Vision mode: MAPPING')
        elif cmd == 'MAPPING:STOP':
            self._active_mode = 'idle'
        elif cmd == 'PIPELINE_FOLLOW:START':
            self._active_mode = 'pipeline'
            log_info('Vision mode: PIPELINE')
        elif cmd == 'PIPELINE_FOLLOW:STOP':
            self._active_mode = 'idle'
        elif cmd == 'DISPLAY_READ:START':
            self._active_mode = 'base_landing'
        elif cmd == 'PACKAGE_DETECT:START':
            self._active_mode = 'base_landing'
        elif cmd == 'SIGNAL_DEFECT':
            pass
        else:
            self._active_mode = 'general'

    # ── Main image callback ─────────────────────────────────────────────

    def _down_image_callback(self, msg):
        now = time.time()
        if now - self._last_frame_time < self._min_frame_interval:
            return
        self._last_frame_time = now

        # FPS tracking
        self._fps_counter += 1
        elapsed = now - self._fps_time
        if elapsed >= 1.0:
            self._fps = self._fps_counter / elapsed
            self._fps_counter = 0
            self._fps_time = now

        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as e:
            log_error(f'Image conversion failed: {e}')
            return

        h, w = cv_image.shape[:2]
        hsv = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)
        debug = cv_image.copy() if self.publish_debug else None

        # Reset per-frame sensor counts
        self._sensors_this_frame_red = 0
        self._sensors_this_frame_green = 0

        # Always detect base (yellow stripes) for landing assistance
        self._detect_base(hsv, w, h, debug)

        if self._active_mode == 'pipeline':
            self._detect_pipeline(hsv, w, h, debug)
            self._detect_sensors(hsv, w, h, debug)

        if self.publish_debug and debug is not None:
            self._draw_hud(debug, w, h)
            try:
                self.debug_pub.publish(self.bridge.cv2_to_imgmsg(debug, 'bgr8'))
            except Exception:
                pass

    # ── Detection methods ───────────────────────────────────────────────

    def _detect_base(self, hsv, w, h, debug):
        """Detect landing targets by finding a blue circle with a yellow cross (+).

        Algorithm:
          1. Segment blue regions → find circular contours (landing target bg)
          2. For each blue circle, check ROI for yellow cross pattern:
             - Yellow pixels present AND spread both horizontally & vertically
          3. Centroid = center of the blue circle (= center of the cross)
          4. Publish centroids for base_mapper and offset for landing guidance
        """
        # Blue circle mask
        bl_h_min = self.get_parameter('blue_h_min').value
        bl_h_max = self.get_parameter('blue_h_max').value
        bl_s_min = self.get_parameter('blue_s_min').value
        bl_v_min = self.get_parameter('blue_v_min').value
        bl_min_area = self.get_parameter('blue_min_area').value
        circ_min = self.get_parameter('blue_circularity_min').value
        yr_min = self.get_parameter('cross_yellow_ratio_min').value
        yr_max = self.get_parameter('cross_yellow_ratio_max').value

        blue_lower = np.array([bl_h_min, bl_s_min, bl_v_min])
        blue_upper = np.array([bl_h_max, 255, 255])
        blue_mask = cv2.inRange(hsv, blue_lower, blue_upper)

        # Yellow cross mask
        yl_h_min = self.get_parameter('yellow_h_min').value
        yl_h_max = self.get_parameter('yellow_h_max').value
        yl_s_min = self.get_parameter('yellow_s_min').value
        yl_v_min = self.get_parameter('yellow_v_min').value

        yellow_lower = np.array([yl_h_min, yl_s_min, yl_v_min])
        yellow_upper = np.array([yl_h_max, 255, 255])
        yellow_mask = cv2.inRange(hsv, yellow_lower, yellow_upper)

        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
        blue_mask = cv2.morphologyEx(blue_mask, cv2.MORPH_CLOSE, kernel)
        blue_mask = cv2.morphologyEx(blue_mask, cv2.MORPH_OPEN, kernel)

        blue_contours, _ = cv2.findContours(
            blue_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        detections = []
        for bc in blue_contours:
            area = cv2.contourArea(bc)
            if area < bl_min_area:
                continue

            perimeter = cv2.arcLength(bc, True)
            if perimeter < 1:
                continue
            circularity = 4.0 * math.pi * area / (perimeter * perimeter)
            if circularity < circ_min:
                continue

            M = cv2.moments(bc)
            if M['m00'] <= 0:
                continue
            cx = int(M['m10'] / M['m00'])
            cy = int(M['m01'] / M['m00'])

            bx, by, bw, bh = cv2.boundingRect(bc)
            bx = max(0, bx)
            by = max(0, by)
            bx2 = min(w, bx + bw)
            by2 = min(h, by + bh)
            if bx2 <= bx or by2 <= by:
                continue

            roi_yellow = yellow_mask[by:by2, bx:bx2]
            yellow_px = cv2.countNonZero(roi_yellow)
            roi_total = (bx2 - bx) * (by2 - by)
            yellow_ratio = yellow_px / roi_total if roi_total > 0 else 0

            if yellow_ratio < yr_min or yellow_ratio > yr_max:
                continue

            if not self._verify_cross_shape(roi_yellow):
                continue

            detections.append((bc, cx, cy, area))

            if debug is not None:
                cv2.drawContours(debug, [bc], -1, (255, 150, 0), 2)
                cv2.circle(debug, (cx, cy), 10, (0, 255, 0), 2)
                cv2.line(debug, (cx - 12, cy), (cx + 12, cy), (0, 255, 0), 2)
                cv2.line(debug, (cx, cy - 12), (cx, cy + 12), (0, 255, 0), 2)
                cv2.putText(debug, 'BASE', (cx - 20, cy - 15),
                            FONT, 0.5, (0, 255, 0), 1)

        if detections:
            parts = [f'{cx},{cy},{area:.0f},{w},{h}'
                     for _, cx, cy, area in detections]
            cm = String()
            cm.data = ';'.join(parts)
            self.base_centroid_pub.publish(cm)

            best_c, best_cx, best_cy, _ = max(detections, key=lambda d: d[3])
            offset_x = (best_cx - w / 2) / (w / 2)
            self._base_detected = True
            self._base_offset = offset_x

            m = Bool(); m.data = True
            self.base_detected_pub.publish(m)
            om = Float32(); om.data = float(offset_x)
            self.base_offset_pub.publish(om)

            wx, wy = self._project_pixel_to_world(best_cx, best_cy, w, h)
            wp = String()
            wp.data = f'{wx:.3f},{wy:.3f}'
            self.base_world_pub.publish(wp)
            return

        self._base_detected = False
        self._base_offset = 0.0
        m = Bool(); m.data = False
        self.base_detected_pub.publish(m)

    def _project_pixel_to_world(self, cx, cy, img_w, img_h):
        """Pinhole projection from pixel coordinates to world ENU position."""
        hfov = self.get_parameter('camera_hfov_rad').value
        alt = self._pose_z
        if alt < 0.3:
            return self._pose_x, self._pose_y

        half_w = alt * math.tan(hfov / 2.0)
        aspect = float(img_h) / float(img_w)
        half_h = half_w * aspect

        nx = (cx - img_w / 2.0) / (img_w / 2.0)
        ny = (cy - img_h / 2.0) / (img_h / 2.0)

        if self.get_parameter('camera_axis_flip_u').value:
            nx = -nx
        if self.get_parameter('camera_axis_flip_v').value:
            ny = -ny

        yaw = self._current_yaw
        lat = nx * half_w
        fwd = ny * half_h
        wx = self._pose_x + fwd * math.cos(yaw) + lat * math.sin(yaw)
        wy = self._pose_y + fwd * math.sin(yaw) - lat * math.cos(yaw)
        return wx, wy

    @staticmethod
    def _verify_cross_shape(roi_yellow):
        """Verify yellow pixels form a cross pattern (+ shape) in the ROI.

        Checks that yellow is spread through both the horizontal and vertical
        center bands — characteristic of a cross, not a random blob.
        """
        rh, rw = roi_yellow.shape[:2]
        if rh < 4 or rw < 4:
            return False

        band = max(rh // 4, 2)
        mid_y = rh // 2
        mid_x = rw // 2

        h_strip = roi_yellow[mid_y - band:mid_y + band, :]
        v_strip = roi_yellow[:, mid_x - band:mid_x + band]

        h_coverage = cv2.countNonZero(h_strip) / max(h_strip.size, 1)
        v_coverage = cv2.countNonZero(v_strip) / max(v_strip.size, 1)

        return h_coverage > 0.10 and v_coverage > 0.10

    def _detect_pipeline(self, hsv, w, h, debug):
        """Detect orange pipeline and compute lateral offset."""
        h_min = self.get_parameter('orange_h_min').value
        h_max = self.get_parameter('orange_h_max').value
        s_min = self.get_parameter('orange_s_min').value
        v_min = self.get_parameter('orange_v_min').value
        min_area = self.get_parameter('pipeline_min_area').value

        lower = np.array([h_min, s_min, v_min])
        upper = np.array([h_max, 255, 255])
        mask = cv2.inRange(hsv, lower, upper)

        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (7, 7))
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        best = None
        best_area = 0
        for c in contours:
            area = cv2.contourArea(c)
            if area > min_area and area > best_area:
                best = c
                best_area = area

        if best is not None:
            M = cv2.moments(best)
            if M['m00'] > 0:
                cx = int(M['m10'] / M['m00'])
                cy = int(M['m01'] / M['m00'])
                offset = (cx - w / 2) / (w / 2)

                self._pipeline_detected = True
                self._pipeline_offset = offset

                dm = Bool(); dm.data = True
                self.pipeline_detected_pub.publish(dm)
                om = Float32(); om.data = float(offset)
                self.pipeline_offset_pub.publish(om)

                if debug is not None:
                    cv2.drawContours(debug, [best], -1, (0, 140, 255), 2)
                    cv2.circle(debug, (cx, cy), 6, (0, 140, 255), -1)
                    # Pipeline center line
                    cv2.line(debug, (cx, 0), (cx, h), (0, 100, 200), 1)
                    # Image center reference
                    cv2.line(debug, (w // 2, 0), (w // 2, h), (100, 100, 100), 1)
                return

        self._pipeline_detected = False
        self._pipeline_offset = 0.0
        dm = Bool(); dm.data = False
        self.pipeline_detected_pub.publish(dm)

    def _detect_sensors(self, hsv, w, h, debug):
        """Detect red/green sensor squares on the pipeline."""
        min_area = self.get_parameter('sensor_min_area').value
        max_area = self.get_parameter('sensor_max_area').value

        red_lower1 = np.array([self.get_parameter('red_h_min').value,
                               self.get_parameter('red_s_min').value,
                               self.get_parameter('red_v_min').value])
        red_upper1 = np.array([self.get_parameter('red_h_max').value, 255, 255])
        red_lower2 = np.array([self.get_parameter('red_h_min2').value,
                               self.get_parameter('red_s_min').value,
                               self.get_parameter('red_v_min').value])
        red_upper2 = np.array([self.get_parameter('red_h_max2').value, 255, 255])

        mask_red = cv2.inRange(hsv, red_lower1, red_upper1) | cv2.inRange(hsv, red_lower2, red_upper2)

        green_lower = np.array([self.get_parameter('green_h_min').value,
                                self.get_parameter('green_s_min').value,
                                self.get_parameter('green_v_min').value])
        green_upper = np.array([self.get_parameter('green_h_max').value, 255, 255])
        mask_green = cv2.inRange(hsv, green_lower, green_upper)

        for color_name, mask, draw_color in [('red', mask_red, (0, 0, 255)),
                                              ('green', mask_green, (0, 255, 0))]:
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for c in contours:
                area = cv2.contourArea(c)
                if min_area < area < max_area:
                    x, y, cw, ch = cv2.boundingRect(c)
                    aspect = float(cw) / ch if ch > 0 else 0
                    if 0.5 < aspect < 2.0:
                        cx = x + cw // 2
                        cy = y + ch // 2
                        sm = String()
                        sm.data = f'{color_name}:{cx},{cy}'
                        self.sensor_detected_pub.publish(sm)
                        log_info(f'Sensor: {color_name} at ({cx},{cy}) area={area:.0f}')

                        if color_name == 'red':
                            self._sensors_red += 1
                            self._sensors_this_frame_red += 1
                        else:
                            self._sensors_green += 1
                            self._sensors_this_frame_green += 1

                        if debug is not None:
                            cv2.rectangle(debug, (x, y), (x + cw, y + ch), draw_color, 2)
                            label = f'{color_name.upper()} a={area:.0f}'
                            cv2.putText(debug, label, (x, y - 5),
                                        FONT, 0.45, draw_color, 1)
                            cv2.circle(debug, (cx, cy), 4, (255, 255, 255), -1)

    # ── HUD Drawing ─────────────────────────────────────────────────────

    def _draw_hud(self, debug, img_w, img_h):
        """Draw complete HUD overlay on the debug image."""
        self._draw_mission_panel(debug, img_w, img_h)
        self._draw_position_panel(debug, img_w, img_h)
        self._draw_base_panel(debug, img_w, img_h)
        self._draw_pipeline_panel(debug, img_w, img_h)
        self._draw_sensor_panel(debug, img_w, img_h)
        if self._mapping_status:
            self._draw_mapping_panel(debug, img_w, img_h)
        if self._score_data:
            self._draw_score_panel(debug, img_w, img_h)

    def _draw_panel_bg(self, debug, x0, y0, box_w, box_h, border_color=(0, 200, 200)):
        """Draw a semi-transparent panel background."""
        overlay = debug.copy()
        cv2.rectangle(overlay, (x0, y0), (x0 + box_w, y0 + box_h), (30, 30, 30), -1)
        cv2.rectangle(overlay, (x0, y0), (x0 + box_w, y0 + box_h), border_color, 1)
        cv2.addWeighted(overlay, 0.82, debug, 0.18, 0, debug)

    def _draw_mission_panel(self, debug, img_w, img_h):
        """Top-left: mission state, nav state, mode, phase, FPS."""
        pad = 6
        fs = 0.42
        lh = 16

        phase_name = {1: 'MAPPING', 2: 'INSPECTION', 3: 'GAS CH4', 4: 'TRANSPORT'}
        phase_str = phase_name.get(self._active_phase, f'P{self._active_phase}')

        state_short = self._mission_state
        if state_short.startswith('PHASE'):
            state_short = state_short.split('_', 1)[-1] if '_' in state_short else state_short

        lines = [
            (f'Phase {self._active_phase}: {phase_str}', (0, 255, 255)),
            (f'Mission: {state_short}', (200, 255, 200)),
            (f'Nav: {self._nav_state}', (255, 200, 100)),
            (f'Mode: {self._active_mode.upper()}', (180, 180, 255)),
            (f'FCU: {self._mission_mode}', (200, 200, 200)),
            (f'FPS: {self._fps:.1f}', (150, 150, 150)),
        ]

        box_w = 210
        box_h = len(lines) * lh + 2 * pad
        x0 = 4
        y0 = 4

        self._draw_panel_bg(debug, x0, y0, box_w, box_h)
        for i, (txt, color) in enumerate(lines):
            y = y0 + pad + (i + 1) * lh - 3
            cv2.putText(debug, txt, (x0 + pad, y), FONT, fs, color, 1)

    def _draw_position_panel(self, debug, img_w, img_h):
        """Top-right: position X/Y/Z, heading, battery."""
        pad = 6
        fs = 0.42
        lh = 16

        yaw_deg = math.degrees(self._current_yaw)
        batt_color = (0, 255, 0) if self._battery_voltage > 14.0 else (
            (0, 200, 255) if self._battery_voltage > 12.0 else (0, 0, 255))

        lines = [
            (f'X: {self._pose_x:+.2f} m', (200, 200, 200)),
            (f'Y: {self._pose_y:+.2f} m', (200, 200, 200)),
            (f'Z: {self._pose_z:.2f} m', (100, 255, 100)),
            (f'Yaw: {yaw_deg:+.1f} deg', (200, 200, 200)),
        ]
        if self._battery_voltage > 1.0:
            lines.append((f'Batt: {self._battery_voltage:.1f}V', batt_color))

        box_w = 160
        box_h = len(lines) * lh + 2 * pad
        x0 = img_w - box_w - 4
        y0 = 4

        self._draw_panel_bg(debug, x0, y0, box_w, box_h)
        for i, (txt, color) in enumerate(lines):
            y = y0 + pad + (i + 1) * lh - 3
            cv2.putText(debug, txt, (x0 + pad, y), FONT, fs, color, 1)

    def _draw_base_panel(self, debug, img_w, img_h):
        """Bottom-left: base detection + offset bar."""
        pad = 6
        fs = 0.42
        lh = 16

        det = self._base_detected
        det_color = (0, 255, 255) if det else (100, 100, 100)
        status = 'DETECTED' if det else 'NOT FOUND'

        lines = [
            f'Base: {status}',
            f'Offset: {self._base_offset:+.2f}',
        ]

        box_w = 175
        box_h = len(lines) * lh + 2 * pad + 14
        x0 = 4
        y0 = img_h - box_h - 4

        self._draw_panel_bg(debug, x0, y0, box_w, box_h, det_color)
        for i, s in enumerate(lines):
            y = y0 + pad + (i + 1) * lh - 3
            cv2.putText(debug, s, (x0 + pad, y), FONT, fs, det_color, 1)

        # Offset bar
        bar_w = box_w - 2 * pad
        bar_y = y0 + box_h - 10
        bar_cx = x0 + pad + bar_w // 2
        cv2.line(debug, (x0 + pad, bar_y), (x0 + pad + bar_w, bar_y), (80, 80, 80), 1)
        cv2.line(debug, (bar_cx, bar_y - 5), (bar_cx, bar_y + 5), (255, 255, 255), 1)
        if det:
            bar_x = int(bar_cx + self._base_offset * (bar_w // 2))
            bar_x = max(x0 + pad, min(x0 + pad + bar_w, bar_x))
            cv2.circle(debug, (bar_x, bar_y), 4, det_color, -1)

    def _draw_pipeline_panel(self, debug, img_w, img_h):
        """Bottom-center: pipeline detection + offset bar."""
        pad = 6
        fs = 0.42
        lh = 16

        det = self._pipeline_detected
        det_color = (0, 140, 255) if det else (100, 100, 100)
        status = 'TRACKING' if det else 'LOST'

        lines = [
            f'Pipeline: {status}',
            f'Offset: {self._pipeline_offset:+.2f}',
        ]

        box_w = 175
        box_h = len(lines) * lh + 2 * pad + 14
        x0 = (img_w - box_w) // 2
        y0 = img_h - box_h - 4

        self._draw_panel_bg(debug, x0, y0, box_w, box_h, det_color)
        for i, s in enumerate(lines):
            y = y0 + pad + (i + 1) * lh - 3
            cv2.putText(debug, s, (x0 + pad, y), FONT, fs, det_color, 1)

        # Offset bar
        bar_w = box_w - 2 * pad
        bar_y = y0 + box_h - 10
        bar_cx = x0 + pad + bar_w // 2
        cv2.line(debug, (x0 + pad, bar_y), (x0 + pad + bar_w, bar_y), (80, 80, 80), 1)
        cv2.line(debug, (bar_cx, bar_y - 5), (bar_cx, bar_y + 5), (255, 255, 255), 1)
        if det:
            bar_x = int(bar_cx + self._pipeline_offset * (bar_w // 2))
            bar_x = max(x0 + pad, min(x0 + pad + bar_w, bar_x))
            cv2.circle(debug, (bar_x, bar_y), 4, det_color, -1)

    def _draw_sensor_panel(self, debug, img_w, img_h):
        """Bottom-right: sensor detection counts."""
        pad = 6
        fs = 0.42
        lh = 16

        r_now = self._sensors_this_frame_red
        g_now = self._sensors_this_frame_green

        lines = [
            ('Sensors', (200, 200, 200)),
            (f'Red(defect): {self._sensors_red}', (0, 0, 255) if r_now > 0 else (150, 100, 100)),
            (f'Green(ok):   {self._sensors_green}', (0, 255, 0) if g_now > 0 else (100, 150, 100)),
        ]

        box_w = 175
        box_h = len(lines) * lh + 2 * pad
        x0 = img_w - box_w - 4
        y0 = img_h - box_h - 4

        border = (0, 0, 255) if r_now > 0 else ((0, 255, 0) if g_now > 0 else (100, 100, 100))
        self._draw_panel_bg(debug, x0, y0, box_w, box_h, border)
        for i, (txt, color) in enumerate(lines):
            y = y0 + pad + (i + 1) * lh - 3
            cv2.putText(debug, txt, (x0 + pad, y), FONT, fs, color, 1)

    def _draw_mapping_panel(self, debug, img_w, img_h):
        """Left side: mapping progress during Phase 1."""
        pad = 6
        fs = 0.42
        lh = 16
        ms = self._mapping_status

        progress = ms.get('progress', 0)
        confirmed = ms.get('confirmed', 0)
        expected = ms.get('expected', 5)
        wp_info = ms.get('waypoint', '?/?')
        clusters = ms.get('clusters', 0)

        active_color = (255, 200, 0)
        lines = [
            ('MAPPING', active_color),
            (f'Progress: {progress * 100:.0f}%', (200, 200, 200)),
            (f'Waypoint: {wp_info}', (200, 200, 200)),
            (f'Clusters: {clusters}', (180, 180, 180)),
            (f'Confirmed: {confirmed}/{expected}',
             (0, 255, 0) if confirmed >= expected else (0, 200, 255)),
        ]

        box_w = 185
        box_h = len(lines) * lh + 2 * pad + 10
        x0 = 4
        y0 = 120

        self._draw_panel_bg(debug, x0, y0, box_w, box_h, active_color)
        for i, (txt, color) in enumerate(lines):
            y = y0 + pad + (i + 1) * lh - 3
            cv2.putText(debug, txt, (x0 + pad, y), FONT, fs, color, 1)

        bar_y = y0 + box_h - 8
        bar_w = box_w - 2 * pad
        cv2.rectangle(debug, (x0 + pad, bar_y - 4),
                      (x0 + pad + bar_w, bar_y + 4), (60, 60, 60), -1)
        fill = int(progress * bar_w)
        if fill > 0:
            cv2.rectangle(debug, (x0 + pad, bar_y - 4),
                          (x0 + pad + fill, bar_y + 4), active_color, -1)

    def _draw_score_panel(self, debug, img_w, img_h):
        """Right side: scoring breakdown."""
        pad = 6
        fs = 0.40
        lh = 15

        lines = [('SCORE', (0, 255, 255))]
        total = 0
        for key, val in self._score_data.items():
            if isinstance(val, (int, float)):
                total += val
                label = key.replace('_', ' ').title()
                color = (0, 255, 0) if val > 0 else (150, 150, 150)
                lines.append((f'{label}: {val}', color))
        lines.append((f'Total: {total}', (0, 255, 255)))

        box_w = 185
        box_h = len(lines) * lh + 2 * pad
        x0 = img_w - box_w - 4
        y0 = 100

        self._draw_panel_bg(debug, x0, y0, box_w, box_h, (0, 200, 200))
        for i, (txt, color) in enumerate(lines):
            y = y0 + pad + (i + 1) * lh - 3
            cv2.putText(debug, txt, (x0 + pad, y), FONT, fs, color, 1)


def main(args=None):
    rclpy.init(args=args)
    node = ArenaVisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass

if __name__ == '__main__':
    main()
