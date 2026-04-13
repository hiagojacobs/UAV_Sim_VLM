#!/usr/bin/python3
"""
VLM Challenge Node - State machine for competition challenges.
Challenge 1: Detect and impact a traffic cone on a yellow arc.
Challenge 2: Track and land on a moving delivery marker (launch_pad = takeoff position).

Reuses the MAVROS takeoff/arm/offboard patterns from mission_manager_node.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from std_msgs.msg import Bool, Float64
from geometry_msgs.msg import PoseStamped, Quaternion, Point
from geographic_msgs.msg import GeoPointStamped
from sensor_msgs.msg import BatteryState, Image
from enum import Enum, auto
import math
import time
from node_logger import NodeLogger

try:
    from cv_bridge import CvBridge
    import cv2
    CV_AVAILABLE = True
except ImportError:
    CV_AVAILABLE = False

try:
    from mavros_msgs.msg import RCIn
    RCIN_AVAILABLE = True
except ImportError:
    RCIN_AVAILABLE = False

IDENTITY_QUATERNION = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)

try:
    from mavros_msgs.srv import CommandBool, SetMode, CommandTOL, CommandLong
    from mavros_msgs.msg import State
    MAVROS_AVAILABLE = True
except ImportError:
    MAVROS_AVAILABLE = False

_log = NodeLogger("Challenge", "magenta")


class ChallengeState(Enum):
    IDLE = auto()
    WAITING_FOR_FCU = auto()
    WAITING_FOR_POSITION = auto()
    EKF_STABILIZATION = auto()
    ARMING = auto()
    WAITING_FOR_ARM_STABILITY = auto()
    STREAMING_FOR_OFFBOARD = auto()
    SWITCHING_TO_OFFBOARD = auto()
    CLIMBING = auto()
    # Challenge 1: Cone impact
    WAITING_FOR_CONE = auto()
    APPROACHING_CONE = auto()
    IMPACTING_CONE = auto()
    RETREATING = auto()
    # Challenge 2: Moving delivery marker (launch_pad = takeoff position)
    SEARCHING_DELIVERY_MARKER = auto()
    TRACKING_DELIVERY_MARKER = auto()
    CENTERING_VISUAL = auto()
    DESCENDING = auto()
    # Shared
    RETURNING_HOME = auto()
    LANDING = auto()
    SAFETY_LAND = auto()


class ChallengeNode(Node):

    def __init__(self):
        super().__init__('challenge_node')

        # ---- Parameters ----
        self.declare_parameter('use_mavros', True)
        self.declare_parameter('mavros_namespace', '/mavros')
        self.declare_parameter('challenge_id', 1)
        self.declare_parameter('target_altitude', 1.0)
        self.declare_parameter('setpoint_frame_id', 'map')
        self.declare_parameter('auto_start', True)
        # Takeoff / safety
        self.declare_parameter('ekf_stabilization_seconds', 12.0)
        self.declare_parameter('set_ekf_origin', False)
        self.declare_parameter('ekf_origin_lat', 0.0)
        self.declare_parameter('ekf_origin_lon', 0.0)
        self.declare_parameter('ekf_origin_alt', 0.0)
        self.declare_parameter('pose_timeout_seconds', 5.0)
        self.declare_parameter('min_battery_voltage', 0.0)
        self.declare_parameter('landed_altitude_threshold', 0.15)
        self.declare_parameter('rc_safety_enabled', False)
        self.declare_parameter('rc_land_channel', 7)
        self.declare_parameter('rc_rtl_channel', 8)
        self.declare_parameter('rc_switch_pwm_threshold', 1500)
        # Position control
        self.declare_parameter('kp_position', 0.6)
        self.declare_parameter('max_step', 0.3)
        self.declare_parameter('position_tolerance', 0.05)
        # Challenge 1 params
        self.declare_parameter('cone_wait_timeout', 60.0)
        self.declare_parameter('post_takeoff_hold_seconds', 15.0)  # wait at altitude before allowed to approach cone
        self.declare_parameter('cone_stable_readings', 5)
        self.declare_parameter('impact_altitude_offset', 0.12)
        self.declare_parameter('max_approach_altitude', 0.85)  # stay below gate crossbar (~0.95 m)
        self.declare_parameter('impact_forward_speed', 0.5)
        self.declare_parameter('retreat_distance', 1.0)
        self.declare_parameter('retreat_hold_seconds', 3.0)
        self.declare_parameter('anti_divergence_max', 5)
        self.declare_parameter('cone_lost_timeout', 5.0)
        self.declare_parameter('approach_timeout', 45.0)
        self.declare_parameter('camera_fov_horizontal', 1.047)
        self.declare_parameter('bearing_timeout', 1.0)
        self.declare_parameter('cone_follow_readings', 2)
        self.declare_parameter('cone_approach_x_only', False)
        self.declare_parameter('retreat_back_x', 1.0)
        self.declare_parameter('cone_max_target_jump', 1.0)
        self.declare_parameter('cone_max_jump_reject', 1.5)  # reject reading entirely if raw jump > this (m)
        # Challenge 2 params
        self.declare_parameter('delivery_marker_search_timeout', 60.0)
        self.declare_parameter('delivery_marker_approach_speed', 0.8)  # m/s toward marker
        self.declare_parameter('delivery_marker_approach_x', 2.0)      # known X of marker (world frame)
        self.declare_parameter('delivery_marker_approach_margin', 0.5) # m from approach_x to switch to centering
        self.declare_parameter('switch_to_visual_distance', 1.0)
        self.declare_parameter('kp_pixel', 0.002)
        self.declare_parameter('pixel_center_x', 320)
        self.declare_parameter('pixel_center_y', 240)
        self.declare_parameter('pixel_tolerance', 10)
        self.declare_parameter('descent_step', 0.05)
        self.declare_parameter('min_landing_altitude', 0.15)
        self.declare_parameter('delivery_marker_lost_timeout', 3.0)
        self.declare_parameter('descent_pause_error_px', 400)  # pause descent if pixel error > this (marker moved far)
        # Debug overlay
        self.declare_parameter('publish_debug_image', True)
        self.declare_parameter('debug_camera_topic', '/camera/forward/image_raw')
        self.declare_parameter('debug_rate', 5.0)

        ns = self.get_parameter('mavros_namespace').value
        if ns and not ns.startswith('/'):
            ns = '/' + ns

        self.challenge_id = self.get_parameter('challenge_id').value
        self.setpoint_frame_id = self.get_parameter('setpoint_frame_id').value
        self.ekf_stab_seconds = self.get_parameter('ekf_stabilization_seconds').value
        self.pose_timeout_seconds = self.get_parameter('pose_timeout_seconds').value
        self.min_battery_voltage = self.get_parameter('min_battery_voltage').value
        self._set_ekf_origin = self.get_parameter('set_ekf_origin').value
        self._ekf_origin_sent = False

        # ---- State ----
        self.state = ChallengeState.IDLE
        self.drone_state = State() if MAVROS_AVAILABLE else None
        self.current_pose = PoseStamped()
        self.target_setpoint = PoseStamped()
        self._pose_x = 0.0
        self._pose_y = 0.0
        self._pose_z = 0.0
        self._last_pose_time = time.time()
        self._pose_timeout_warned = False
        self.state_entry_time = self.get_clock().now()
        self._battery_voltage = 0.0
        self._battery_warned = False
        self._low_battery_count = 0
        self._takeoff_yaw = 0.0
        self._last_valid_quat = IDENTITY_QUATERNION
        # RC safety
        self._rc_safety_enabled = self.get_parameter('rc_safety_enabled').value
        self._rc_land_channel = self.get_parameter('rc_land_channel').value
        self._rc_switch_threshold = self.get_parameter('rc_switch_pwm_threshold').value
        self._rc_channels = []

        # Home position (saved at takeoff for return-to-pad)
        self._home_position = None
        self._cone_impacted = False

        # Challenge 1 state
        self._cone_detected = False
        self._cone_position = None
        self._cone_readings = []
        self._cone_stable_count = 0
        self._cone_target = None
        self._cone_last_seen = 0.0
        self._cone_bearing = None
        self._cone_bearing_time = 0.0
        self._approach_err_prev = None
        self._approach_diverg_count = 0
        self._impact_position = None
        self._retreat_target = None
        self._retreat_start_time = None
        self._cone_positions_log = []
        self._cone_y_fixed = None
        self._cone_z_fixed = None

        # Challenge 2 state (delivery_marker = moving target; launch_pad = takeoff position in _home_position)
        # Forward camera: tracking while approaching
        self._delivery_marker_detected = False
        self._delivery_marker_h_offset = 0.0
        self._delivery_marker_h_center = None
        self._delivery_marker_3d_position = None
        self._delivery_marker_last_seen = 0.0
        self._delivery_marker_last_y = None  # last known world Y of marker (for blind advance)
        # Down camera: centering and landing (mission 2 uses both cameras)
        self._delivery_marker_down_detected = False
        self._delivery_marker_down_center = None
        self._delivery_marker_down_last_seen = 0.0
        self._centering_enter_time = 0.0  # wall time when CENTERING_VISUAL was entered
        self._centering_min_err = float('inf')  # smallest pix error seen since entering (convergence check)
        self._centering_min_err_time = 0.0      # when that minimum was last improved

        # Debug overlay
        self._publish_debug = self.get_parameter('publish_debug_image').value and CV_AVAILABLE
        self._debug_rate = self.get_parameter('debug_rate').value
        self._debug_last_time = 0.0
        self._debug_frame = None
        self._bridge = CvBridge() if CV_AVAILABLE else None
        self._challenge_start_time = time.monotonic()
        self._debug_extra_lines: list = []

        # ---- Publishers ----
        self.setpoint_pub = self.create_publisher(
            PoseStamped, f'{ns}/setpoint_position/local', 10)
        self.status_pub = self.create_publisher(
            Bool, '/vlm/challenge/active', 10)
        self.gp_origin_pub = self.create_publisher(
            GeoPointStamped, f'{ns}/global_position/set_gp_origin', 10)
        if self._publish_debug:
            self._debug_pub = self.create_publisher(
                Image, '/vlm/challenge/debug_image', 1)

        # ---- QoS for MAVROS ----
        mavros_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST, depth=10)

        # ---- Subscribers ----
        if MAVROS_AVAILABLE:
            self.create_subscription(
                State, f'{ns}/state', self._mavros_state_cb, mavros_qos)
        self.create_subscription(
            PoseStamped, f'{ns}/local_position/pose', self._pose_cb, mavros_qos)
        self.create_subscription(
            BatteryState, f'{ns}/battery', self._battery_cb, mavros_qos)
        if self._rc_safety_enabled and RCIN_AVAILABLE:
            self.create_subscription(
                RCIn, f'{ns}/rc/in', self._rc_in_cb, mavros_qos)

        # Challenge 1 subscribers
        self.create_subscription(
            Bool, '/vlm/challenge/cone_detected', self._cone_detected_cb, 10)
        self.create_subscription(
            Point, '/vlm/challenge/cone_position', self._cone_position_cb, 10)
        self.create_subscription(
            Point, '/vlm/challenge/cone_bearing', self._cone_bearing_cb, 10)

        # Challenge 2 subscribers: delivery_marker = red cross on white (T1 style in vlm_moving_landing)
        # Forward camera (T1): search and track. Down camera (T1_down): center and land.
        if self.challenge_id == 2:
            self.create_subscription(
                Bool, '/vlm/vision/t1_marker_detected', self._delivery_marker_detected_cb, 10)
            self.create_subscription(
                Float64, '/vlm/vision/t1_marker_offset', self._delivery_marker_offset_cb, 10)
            self.create_subscription(
                Point, '/vlm/vision/t1_marker_center', self._delivery_marker_center_cb, 10)
            self.create_subscription(
                Bool, '/vlm/vision/t1_marker_down_detected', self._delivery_marker_down_detected_cb, 10)
            self.create_subscription(
                Point, '/vlm/vision/t1_marker_down_center', self._delivery_marker_down_center_cb, 10)
        else:
            self.create_subscription(
                Bool, '/vlm/vision/landing_pad_h_detected', self._delivery_marker_detected_cb, 10)
            self.create_subscription(
                Float64, '/vlm/vision/landing_pad_h_offset', self._delivery_marker_offset_cb, 10)
            self.create_subscription(
                Point, '/vlm/vision/landing_pad_h_center', self._delivery_marker_center_cb, 10)

        # Debug camera subscription
        if self._publish_debug:
            debug_cam_topic = self.get_parameter('debug_camera_topic').value
            cam_qos = QoSProfile(
                reliability=QoSReliabilityPolicy.BEST_EFFORT,
                history=QoSHistoryPolicy.KEEP_LAST, depth=1)
            self.create_subscription(
                Image, debug_cam_topic, self._debug_camera_cb, cam_qos)
            _log.info(f'Debug overlay: /vlm/challenge/debug_image (camera: {debug_cam_topic})')

        # ---- MAVROS Clients ----
        if MAVROS_AVAILABLE and self.get_parameter('use_mavros').value:
            self.arm_client = self.create_client(CommandBool, f'{ns}/cmd/arming')
            self.mode_client = self.create_client(SetMode, f'{ns}/set_mode')

        # State machine at 10Hz for responsive position control
        self.create_timer(0.1, self._state_loop)

        _log.info(f'Challenge {self.challenge_id} node ready '
                  f'(auto_start={self.get_parameter("auto_start").value})')

        if self.get_parameter('auto_start').value:
            self._transition_to(ChallengeState.WAITING_FOR_FCU)

    # ==============================
    #  Callbacks
    # ==============================

    def _mavros_state_cb(self, msg):
        self.drone_state = msg

    def _pose_cb(self, msg: PoseStamped):
        self.current_pose = msg
        self._last_pose_time = time.time()
        self._pose_timeout_warned = False
        try:
            p = msg.pose.position
            self._pose_x = float(p.x) if math.isfinite(p.x) else self._pose_x
            self._pose_y = float(p.y) if math.isfinite(p.y) else self._pose_y
            self._pose_z = float(p.z) if math.isfinite(p.z) else self._pose_z
        except (AttributeError, TypeError):
            pass

    def _battery_cb(self, msg: BatteryState):
        self._battery_voltage = msg.voltage if math.isfinite(msg.voltage) else 0.0

    def _rc_in_cb(self, msg):
        self._rc_channels = list(msg.channels)

    def _cone_detected_cb(self, msg: Bool):
        self._cone_detected = msg.data
        if msg.data:
            self._cone_last_seen = time.time()

    def _cone_position_cb(self, msg: Point):
        self._cone_position = msg
        if msg.x != 0.0 or msg.y != 0.0 or msg.z != 0.0:
            self._cone_readings.append((msg.x, msg.y, msg.z))
            if len(self._cone_readings) > 20:
                self._cone_readings = self._cone_readings[-20:]

    def _cone_bearing_cb(self, msg: Point):
        self._cone_bearing = msg
        self._cone_bearing_time = time.time()

    def _delivery_marker_detected_cb(self, msg: Bool):
        self._delivery_marker_detected = msg.data
        if msg.data:
            self._delivery_marker_last_seen = time.time()

    def _delivery_marker_offset_cb(self, msg: Float64):
        self._delivery_marker_h_offset = msg.data

    def _delivery_marker_center_cb(self, msg: Point):
        self._delivery_marker_h_center = msg

    def _delivery_marker_down_detected_cb(self, msg: Bool):
        self._delivery_marker_down_detected = msg.data
        if msg.data:
            self._delivery_marker_down_last_seen = time.time()

    def _delivery_marker_down_center_cb(self, msg: Point):
        self._delivery_marker_down_center = msg

    def _debug_camera_cb(self, msg: Image):
        """Receive camera frame, draw overlay at debug_rate, publish."""
        now = time.monotonic()
        interval = 1.0 / max(self._debug_rate, 0.1)
        if now - self._debug_last_time < interval:
            return
        self._debug_last_time = now
        try:
            frame = self._bridge.imgmsg_to_cv2(msg, 'bgr8')
            self._draw_debug_overlay(frame)
            out_msg = self._bridge.cv2_to_imgmsg(frame, 'bgr8')
            out_msg.header = msg.header
            self._debug_pub.publish(out_msg)
        except Exception:
            pass

    # ==============================
    #  Debug overlay
    # ==============================

    def _draw_debug_overlay(self, frame):
        """Draw challenge status overlay on the camera frame."""
        h, w = frame.shape[:2]
        font = cv2.FONT_HERSHEY_SIMPLEX
        fs = 0.45
        th = 1
        lh = 18
        pad = 8
        elapsed = time.monotonic() - self._challenge_start_time

        # --- Header bar ---
        header = f'Challenge {self.challenge_id} | {self.state.name} | {elapsed:.0f}s'
        cv2.rectangle(frame, (0, 0), (w, 26), (30, 30, 30), -1)
        cv2.putText(frame, header, (pad, 18), font, 0.5, (0, 255, 255), 1)

        # --- Position panel (top-right) ---
        yaw_deg = math.degrees(self._get_current_yaw())
        armed = (self.drone_state is not None and self.drone_state.armed)
        mode = getattr(self.drone_state, 'mode', '?') if self.drone_state else '?'

        pos_lines = [
            (f'Pos: ({self._pose_x:.2f}, {self._pose_y:.2f}, {self._pose_z:.2f})', (200, 200, 200)),
            (f'Yaw: {yaw_deg:.0f} deg', (200, 200, 200)),
            (f'Mode: {mode} | Armed: {armed}', (0, 255, 0) if armed else (0, 0, 255)),
            (f'Batt: {self._battery_voltage:.1f}V', self._batt_color()),
        ]
        # Setpoint info
        sp = self.target_setpoint.pose.position
        pos_lines.append(
            (f'SP: ({sp.x:.2f}, {sp.y:.2f}, {sp.z:.2f})', (180, 180, 0))
        )
        box_w = 280
        box_h = pad * 2 + lh * len(pos_lines) + 4
        x0 = w - box_w - 4
        y0 = 30
        overlay = frame.copy()
        cv2.rectangle(overlay, (x0, y0), (x0 + box_w, y0 + box_h), (30, 30, 30), -1)
        cv2.rectangle(overlay, (x0, y0), (x0 + box_w, y0 + box_h), (100, 100, 100), 1)
        cv2.addWeighted(overlay, 0.75, frame, 0.25, 0, frame)
        for i, (txt, color) in enumerate(pos_lines):
            y = y0 + pad + (i + 1) * lh
            cv2.putText(frame, txt, (x0 + pad, y), font, fs, color, th)

        # --- Challenge-specific panel (bottom-left) ---
        ch_lines = self._get_challenge_debug_lines()
        if ch_lines:
            box_h2 = pad * 2 + lh * len(ch_lines) + 4
            y0_ch = h - box_h2 - 4
            overlay2 = frame.copy()
            cv2.rectangle(overlay2, (4, y0_ch), (4 + box_w, y0_ch + box_h2), (30, 30, 30), -1)
            cv2.rectangle(overlay2, (4, y0_ch), (4 + box_w, y0_ch + box_h2), (255, 0, 255), 1)
            cv2.addWeighted(overlay2, 0.75, frame, 0.25, 0, frame)
            for i, (txt, color) in enumerate(ch_lines):
                y = y0_ch + pad + (i + 1) * lh
                cv2.putText(frame, txt, (4 + pad, y), font, fs, color, th)

        # --- Crosshair in center ---
        cx, cy = w // 2, h // 2
        cv2.line(frame, (cx - 15, cy), (cx + 15, cy), (0, 255, 0), 1)
        cv2.line(frame, (cx, cy - 15), (cx, cy + 15), (0, 255, 0), 1)

        # --- Cone target marker (Challenge 1) ---
        if self.challenge_id == 1 and self._cone_target is not None:
            self._draw_target_marker(frame, self._cone_target, (0, 165, 255), 'CONE')

        # --- Pad center marker (Challenge 2) ---
        if self.challenge_id == 2 and self._delivery_marker_h_center is not None:
            px = int(self._delivery_marker_h_center.x)
            py = int(self._delivery_marker_h_center.y)
            if 0 <= px < w and 0 <= py < h:
                cv2.circle(frame, (px, py), 12, (0, 255, 0), 2)
                cv2.putText(frame, 'H', (px + 14, py + 4), font, 0.4, (0, 255, 0), 1)

    def _batt_color(self):
        if self._battery_voltage < 1.0:
            return (150, 150, 150)
        if self.min_battery_voltage > 0 and self._battery_voltage < self.min_battery_voltage:
            return (0, 0, 255)
        if self.min_battery_voltage > 0 and self._battery_voltage < self.min_battery_voltage + 0.5:
            return (0, 165, 255)
        return (0, 255, 0)

    def _draw_target_marker(self, frame, target_3d, color, label):
        """Draw a directional indicator toward a 3D target position."""
        h, w = frame.shape[:2]
        dx = target_3d[0] - self._pose_x
        dy = target_3d[1] - self._pose_y
        dist = math.hypot(dx, dy)
        yaw = self._get_current_yaw()
        # Angle from drone forward to target
        angle_to_target = math.atan2(dy, dx) - yaw
        # Project onto image (simplified): X component is lateral, Y is forward
        img_dx = int(60 * math.sin(angle_to_target))
        img_dy = int(-60 * math.cos(angle_to_target))
        cx, cy = w // 2, h // 2
        ex, ey = cx + img_dx, cy + img_dy
        cv2.arrowedLine(frame, (cx, cy), (ex, ey), color, 2, tipLength=0.3)
        cv2.putText(frame, f'{label} {dist:.1f}m', (ex + 5, ey),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, color, 1)

    def _get_challenge_debug_lines(self):
        """Return list of (text, color) tuples for the challenge-specific panel."""
        lines = []
        W = (200, 200, 200)
        G = (0, 255, 0)
        Y = (0, 255, 255)
        R = (0, 0, 255)
        O = (0, 165, 255)

        if self.challenge_id == 1:
            lines.append(('--- Challenge 1: Cone ---', Y))
            lines.append((f'Cone detected: {self._cone_detected}',
                          G if self._cone_detected else R))
            lines.append((f'Readings: {len(self._cone_readings)}', W))
            cone_age = time.time() - self._cone_last_seen if self._cone_last_seen > 0 else -1
            if cone_age >= 0:
                lines.append((f'Last seen: {cone_age:.1f}s ago',
                              G if cone_age < 1.0 else (O if cone_age < 3.0 else R)))
            if self._cone_target:
                lines.append((f'Target (last): ({self._cone_target[0]:.2f}, '
                              f'{self._cone_target[1]:.2f}, {self._cone_target[2]:.2f})', O))
                dist = math.hypot(self._cone_target[0] - self._pose_x,
                                  self._cone_target[1] - self._pose_y)
                lines.append((f'Dist to cone: {dist:.2f}m', W))
            lines.append((f'Impacted: {self._cone_impacted}',
                          G if self._cone_impacted else W))
            if self.state == ChallengeState.RETREATING and self._retreat_target:
                rd = math.hypot(self._retreat_target[0] - self._pose_x,
                                self._retreat_target[1] - self._pose_y)
                lines.append((f'Retreat dist: {rd:.2f}m', W))
            if self.state == ChallengeState.RETURNING_HOME and self._home_position:
                hd = math.hypot(self._home_position[0] - self._pose_x,
                                self._home_position[1] - self._pose_y)
                lines.append((f'Home dist: {hd:.2f}m', Y))

        elif self.challenge_id == 2:
            lines.append(('--- Challenge 2: Moving Pad ---', Y))
            lines.append((f'Delivery marker: {self._delivery_marker_detected}',
                          G if self._delivery_marker_detected else R))
            lines.append((f'H offset: {self._delivery_marker_h_offset:.3f}', W))
            if self._delivery_marker_h_center:
                lines.append((f'H center px: ({self._delivery_marker_h_center.x:.0f}, '
                              f'{self._delivery_marker_h_center.y:.0f})', W))
            age = time.time() - self._delivery_marker_last_seen if self._delivery_marker_last_seen > 0 else -1
            if age >= 0:
                lines.append((f'Last seen: {age:.1f}s ago',
                              G if age < 1.0 else (O if age < 3.0 else R)))
            if self.state == ChallengeState.DESCENDING:
                lines.append((f'Alt: {self._pose_z:.2f}m', W))
                min_alt = self.get_parameter('min_landing_altitude').value
                lines.append((f'Min land alt: {min_alt:.2f}m', W))

        # Extra debug lines appended by state machine
        for txt in self._debug_extra_lines:
            lines.append((txt, W))
        self._debug_extra_lines.clear()

        return lines

    # ==============================
    #  State machine
    # ==============================

    def _transition_to(self, new_state: ChallengeState):
        _log.info(f'Transition: {self.state.name} -> {new_state.name}')
        self.state = new_state
        self.state_entry_time = self.get_clock().now()
        self._execute_entry(new_state)

    def _execute_entry(self, state: ChallengeState):
        if state == ChallengeState.EKF_STABILIZATION:
            self._set_hold_setpoint()
            self._stream_setpoints()
        elif state == ChallengeState.ARMING:
            self._request_arm()
        elif state == ChallengeState.STREAMING_FOR_OFFBOARD:
            self._publish_setpoint()
        elif state == ChallengeState.SWITCHING_TO_OFFBOARD:
            self._publish_setpoint()
        elif state == ChallengeState.CLIMBING:
            self._set_takeoff_setpoint()
            self._stream_setpoints()
        elif state == ChallengeState.WAITING_FOR_CONE:
            self._cone_readings.clear()
            self._cone_stable_count = 0
            self._cone_target = None
            self._cone_y_fixed = None
            self._cone_z_fixed = None
            _log.info('Holding position, waiting for cone detection...')
        elif state == ChallengeState.APPROACHING_CONE:
            self._approach_err_prev = None
            self._approach_diverg_count = 0
            self._cone_last_seen = time.time()
            x_only = self.get_parameter('cone_approach_x_only').value
            if x_only:
                self._cone_y_fixed = self._cone_target[1]
                self._cone_z_fixed = self._cone_target[2]
                _log.info(f'Approaching cone (X only): target X, Y_fixed={self._cone_y_fixed:.2f}, '
                          f'Z_fixed={self._cone_z_fixed:.2f}')
            else:
                self._cone_y_fixed = None
                self._cone_z_fixed = None
                _log.info('Approaching cone: following cone XY(Z), target updates with movement')
        elif state == ChallengeState.IMPACTING_CONE:
            self._cone_impacted = True
            _log.info('Final approach - impacting cone!')
        elif state == ChallengeState.RETREATING:
            self._impact_position = (self._pose_x, self._pose_y, self._pose_z)
            alt = self.get_parameter('target_altitude').value
            if self.challenge_id == 1 and self._home_position:
                rx, ry = self._home_position
                _log.info('Retreating to landing pad (home)')
            else:
                if self.challenge_id == 1:
                    back_x = self.get_parameter('retreat_back_x').value
                    rx = self._pose_x - back_x
                    ry = self._pose_y
                else:
                    dist = self.get_parameter('retreat_distance').value
                    yaw = self._get_current_yaw()
                    rx = self._pose_x - dist * math.cos(yaw)
                    ry = self._pose_y - dist * math.sin(yaw)
            self._retreat_target = (rx, ry, alt)
            self._retreat_start_time = None
            self.target_setpoint.header.stamp = self.get_clock().now().to_msg()
            self.target_setpoint.header.frame_id = self.setpoint_frame_id
            self.target_setpoint.pose.position.x = float(rx)
            self.target_setpoint.pose.position.y = float(ry)
            self.target_setpoint.pose.position.z = float(alt)
            self.target_setpoint.pose.orientation = self._valid_orientation()
            self._stream_setpoints()
            _log.info(f'Retreating to ({rx:.2f}, {ry:.2f}, {alt:.2f})')
        elif state == ChallengeState.SEARCHING_DELIVERY_MARKER:
            self._delivery_marker_detected = False
            _log.info('Holding position, searching for delivery marker...')
        elif state == ChallengeState.TRACKING_DELIVERY_MARKER:
            _log.info('Tracking delivery marker (2D offset-based)...')
        elif state == ChallengeState.CENTERING_VISUAL:
            self._centering_enter_time = time.time()
            self._centering_min_err = float('inf')
            self._centering_min_err_time = time.time()
            _log.info('Centering on delivery marker visually (pixel-based)...')
        elif state == ChallengeState.DESCENDING:
            _log.info('Delivery marker centered, descending...')
        elif state == ChallengeState.RETURNING_HOME:
            if self._home_position:
                hx, hy = self._home_position
            else:
                hx, hy = 0.0, 0.0
            alt = self.get_parameter('target_altitude').value
            self.target_setpoint.header.stamp = self.get_clock().now().to_msg()
            self.target_setpoint.header.frame_id = self.setpoint_frame_id
            self.target_setpoint.pose.position.x = float(hx)
            self.target_setpoint.pose.position.y = float(hy)
            self.target_setpoint.pose.position.z = float(alt)
            self.target_setpoint.pose.orientation = self._valid_orientation()
            self._stream_setpoints()
            _log.info(f'Returning home to ({hx:.2f}, {hy:.2f}, {alt:.2f})')
        elif state == ChallengeState.LANDING:
            self.target_setpoint.pose.position.z = 0.0
            self._stream_setpoints()
            _log.info('Landing...')
        elif state == ChallengeState.SAFETY_LAND:
            if hasattr(self, 'setpoint_timer'):
                self.destroy_timer(self.setpoint_timer)
                delattr(self, 'setpoint_timer')
            self._request_mode("AUTO.LAND")
            _log.error('SAFETY LAND: switching to AUTO.LAND')

    def _state_loop(self):
        alt = self._pose_z
        now = self.get_clock().now()
        duration = (now - self.state_entry_time).nanoseconds / 1e9

        # RC safety check
        if self._check_rc_safety():
            self._state_loop_safety()
            return

        # Battery safety with hysteresis (3 consecutive readings)
        if (self.min_battery_voltage > 0.0
                and self._battery_voltage > 1.0
                and self.state not in (ChallengeState.IDLE, ChallengeState.LANDING,
                                       ChallengeState.SAFETY_LAND)):
            if self._battery_voltage < self.min_battery_voltage:
                self._low_battery_count += 1
            else:
                self._low_battery_count = 0
            if self._low_battery_count >= 3:
                if not self._battery_warned:
                    _log.error(f'LOW BATTERY: {self._battery_voltage:.1f}V '
                               f'< {self.min_battery_voltage:.1f}V - emergency landing')
                    self._battery_warned = True
                self._transition_to(ChallengeState.SAFETY_LAND)
                return

        # Pose timeout safety
        if self.state not in (ChallengeState.IDLE, ChallengeState.WAITING_FOR_FCU,
                              ChallengeState.SAFETY_LAND):
            pose_age = time.time() - self._last_pose_time
            if self.pose_timeout_seconds > 0 and pose_age > self.pose_timeout_seconds:
                if not self._pose_timeout_warned:
                    _log.error(f'POSE TIMEOUT: no pose for {pose_age:.1f}s - SAFETY LAND')
                    self._pose_timeout_warned = True
                self._transition_to(ChallengeState.SAFETY_LAND)
                return

        # ---- Shared startup sequence ----

        if self.state == ChallengeState.IDLE:
            return

        elif self.state == ChallengeState.WAITING_FOR_FCU:
            if self.drone_state is not None and self.drone_state.connected:
                _log.info('Drone connected')
                if self._set_ekf_origin and not self._ekf_origin_sent:
                    self._send_ekf_origin()
                self._transition_to(ChallengeState.WAITING_FOR_POSITION)

        elif self.state == ChallengeState.WAITING_FOR_POSITION:
            p = self.current_pose.pose.position
            has_valid = math.isfinite(p.x) and math.isfinite(p.y) and math.isfinite(p.z)
            has_stamp = self.current_pose.header.stamp.sec > 0
            if has_valid or has_stamp:
                _log.info('Local position estimate OK')
                self._transition_to(ChallengeState.EKF_STABILIZATION)
            else:
                _log.info('Waiting for local position...', throttle=3.0)

        elif self.state == ChallengeState.EKF_STABILIZATION:
            if duration > self.ekf_stab_seconds:
                _log.info('EKF stabilization complete')
                self._transition_to(ChallengeState.ARMING)
            else:
                remaining = self.ekf_stab_seconds - duration
                _log.info(f'Stabilizing EKF... {remaining:.0f}s remaining', throttle=3.0)

        elif self.state == ChallengeState.ARMING:
            if self.drone_state is not None and self.drone_state.armed:
                self._takeoff_yaw = self._get_current_yaw()
                self._home_position = (self._pose_x, self._pose_y)
                _log.info(f'Armed! Takeoff yaw={math.degrees(self._takeoff_yaw):.0f} deg, '
                          f'home=({self._pose_x:.2f}, {self._pose_y:.2f})')
                self._transition_to(ChallengeState.WAITING_FOR_ARM_STABILITY)
            else:
                self._request_arm()

        elif self.state == ChallengeState.WAITING_FOR_ARM_STABILITY:
            if duration > 1.0:
                self._set_takeoff_setpoint()
                self._transition_to(ChallengeState.STREAMING_FOR_OFFBOARD)

        elif self.state == ChallengeState.STREAMING_FOR_OFFBOARD:
            self._publish_setpoint()
            if duration > 2.5:
                self._transition_to(ChallengeState.SWITCHING_TO_OFFBOARD)

        elif self.state == ChallengeState.SWITCHING_TO_OFFBOARD:
            self._publish_setpoint()
            if self.drone_state is not None and self.drone_state.mode == "OFFBOARD":
                _log.info('Offboard mode active')
                self._transition_to(ChallengeState.CLIMBING)
            else:
                self._request_mode("OFFBOARD")

        elif self.state == ChallengeState.CLIMBING:
            self._publish_setpoint()
            target_alt = self.get_parameter('target_altitude').value
            if alt > target_alt * 0.9:
                _log.info(f'Altitude reached ({alt:.2f}m)')
                if self.challenge_id == 1:
                    self._transition_to(ChallengeState.WAITING_FOR_CONE)
                elif self.challenge_id == 2:
                    self._transition_to(ChallengeState.SEARCHING_DELIVERY_MARKER)
                else:
                    _log.error(f'Unknown challenge_id: {self.challenge_id}')
                    self._transition_to(ChallengeState.LANDING)

        # ---- Challenge 1: Cone impact ----

        elif self.state == ChallengeState.WAITING_FOR_CONE:
            self._publish_setpoint()
            timeout = self.get_parameter('cone_wait_timeout').value
            required = self.get_parameter('cone_stable_readings').value
            hold_sec = self.get_parameter('post_takeoff_hold_seconds').value

            if duration > timeout:
                _log.warn(f'Cone wait timeout ({timeout}s), returning home')
                self._transition_to(ChallengeState.RETURNING_HOME)
                return

            if duration < hold_sec:
                _log.info(f'Post-takeoff hold: {duration:.1f}s / {hold_sec:.1f}s',
                          throttle=2.0)
            elif self._cone_detected and len(self._cone_readings) >= required:
                recent = self._cone_readings[-required:]
                avg_x = sum(r[0] for r in recent) / len(recent)
                avg_y = sum(r[1] for r in recent) / len(recent)
                avg_z = sum(r[2] for r in recent) / len(recent)
                spread = max(
                    max(r[0] for r in recent) - min(r[0] for r in recent),
                    max(r[1] for r in recent) - min(r[1] for r in recent),
                )
                if spread < 0.5:
                    self._cone_target = (avg_x, avg_y, avg_z)
                    _log.info(f'Cone stable at ({avg_x:.2f}, {avg_y:.2f}, {avg_z:.2f}), '
                              f'spread={spread:.3f}m')
                    self._transition_to(ChallengeState.APPROACHING_CONE)
                else:
                    _log.info(f'Cone moving (spread={spread:.2f}m), waiting...',
                              throttle=2.0)
            else:
                _log.info(f'Waiting for cone... readings={len(self._cone_readings)}',
                          throttle=3.0)

        elif self.state == ChallengeState.APPROACHING_CONE:
            self._state_loop_approaching_cone()

        elif self.state == ChallengeState.IMPACTING_CONE:
            self._state_loop_impacting_cone(duration)

        elif self.state == ChallengeState.RETREATING:
            self._state_loop_retreating(duration)

        # ---- Challenge 2: Delivery marker (launch_pad = takeoff in _home_position) ----

        elif self.state == ChallengeState.SEARCHING_DELIVERY_MARKER:
            timeout = self.get_parameter('delivery_marker_search_timeout').value
            if duration > timeout:
                _log.warn(f'Delivery marker search timeout ({timeout}s), returning to launch pad')
                self._transition_to(ChallengeState.RETURNING_HOME)
                return
            if self._delivery_marker_detected:
                _log.info('Delivery marker detected!')
                self._transition_to(ChallengeState.TRACKING_DELIVERY_MARKER)
                return
            # Advance toward delivery marker X even while searching
            approach_x = self.get_parameter('delivery_marker_approach_x').value
            approach_speed = self.get_parameter('delivery_marker_approach_speed').value
            approach_margin = self.get_parameter('delivery_marker_approach_margin').value
            target_alt = self.get_parameter('target_altitude').value
            dt = 0.1
            yaw = self._get_current_yaw()
            dist_to_x = approach_x - self._pose_x
            if dist_to_x > approach_margin:
                # Aim directly at approach_x so PX4 flies there at full velocity
                self.target_setpoint.header.stamp = self.get_clock().now().to_msg()
                self.target_setpoint.header.frame_id = self.setpoint_frame_id
                self.target_setpoint.pose.position.x = float(approach_x)
                self.target_setpoint.pose.position.y = float(self._pose_y)
                self.target_setpoint.pose.position.z = float(target_alt)
                self.target_setpoint.pose.orientation = self._valid_orientation()
                _log.info(f'Searching (advancing): X={self._pose_x:.2f} -> {approach_x:.2f}', throttle=3.0)
            else:
                # Already near marker X, hold and scan
                _log.info(f'Searching (holding at X={self._pose_x:.2f}), checking down camera...', throttle=3.0)
                if self._delivery_marker_down_detected:
                    _log.info('Down camera sees marker while searching, going to visual centering')
                    self._transition_to(ChallengeState.CENTERING_VISUAL)
                    return
            self._publish_setpoint()

        elif self.state == ChallengeState.TRACKING_DELIVERY_MARKER:
            self._state_loop_tracking_delivery_marker()

        elif self.state == ChallengeState.CENTERING_VISUAL:
            self._state_loop_centering_visual()

        elif self.state == ChallengeState.DESCENDING:
            self._state_loop_descending()

        # ---- Return home & Landing ----

        elif self.state == ChallengeState.RETURNING_HOME:
            self._publish_setpoint()
            if self._home_position:
                hx, hy = self._home_position
            else:
                hx, hy = 0.0, 0.0
            dist_home = math.hypot(hx - self._pose_x, hy - self._pose_y)
            _log.info(f'Returning home: dist={dist_home:.2f}m', throttle=1.0)
            if dist_home < 0.3:
                _log.info('Home position reached, landing')
                self._transition_to(ChallengeState.LANDING)

        elif self.state == ChallengeState.LANDING:
            if self._home_position:  # launch_pad for Challenge 2
                self.target_setpoint.pose.position.x = float(self._home_position[0])
                self.target_setpoint.pose.position.y = float(self._home_position[1])
            self.target_setpoint.pose.position.z = 0.0
            self.target_setpoint.header.stamp = self.get_clock().now().to_msg()
            self._publish_setpoint()
            landed_thresh = self.get_parameter('landed_altitude_threshold').value
            if alt < landed_thresh:
                if hasattr(self, 'setpoint_timer'):
                    self.destroy_timer(self.setpoint_timer)
                    delattr(self, 'setpoint_timer')
                self._request_disarm()
                _log.info('CHALLENGE COMPLETE - Landed and disarmed!')
                self._transition_to(ChallengeState.IDLE)

        elif self.state == ChallengeState.SAFETY_LAND:
            self._state_loop_safety()

    # ==============================
    #  Challenge 1: Cone approach & impact
    # ==============================

    def _state_loop_approaching_cone(self):
        if self._cone_target is None:
            self._transition_to(ChallengeState.WAITING_FOR_CONE)
            return

        cone_lost_timeout = self.get_parameter('cone_lost_timeout').value
        approach_timeout = self.get_parameter('approach_timeout').value
        bearing_timeout = self.get_parameter('bearing_timeout').value
        now_mono = time.time()
        state_dur = (self.get_clock().now() - self.state_entry_time).nanoseconds / 1e9

        if state_dur > approach_timeout:
            _log.warn(f'Approach timeout ({approach_timeout}s), returning home')
            self._log_cone_positions('APPROACH_TIMEOUT')
            self._transition_to(ChallengeState.RETURNING_HOME)
            return

        if not self._cone_detected and (now_mono - self._cone_last_seen) > cone_lost_timeout:
            _log.warn(f'Cone lost for {cone_lost_timeout}s during approach, returning home')
            self._log_cone_positions('CONE_LOST')
            self._transition_to(ChallengeState.RETURNING_HOME)
            return

        max_step = self.get_parameter('max_step').value
        tolerance = self.get_parameter('position_tolerance').value
        alt_offset = self.get_parameter('impact_altitude_offset').value
        max_alt = self.get_parameter('max_approach_altitude').value
        kp = self.get_parameter('kp_position').value
        follow_n = max(1, self.get_parameter('cone_follow_readings').value)
        x_only = self.get_parameter('cone_approach_x_only').value
        max_diverg = self.get_parameter('anti_divergence_max').value

        y_goal = self._cone_y_fixed if self._cone_y_fixed is not None else self._cone_target[1]
        z_goal = (self._cone_z_fixed if self._cone_z_fixed is not None else self._cone_target[2]) + alt_offset
        z_goal = min(z_goal, max_alt)

        if self._cone_detected and len(self._cone_readings) > 0:
            recent = self._cone_readings[-follow_n:]
            x_new = sum(r[0] for r in recent) / len(recent)
            y_new = sum(r[1] for r in recent) / len(recent)
            z_new = sum(r[2] for r in recent) / len(recent)
            # Reject clearly invalid readings (e.g. cone on ground or far above)
            if z_new < 0.2 or z_new > 2.0:
                x_new = self._cone_target[0]
                y_new = self._cone_target[1]
                z_new = self._cone_target[2]
            do_update = True
            if self._cone_target is not None:
                max_jump = self.get_parameter('cone_max_target_jump').value
                max_reject = self.get_parameter('cone_max_jump_reject').value
                prev = self._cone_target
                dx = x_new - prev[0]
                dy = y_new - prev[1]
                dz = z_new - prev[2]
                jump = math.sqrt(dx*dx + dy*dy + dz*dz)
                if max_reject > 0 and jump > max_reject:
                    # Outlier: keep previous target for this tick, do not update stored target
                    x_goal = prev[0]
                    y_goal = self._cone_y_fixed if self._cone_y_fixed is not None else prev[1]
                    z_goal = min(prev[2] + alt_offset, max_alt)
                    do_update = False
                elif max_jump > 0 and jump > max_jump:
                    alpha = max_jump / jump
                    x_new = prev[0] + alpha * dx
                    y_new = prev[1] + alpha * dy
                    z_new = prev[2] + alpha * dz
            if do_update:
                if not x_only:
                    y_goal = y_new
                    z_goal = z_new + alt_offset
                x_goal = x_new
                self._cone_target = (x_goal, y_goal, z_goal - alt_offset)
                self._cone_positions_log.append((now_mono, x_goal, y_goal, z_goal - alt_offset))
        else:
            x_goal = self._cone_target[0]
        z_goal = min(z_goal, max_alt)

        err_x = x_goal - self._pose_x
        err_y = y_goal - self._pose_y
        dist_xy = math.hypot(err_x, err_y)
        use_xy = not x_only

        if (use_xy and dist_xy <= tolerance) or (x_only and abs(err_x) <= tolerance):
            _log.info(f'Objetivo alcanzado ({"dist" if use_xy else "|err_x|"} <= {tolerance:.2f}m), impact phase')
            self._transition_to(ChallengeState.IMPACTING_CONE)
            return

        if self._approach_err_prev is not None and abs(err_x) > abs(self._approach_err_prev) + 1e-3:
            self._approach_diverg_count += 1
        else:
            self._approach_diverg_count = 0
        self._approach_err_prev = err_x

        if self._approach_diverg_count >= max_diverg:
            _log.warn(f'Error creciendo {self._approach_diverg_count} ciclos, invirtiendo X')
            err_x = -err_x
            self._approach_diverg_count = 0

        delta_x = max(-max_step, min(max_step, kp * err_x))
        new_x = self._pose_x + delta_x
        if use_xy:
            delta_y = max(-max_step, min(max_step, kp * err_y))
            new_y = self._pose_y + delta_y
        else:
            new_y = y_goal

        self.target_setpoint.header.stamp = self.get_clock().now().to_msg()
        self.target_setpoint.header.frame_id = self.setpoint_frame_id
        self.target_setpoint.pose.position.x = float(new_x)
        self.target_setpoint.pose.position.y = float(new_y)
        self.target_setpoint.pose.position.z = float(z_goal)
        self.target_setpoint.pose.orientation = self._valid_orientation()
        self._publish_setpoint()

        _log.info(f'Navegando: x_cmd={new_x:.2f} err={err_x:.2f} goal_x={x_goal:.2f} y={y_goal:.2f} z={z_goal:.2f}',
                  throttle=0.5)

    def _state_loop_impacting_cone(self, duration):
        """Hold at cone (ROS1: already there in X) then retreat; or fly through if not x_only."""
        if self._cone_target is None:
            self._transition_to(ChallengeState.RETREATING)
            return

        x_only = self.get_parameter('cone_approach_x_only').value
        alt_offset = self.get_parameter('impact_altitude_offset').value
        max_alt = self.get_parameter('max_approach_altitude').value
        y_goal = self._cone_y_fixed if self._cone_y_fixed is not None else self._cone_target[1]
        z_base = self._cone_z_fixed if self._cone_z_fixed is not None else self._cone_target[2]
        z_goal = min(z_base + alt_offset, max_alt)
        x_goal = self._cone_target[0]

        if x_only:
            # ROS1 style: we already reached cone in X; hold position briefly then retreat
            self.target_setpoint.header.stamp = self.get_clock().now().to_msg()
            self.target_setpoint.header.frame_id = self.setpoint_frame_id
            self.target_setpoint.pose.position.x = float(self._pose_x)
            self.target_setpoint.pose.position.y = float(y_goal)
            self.target_setpoint.pose.position.z = float(z_goal)
            self.target_setpoint.pose.orientation = self._valid_orientation()
            self._publish_setpoint()
            if duration >= 1.0:
                _log.info('Objetivo alcanzado, retornando al landing pad')
                self._transition_to(ChallengeState.RETREATING)
            return

        follow_n = max(1, self.get_parameter('cone_follow_readings').value)
        impact_speed = self.get_parameter('impact_forward_speed').value
        max_step = self.get_parameter('max_step').value

        if self._cone_detected and len(self._cone_readings) > 0:
            recent = self._cone_readings[-follow_n:]
            x_new = sum(r[0] for r in recent) / len(recent)
            y_new = sum(r[1] for r in recent) / len(recent)
            z_new = sum(r[2] for r in recent) / len(recent)
            if z_new >= 0.2 and z_new <= 2.0:
                max_jump = self.get_parameter('cone_max_target_jump').value
                max_reject = self.get_parameter('cone_max_jump_reject').value
                if self._cone_target is not None:
                    prev = self._cone_target
                    dx = x_new - prev[0]
                    dy = y_new - prev[1]
                    dz = z_new - prev[2]
                    jump = math.sqrt(dx*dx + dy*dy + dz*dz)
                    if max_reject > 0 and jump > max_reject:
                        pass  # keep current x_goal, y_goal, z_goal and _cone_target
                    elif max_jump > 0 and jump > max_jump:
                        alpha = max_jump / jump
                        x_new = prev[0] + alpha * dx
                        y_new = prev[1] + alpha * dy
                        z_new = prev[2] + alpha * dz
                        x_goal = x_new
                        y_goal = y_new
                        z_goal = min(z_new + alt_offset, max_alt)
                        self._cone_target = (x_goal, y_goal, z_goal - alt_offset)
                    else:
                        x_goal = x_new
                        y_goal = y_new
                        z_goal = min(z_new + alt_offset, max_alt)
                        self._cone_target = (x_goal, y_goal, z_goal - alt_offset)
                else:
                    x_goal = x_new
                    y_goal = y_new
                    z_goal = min(z_new + alt_offset, max_alt)
                    self._cone_target = (x_goal, y_goal, z_goal - alt_offset)

        err_x = x_goal - self._pose_x
        err_y = y_goal - self._pose_y
        dist_xy = math.hypot(err_x, err_y)

        step = min(max_step, max(impact_speed, dist_xy * 0.5))
        if dist_xy > 0.05:
            delta_x = (step / dist_xy) * err_x
            delta_y = (step / dist_xy) * err_y
            delta_x = max(-max_step, min(max_step, delta_x))
            delta_y = max(-max_step, min(max_step, delta_y))
        else:
            delta_x = delta_y = 0.0

        new_x = self._pose_x + delta_x
        new_y = self._pose_y + delta_y

        self.target_setpoint.header.stamp = self.get_clock().now().to_msg()
        self.target_setpoint.header.frame_id = self.setpoint_frame_id
        self.target_setpoint.pose.position.x = float(new_x)
        self.target_setpoint.pose.position.y = float(new_y)
        self.target_setpoint.pose.position.z = float(z_goal)
        self.target_setpoint.pose.orientation = self._valid_orientation()
        self._publish_setpoint()

        _log.info(f'Impact: target=({x_goal:.2f},{y_goal:.2f},{z_goal:.2f}) dist={dist_xy:.2f}m',
                  throttle=0.5)

        if duration > 5.0 or (err_x < -0.2 and dist_xy < 0.5):
            _log.info('Impact phase complete, retreating')
            self._transition_to(ChallengeState.RETREATING)

    def _state_loop_retreating(self, duration):
        if self._retreat_target is None:
            self._transition_to(ChallengeState.RETURNING_HOME)
            return

        rx, ry, rz = self._retreat_target
        self.target_setpoint.header.stamp = self.get_clock().now().to_msg()
        self.target_setpoint.header.frame_id = self.setpoint_frame_id
        self.target_setpoint.pose.position.x = float(rx)
        self.target_setpoint.pose.position.y = float(ry)
        self.target_setpoint.pose.position.z = float(rz)
        self.target_setpoint.pose.orientation = self._valid_orientation()
        self._publish_setpoint()

        dist = math.hypot(rx - self._pose_x, ry - self._pose_y)
        hold_sec = self.get_parameter('retreat_hold_seconds').value

        if dist < 0.3:
            if self._retreat_start_time is None:
                self._retreat_start_time = self.get_clock().now()
                _log.info(f'Retreat position reached, holding {hold_sec}s before landing')

            hold_elapsed = (self.get_clock().now() - self._retreat_start_time).nanoseconds / 1e9
            if hold_elapsed >= hold_sec:
                self._log_cone_positions('RETREAT_COMPLETE')
                if self.challenge_id == 1 and self._home_position:
                    _log.info('En landing pad, aterrizando centrado')
                    self._transition_to(ChallengeState.LANDING)
                else:
                    _log.info('Retreat hold complete, returning home')
                    self._transition_to(ChallengeState.RETURNING_HOME)
        else:
            _log.info(f'Retreating: dist={dist:.2f}m', throttle=1.0)

    def _log_cone_positions(self, reason):
        """Log all recorded cone positions for post-analysis."""
        n = len(self._cone_positions_log)
        _log.info(f'=== Cone position log ({reason}) - {n} entries ===')
        if n == 0:
            _log.info('No cone positions recorded')
            return
        for i, (t, x, y, z) in enumerate(self._cone_positions_log[-20:]):
            _log.info(f'  [{i}] t={t:.1f} pos=({x:.2f}, {y:.2f}, {z:.2f})')
        _log.info(f'Impacted: {self._cone_impacted}')
        if self._home_position:
            _log.info(f'Home position: ({self._home_position[0]:.2f}, {self._home_position[1]:.2f})')

    # ==============================
    #  Challenge 2: Delivery marker tracking & landing (launch_pad = takeoff position)
    # ==============================

    def _state_loop_tracking_delivery_marker(self):
        """Track and approach the delivery marker (challenge 2).
        - Forward camera offset → lateral correction in Y (follow marker oscillation)
        - Advance in X toward delivery_marker_approach_x at approach_speed
        - Transition to CENTERING_VISUAL when drone is near marker X OR down camera detects it
        - If marker lost temporarily: continue advancing using last known Y offset
        """
        lost_timeout = self.get_parameter('delivery_marker_lost_timeout').value
        kp = self.get_parameter('kp_position').value
        max_step = self.get_parameter('max_step').value
        approach_speed = self.get_parameter('delivery_marker_approach_speed').value
        approach_x = self.get_parameter('delivery_marker_approach_x').value
        approach_margin = self.get_parameter('delivery_marker_approach_margin').value
        target_alt = self.get_parameter('target_altitude').value
        dt = 0.1
        yaw = self._get_current_yaw()

        # Check if we've reached the approach position → HOLD and wait for down camera
        dist_to_x = approach_x - self._pose_x
        if dist_to_x <= approach_margin:
            # Clamp drone at approach_x: publish a fixed setpoint so PX4 stops advancing.
            # If drone overshot (dist_to_x < 0), this setpoint makes it fly back to approach_x.
            target_y = self._delivery_marker_last_y if self._delivery_marker_last_y is not None else self._pose_y
            self.target_setpoint.header.stamp = self.get_clock().now().to_msg()
            self.target_setpoint.header.frame_id = self.setpoint_frame_id
            self.target_setpoint.pose.position.x = float(approach_x)
            self.target_setpoint.pose.position.y = float(target_y)
            self.target_setpoint.pose.position.z = float(target_alt)
            self.target_setpoint.pose.orientation = self._valid_orientation()
            self._publish_setpoint()
            if self._delivery_marker_down_detected:
                _log.info(f'Down camera confirms marker at X={self._pose_x:.2f}, switching to visual centering')
                self._transition_to(ChallengeState.CENTERING_VISUAL)
            else:
                _log.info(f'Hovering at approach X={approach_x:.2f} (drone={self._pose_x:.2f}), '
                          f'waiting for down camera...', throttle=1.0)
            return

        if not self._delivery_marker_detected:
            since_lost = time.time() - self._delivery_marker_last_seen
            if since_lost > lost_timeout:
                _log.warn(f'Delivery marker lost ({since_lost:.1f}s), returning to search')
                self._transition_to(ChallengeState.SEARCHING_DELIVERY_MARKER)
                return
            # Marker temporarily lost: keep advancing using last known Y
            _log.info(f'Marker lost {since_lost:.1f}s, advancing blind to X={approach_x:.1f}', throttle=1.0)
            lat_world_y = 0.0
        else:
            # Lateral correction: keep marker centered in forward-camera image.
            # Use a small step (max 0.15m) so it doesn't dominate the velocity vector.
            # Target X is set directly to approach_x so PX4 flies there at full speed.
            offset = self._delivery_marker_h_offset
            max_lat = 0.15  # m per cycle — enough to track without slowing forward advance
            lateral = -kp * offset
            lat_world_y = max(-max_lat, min(max_lat, lateral * math.cos(yaw)))
            # Remember last lateral position for when marker is temporarily lost
            self._delivery_marker_last_y = self._pose_y + lat_world_y
            _log.info(f'Tracking: offset={offset:.3f} lat_y={lat_world_y:.3f} '
                      f'pos=({self._pose_x:.2f},{self._pose_y:.2f}) dist_x={dist_to_x:.2f}', throttle=1.0)

        # Down camera override: switch to visual centering immediately
        if self._delivery_marker_down_detected:
            _log.info('Down camera sees delivery marker, switching to visual centering')
            self._transition_to(ChallengeState.CENTERING_VISUAL)
            return

        # Forward: aim directly at approach_x so PX4 flies there at full velocity.
        # Small lateral correction is applied on top of current Y position.
        self.target_setpoint.header.stamp = self.get_clock().now().to_msg()
        self.target_setpoint.header.frame_id = self.setpoint_frame_id
        self.target_setpoint.pose.position.x = float(approach_x)
        self.target_setpoint.pose.position.y = float(self._pose_y + lat_world_y)
        self.target_setpoint.pose.position.z = float(target_alt)
        self.target_setpoint.pose.orientation = self._valid_orientation()
        self._publish_setpoint()

    def _state_loop_centering_visual(self):
        """Pixel-based centering over the delivery marker. Challenge 2: use down camera (centering/landing)."""
        kp_pix = self.get_parameter('kp_pixel').value
        cx_img = self.get_parameter('pixel_center_x').value
        cy_img = self.get_parameter('pixel_center_y').value
        tolerance = self.get_parameter('pixel_tolerance').value
        lost_timeout = self.get_parameter('delivery_marker_lost_timeout').value
        # Challenge 2: centering and landing use down camera; forward cam is for approach only
        use_down = self.challenge_id == 2
        detected = self._delivery_marker_down_detected if use_down else self._delivery_marker_detected
        last_seen = self._delivery_marker_down_last_seen if use_down else self._delivery_marker_last_seen
        center = self._delivery_marker_down_center if use_down else self._delivery_marker_h_center

        if not detected:
            now = time.time()
            # Grace period: detection that happened ≤0.5s before entering centering counts as valid
            seen_since_enter = last_seen >= (self._centering_enter_time - 0.5)
            if not seen_since_enter:
                # Down camera hasn't detected the marker at all since we entered CENTERING.
                # Wait up to 5s for initial detection before giving up.
                initial_timeout = 5.0
                waited = now - self._centering_enter_time
                if waited > initial_timeout:
                    _log.warn(f'Down camera: no detection in {waited:.1f}s since centering start, back to tracking')
                    self._transition_to(ChallengeState.TRACKING_DELIVERY_MARKER)
                    return
                _log.info(f'Waiting for down camera first detection... ({waited:.1f}s / {initial_timeout:.0f}s)',
                          throttle=1.0)
            else:
                # Was detected at some point, now temporarily lost
                if now - last_seen > lost_timeout:
                    _log.warn(f'Delivery marker lost during centering ({now - last_seen:.1f}s), back to tracking')
                    self._transition_to(ChallengeState.TRACKING_DELIVERY_MARKER)
                    return
                _log.info('Down camera: marker temporarily lost, holding position', throttle=1.0)
            self._publish_setpoint()
            return

        if center is None:
            self._publish_setpoint()
            return

        # Pixel error in image frame (X=right, Y=down for typical camera)
        err_x_pix = center.x - cx_img
        err_y_pix = center.y - cy_img

        # Convergence check: if pixel error hasn't improved in 6s, the drone is stuck
        # (e.g. chasing a false-positive or a marker that moved out of reach).
        now = time.time()
        curr_err = math.sqrt(err_x_pix**2 + err_y_pix**2)
        if curr_err < self._centering_min_err - 10:   # improved by at least 10px
            self._centering_min_err = curr_err
            self._centering_min_err_time = now
        elif now - self._centering_min_err_time > 4.0:
            _log.warn(f'Centering stalled (no improvement in 4s, err={curr_err:.0f}px), back to tracking')
            self._transition_to(ChallengeState.TRACKING_DELIVERY_MARKER)
            return

        # Body-frame: marker right (err_x>0) -> move right (body_y<0); marker below (err_y>0) -> move forward
        corr_body_x = kp_pix * err_y_pix
        corr_body_y = -kp_pix * err_x_pix

        # Rotate body-frame corrections into world frame using yaw
        yaw = self._get_current_yaw()
        cos_y = math.cos(yaw)
        sin_y = math.sin(yaw)
        corr_world_x = corr_body_x * cos_y - corr_body_y * sin_y
        corr_world_y = corr_body_x * sin_y + corr_body_y * cos_y

        # Clamp corrections to prevent large overshoots (max 0.1m per step = 1 m/s)
        max_corr = 0.10
        corr_world_x = max(-max_corr, min(max_corr, corr_world_x))
        corr_world_y = max(-max_corr, min(max_corr, corr_world_y))

        # Gradual descent during centering (Challenge 2 / moving target):
        # - Error > 150px: hold altitude (drone still far from marker)
        # - Error <= 150px: slow descent (0.04m/step = 0.4 m/s) while correcting
        # This prevents the marker from escaping the FOV during prolonged centering.
        rough_centered = abs(err_x_pix) <= 150 and abs(err_y_pix) <= 150
        if self.challenge_id == 2 and rough_centered:
            target_z = self._pose_z - 0.04
        else:
            target_z = self._pose_z

        self.target_setpoint.header.stamp = self.get_clock().now().to_msg()
        self.target_setpoint.header.frame_id = self.setpoint_frame_id
        self.target_setpoint.pose.position.x = float(self._pose_x + corr_world_x)
        self.target_setpoint.pose.position.y = float(self._pose_y + corr_world_y)
        self.target_setpoint.pose.position.z = float(max(target_z, 0.0))
        self.target_setpoint.pose.orientation = self._valid_orientation()
        self._publish_setpoint()

        phase = 'slow-descend' if (self.challenge_id == 2 and rough_centered) else 'centering'
        _log.info(f'[{phase}] pix_err=({err_x_pix:.0f},{err_y_pix:.0f}) '
                  f'corr=({corr_world_x:.3f},{corr_world_y:.3f}) alt={self._pose_z:.2f}', throttle=0.5)

        if abs(err_x_pix) <= tolerance and abs(err_y_pix) <= tolerance:
            _log.info('Delivery marker centered, starting fast descent')
            self._transition_to(ChallengeState.DESCENDING)

    def _state_loop_descending(self):
        """Descend while maintaining visual centering on the delivery marker (moving target).
        Challenge 2: use down camera; corrections keep pad centered during descent."""
        kp_pix = self.get_parameter('kp_pixel').value
        cx_img = self.get_parameter('pixel_center_x').value
        cy_img = self.get_parameter('pixel_center_y').value
        tolerance = self.get_parameter('pixel_tolerance').value
        descent_step = self.get_parameter('descent_step').value
        min_alt = self.get_parameter('min_landing_altitude').value
        lost_timeout = self.get_parameter('delivery_marker_lost_timeout').value
        use_down = self.challenge_id == 2
        detected = self._delivery_marker_down_detected if use_down else self._delivery_marker_detected
        last_seen = self._delivery_marker_down_last_seen if use_down else self._delivery_marker_last_seen
        center = self._delivery_marker_down_center if use_down else self._delivery_marker_h_center

        if not detected:
            now = time.time()
            if now - last_seen > lost_timeout:
                _log.warn(f'Delivery marker lost during descent ({now - last_seen:.1f}s), back to centering')
                self._transition_to(ChallengeState.CENTERING_VISUAL)
                return
            _log.info('Down camera: marker temporarily lost during descent, holding', throttle=1.0)
            self._publish_setpoint()
            return

        if center is None:
            self._publish_setpoint()
            return

        err_x_pix = center.x - cx_img
        err_y_pix = center.y - cy_img
        curr_err = math.sqrt(err_x_pix ** 2 + err_y_pix ** 2)
        pause_err_px = self.get_parameter('descent_pause_error_px').value

        # No alt_scale: with kp=0.003 the clamp already dominates for most errors.
        # Removing it ensures maximum correction speed at all altitudes (needed for moving target).
        corr_body_x = kp_pix * err_y_pix
        corr_body_y = -kp_pix * err_x_pix

        yaw = self._get_current_yaw()
        cos_y = math.cos(yaw)
        sin_y = math.sin(yaw)
        corr_world_x = corr_body_x * cos_y - corr_body_y * sin_y
        corr_world_y = corr_body_x * sin_y + corr_body_y * cos_y

        # Increased clamp to 0.15m (1.5 m/s) to track faster arbitrary marker movements.
        max_corr = 0.15
        corr_world_x = max(-max_corr, min(max_corr, corr_world_x))
        corr_world_y = max(-max_corr, min(max_corr, corr_world_y))

        centered = abs(err_x_pix) <= tolerance and abs(err_y_pix) <= tolerance

        # Pause descent if marker has moved far from center (> pause_err_px).
        # The drone keeps correcting XY but holds altitude until the marker is within range.
        # This prevents landing far off-center when the marker moves unpredictably.
        if curr_err > pause_err_px:
            new_z = self._pose_z  # hold altitude, keep correcting
            _log.info(f'Descending PAUSED (marker far: err={curr_err:.0f}px > {pause_err_px}px): '
                      f'alt={self._pose_z:.2f}m pix_err=({err_x_pix:.0f},{err_y_pix:.0f})', throttle=1.0)
        elif not centered:
            new_z = self._pose_z - descent_step
            _log.info(f'Descending+tracking: alt={self._pose_z:.2f}m '
                      f'pix_err=({err_x_pix:.0f},{err_y_pix:.0f})', throttle=1.0)
        else:
            new_z = self._pose_z - descent_step
            _log.info(f'Descending (centered): alt={self._pose_z:.2f}m', throttle=1.0)

        self.target_setpoint.header.stamp = self.get_clock().now().to_msg()
        self.target_setpoint.header.frame_id = self.setpoint_frame_id
        self.target_setpoint.pose.position.x = float(self._pose_x + corr_world_x)
        self.target_setpoint.pose.position.y = float(self._pose_y + corr_world_y)
        self.target_setpoint.pose.position.z = float(max(new_z, 0.0))
        self.target_setpoint.pose.orientation = self._valid_orientation()
        self._publish_setpoint()

        if self._pose_z <= min_alt:
            _log.info('Min landing altitude reached, switching to AUTO.LAND')
            self._request_mode("AUTO.LAND")
            self._transition_to(ChallengeState.LANDING)

    # ==============================
    #  Safety
    # ==============================

    def _check_rc_safety(self):
        if not self._rc_safety_enabled or not self._rc_channels:
            return False
        idx = self._rc_land_channel - 1
        if 0 <= idx < len(self._rc_channels) and self._rc_channels[idx] > self._rc_switch_threshold:
            if self.state not in (ChallengeState.IDLE, ChallengeState.SAFETY_LAND):
                _log.error(f'RC SAFETY LAND (CH{self._rc_land_channel})')
                self._transition_to(ChallengeState.SAFETY_LAND)
                return True
            if self.state == ChallengeState.SAFETY_LAND:
                return True
        return False

    def _state_loop_safety(self):
        if self.state == ChallengeState.SAFETY_LAND:
            if self.drone_state is not None and self.drone_state.mode != "AUTO.LAND":
                self._request_mode("AUTO.LAND")
            landed_thresh = self.get_parameter('landed_altitude_threshold').value
            if (self.drone_state is not None and not self.drone_state.armed) or self._pose_z < landed_thresh:
                _log.info('Safety land complete')
                if hasattr(self, 'setpoint_timer'):
                    self.destroy_timer(self.setpoint_timer)
                    delattr(self, 'setpoint_timer')
                self._transition_to(ChallengeState.IDLE)

    # ==============================
    #  MAVROS helpers
    # ==============================

    def _request_arm(self):
        if MAVROS_AVAILABLE and hasattr(self, 'arm_client'):
            if self.arm_client.service_is_ready():
                req = CommandBool.Request(value=True)
                self.arm_client.call_async(req)

    def _request_disarm(self):
        if MAVROS_AVAILABLE and hasattr(self, 'arm_client'):
            if self.arm_client.service_is_ready():
                req = CommandBool.Request(value=False)
                self.arm_client.call_async(req)

    def _request_mode(self, mode_name):
        if MAVROS_AVAILABLE and hasattr(self, 'mode_client'):
            if self.mode_client.service_is_ready():
                req = SetMode.Request(custom_mode=mode_name)
                self.mode_client.call_async(req)

    def _yaw_quaternion(self, yaw_rad):
        return Quaternion(
            x=0.0, y=0.0,
            z=float(math.sin(yaw_rad / 2.0)),
            w=float(math.cos(yaw_rad / 2.0)))

    def _get_current_yaw(self):
        q = self.current_pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny, cosy)

    def _valid_orientation(self):
        q = self.current_pose.pose.orientation
        x = getattr(q, 'x', 0.0) or 0.0
        y = getattr(q, 'y', 0.0) or 0.0
        z = getattr(q, 'z', 0.0) or 0.0
        w = getattr(q, 'w', 1.0) or 1.0
        if not all(math.isfinite(v) for v in (x, y, z, w)):
            return self._last_valid_quat
        n2 = x * x + y * y + z * z + w * w
        if n2 < 0.01:
            return self._last_valid_quat
        self._last_valid_quat = q
        return q

    def _set_hold_setpoint(self):
        self.target_setpoint.header.stamp = self.get_clock().now().to_msg()
        self.target_setpoint.header.frame_id = self.setpoint_frame_id
        x = getattr(self.current_pose.pose.position, 'x', 0.0) or 0.0
        y = getattr(self.current_pose.pose.position, 'y', 0.0) or 0.0
        z = getattr(self.current_pose.pose.position, 'z', 0.0) or 0.0
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
            x, y, z = 0.0, 0.0, 0.0
        self.target_setpoint.pose.position.x = float(x)
        self.target_setpoint.pose.position.y = float(y)
        self.target_setpoint.pose.position.z = float(z)
        self.target_setpoint.pose.orientation = self._valid_orientation()

    def _set_takeoff_setpoint(self):
        target_alt = self.get_parameter('target_altitude').value
        x = getattr(self.current_pose.pose.position, 'x', 0.0) or 0.0
        y = getattr(self.current_pose.pose.position, 'y', 0.0) or 0.0
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(target_alt)):
            x, y = 0.0, 0.0
            target_alt = max(0.5, float(target_alt) if math.isfinite(target_alt) else 1.0)
        self.target_setpoint.header.stamp = self.get_clock().now().to_msg()
        self.target_setpoint.header.frame_id = self.setpoint_frame_id
        self.target_setpoint.pose.position.x = float(x)
        self.target_setpoint.pose.position.y = float(y)
        self.target_setpoint.pose.position.z = float(target_alt)
        self.target_setpoint.pose.orientation = self._yaw_quaternion(self._takeoff_yaw)
        _log.info(f'Takeoff setpoint: ({x:.2f}, {y:.2f}, {target_alt:.2f})')

    def _stream_setpoints(self):
        if not hasattr(self, 'setpoint_timer'):
            self.setpoint_timer = self.create_timer(0.05, self._publish_setpoint)

    def _publish_setpoint(self):
        if not self.target_setpoint.header.frame_id:
            return
        p = self.target_setpoint.pose.position
        if not (math.isfinite(p.x) and math.isfinite(p.y) and math.isfinite(p.z)):
            return
        MAX_POS = 1e6
        self.target_setpoint.pose.position.x = max(-MAX_POS, min(MAX_POS, float(p.x)))
        self.target_setpoint.pose.position.y = max(-MAX_POS, min(MAX_POS, float(p.y)))
        self.target_setpoint.pose.position.z = max(-MAX_POS, min(MAX_POS, float(p.z)))
        self.target_setpoint.pose.orientation = self._valid_orientation()
        self.target_setpoint.header.stamp = self.get_clock().now().to_msg()
        self.setpoint_pub.publish(self.target_setpoint)

    # ---- EKF Origin ----

    def _send_ekf_origin(self):
        """Publish GPS global origin so PX4 EKF has a NED reference frame.
        Required for VIO setups without GPS. Publishes every 1s for 10s."""
        self._ekf_origin_lat = self.get_parameter('ekf_origin_lat').value
        self._ekf_origin_lon = self.get_parameter('ekf_origin_lon').value
        self._ekf_origin_alt = self.get_parameter('ekf_origin_alt').value
        self._ekf_origin_count = 0
        self._ekf_origin_timer = self.create_timer(1.0, self._ekf_origin_tick)
        self._ekf_origin_sent = True
        _log.info(f'EKF origin publish started: lat={self._ekf_origin_lat}, '
                  f'lon={self._ekf_origin_lon}, alt={self._ekf_origin_alt}')

    def _ekf_origin_tick(self):
        self._ekf_origin_count += 1
        msg = GeoPointStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.position.latitude = float(self._ekf_origin_lat)
        msg.position.longitude = float(self._ekf_origin_lon)
        msg.position.altitude = float(self._ekf_origin_alt)
        self.gp_origin_pub.publish(msg)
        if self._ekf_origin_count >= 10:
            self.destroy_timer(self._ekf_origin_timer)
            _log.info(f'EKF origin publish complete ({self._ekf_origin_count} msgs sent)')


def main(args=None):
    rclpy.init(args=args)
    node = ChallengeNode()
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
