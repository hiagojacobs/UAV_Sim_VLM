#!/usr/bin/python3
"""
VLM Air - Vision Detector Node
Handles all OpenCV-based vision detections:
- Line detection (black dashed line on white street)
- T1 marker detection (red cross)
- Landing pad H marker detection (white H on blue background)
- QR code detection (pyzbar)
Publishes detection results on separate topics for navigation_node to consume.
"""

import json
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float64, String
from geometry_msgs.msg import Point, PoseStamped
from cv_bridge import CvBridge
import cv2
import numpy as np
try:
    from pyzbar import pyzbar
    PYZBAR_AVAILABLE = True
except ImportError:
    PYZBAR_AVAILABLE = False
from node_logger import NodeLogger

_log = NodeLogger("Vision", "green")

_VISION_VERSION = "v2.2-pad-suppress-fix"


class VisionDetectorNode(Node):
    """ROS2 node for vision-based detections using OpenCV."""
    
    def __init__(self):
        super().__init__('vision_detector_node')
        
        # Parameters - Line detection
        self.declare_parameter('camera_topic', '/camera/down/image_raw')
        self.declare_parameter('line_detection_mode', 'dashed')  # 'dashed' (indoor) or 'solid' (race)
        self.declare_parameter('line_roi_top_fraction', 0.6)
        self.declare_parameter('line_black_threshold', 90)
        self.declare_parameter('line_blur_kernel', 5)
        self.declare_parameter('line_morph_closing', 3)
        self.declare_parameter('line_min_black_pixels', 40)
        self.declare_parameter('line_street_min_mean_gray', 60)
        self.declare_parameter('line_center_band_fraction', 0.65)
        self.declare_parameter('line_max_width_px', 50)
        self.declare_parameter('line_min_width_px', 3)
        self.declare_parameter('line_nav_band_fraction', 0.60)
        self.declare_parameter('line_max_row_density', 0.65)
        self.declare_parameter('line_shadow_max_gray', 60)  # max fraction of rows with detections; above = solid shadow, not dashed line
        self.declare_parameter('line_min_contrast', 50)     # min brightness difference between run and its surroundings to reject shadows
        
        # Parameters - Solid line mode v2 (contour-based with shape filtering)
        self.declare_parameter('solid_line_dilate_px', 3)
        self.declare_parameter('solid_line_min_area', 200.0)
        self.declare_parameter('solid_line_min_thinness', 4.5)
        self.declare_parameter('solid_line_max_width_px', 45)
        self.declare_parameter('solid_line_persist_sec', 1.5)
        
        # Parameters - Morphological closing to bridge dashed line gaps
        self.declare_parameter('line_dash_close_h', 40)
        self.declare_parameter('line_dash_close_w', 3)
        
        # Parameters - HLS-based centroid line detection (white street detection)
        self.declare_parameter('line_hls_l_min', 200)
        self.declare_parameter('line_hls_s_max', 80)
        self.declare_parameter('line_hls_connect_dashes', True)
        
        # Parameters - Street edge detection (white street on dark ground)
        self.declare_parameter('use_street_detection', True)
        self.declare_parameter('street_white_threshold', 150)
        self.declare_parameter('street_min_width_px', 15)
        self.declare_parameter('street_max_width_px', 300)
        
        # Parameters - T1 marker detection
        self.declare_parameter('t1_marker_hue_min', 0)
        self.declare_parameter('t1_marker_hue_max', 10)
        self.declare_parameter('t1_marker_sat_min', 100)
        self.declare_parameter('t1_marker_val_min', 100)
        self.declare_parameter('t1_marker_min_area', 500)
        
        # Parameters - Landing pad H marker detection
        self.declare_parameter('landing_pad_h_white_min', 200)
        self.declare_parameter('landing_pad_h_blue_hue_min', 100)
        self.declare_parameter('landing_pad_h_blue_hue_max', 130)
        self.declare_parameter('landing_pad_h_blue_sat_min', 50)
        self.declare_parameter('landing_pad_h_min_area', 500)
        
        # Parameters - Direction marker (green arrow on guide line near gates)
        self.declare_parameter('direction_marker_hue_min', 35)
        self.declare_parameter('direction_marker_hue_max', 85)
        self.declare_parameter('direction_marker_sat_min', 80)
        self.declare_parameter('direction_marker_val_min', 80)
        self.declare_parameter('direction_marker_min_area', 200)
        
        # Parameters - QR detection
        self.declare_parameter('qr_below_zone_bottom_fraction', 0.40)
        self.declare_parameter('qr_below_zone_center_width', 0.5)
        
        # Parameters - QoS (RELIABLE for sim/Gazebo bridge, BEST_EFFORT for real cameras/MAVROS)
        self.declare_parameter('camera_qos_reliable', True)
        self.declare_parameter('pose_qos_reliable', True)
        # Optional second camera (e.g. down) for challenge 2: T1/delivery marker for centering and landing
        self.declare_parameter('camera_down_topic', '')
        
        # Parameters - Adaptive thresholding for real-world lighting robustness
        self.declare_parameter('use_adaptive_threshold', False)
        
        # Parameters - Performance (Jetson / ARM64 optimization)
        self.declare_parameter('processing_rate', 0.0)   # 0 = process every frame; >0 = max Hz
        self.declare_parameter('skip_qr_detection', False)  # True = skip pyzbar in image_callback (use qr_reader_node instead)

        # Parameters - Debug & compass (cardinal directions from sim/cancha)
        self.declare_parameter('publish_debug_image', True)
        self.declare_parameter('pose_topic', '/mavros/local_position/pose')
        self.declare_parameter('pose_yaw_enu', False)  # False = NED (0=North), True = ENU (0=East)
        
        # Load parameters
        self.line_detection_mode = self.get_parameter('line_detection_mode').value  # 'dashed' or 'solid'
        self.line_roi_top_frac = max(0.3, min(0.8, self.get_parameter('line_roi_top_fraction').value))
        self.line_black_threshold = self.get_parameter('line_black_threshold').value
        self.line_blur_kernel = max(0, self.get_parameter('line_blur_kernel').value)
        self.line_morph_closing = max(0, self.get_parameter('line_morph_closing').value)
        self.line_min_black_pixels = self.get_parameter('line_min_black_pixels').value
        self.line_street_min_mean_gray = max(0, min(200, self.get_parameter('line_street_min_mean_gray').value))
        self.line_center_band_frac = max(0.5, min(1.0, self.get_parameter('line_center_band_fraction').value))
        self.line_max_width_px = max(5, self.get_parameter('line_max_width_px').value)
        self.line_min_width_px = max(1, self.get_parameter('line_min_width_px').value)
        self.line_nav_band_frac = max(0.3, min(1.0, self.get_parameter('line_nav_band_fraction').value))
        self.line_max_row_density = max(0.2, min(1.0, self.get_parameter('line_max_row_density').value))
        self.line_shadow_max_gray = max(20, min(200, self.get_parameter('line_shadow_max_gray').value))
        self.line_min_contrast = max(0, min(200, self.get_parameter('line_min_contrast').value))
        
        self._solid_dilate_px = max(0, self.get_parameter('solid_line_dilate_px').value)
        self._solid_min_area = max(1.0, float(self.get_parameter('solid_line_min_area').value))
        self._solid_min_thinness = max(2.0, float(self.get_parameter('solid_line_min_thinness').value))
        self._solid_max_width_px = max(5, self.get_parameter('solid_line_max_width_px').value)
        self._solid_persist_sec = max(0.2, float(self.get_parameter('solid_line_persist_sec').value))
        
        self.line_dash_close_h = max(1, self.get_parameter('line_dash_close_h').value)
        self.line_dash_close_w = max(1, self.get_parameter('line_dash_close_w').value)
        
        self.line_hls_l_min = max(50, min(255, self.get_parameter('line_hls_l_min').value))
        self.line_hls_s_max = max(0, min(255, self.get_parameter('line_hls_s_max').value))
        self.line_hls_connect_dashes = self.get_parameter('line_hls_connect_dashes').value
        
        self.use_street_detection = self.get_parameter('use_street_detection').value
        self.street_white_threshold = self.get_parameter('street_white_threshold').value
        self.street_min_width_px = max(5, self.get_parameter('street_min_width_px').value)
        self.street_max_width_px = max(50, self.get_parameter('street_max_width_px').value)
        
        self.t1_marker_hue_min = self.get_parameter('t1_marker_hue_min').value
        self.t1_marker_hue_max = self.get_parameter('t1_marker_hue_max').value
        self.t1_marker_sat_min = self.get_parameter('t1_marker_sat_min').value
        self.t1_marker_val_min = self.get_parameter('t1_marker_val_min').value
        self.t1_marker_min_area = self.get_parameter('t1_marker_min_area').value
        
        self.landing_pad_h_white_min = self.get_parameter('landing_pad_h_white_min').value
        self.landing_pad_h_blue_hue_min = self.get_parameter('landing_pad_h_blue_hue_min').value
        self.landing_pad_h_blue_hue_max = self.get_parameter('landing_pad_h_blue_hue_max').value
        self.landing_pad_h_blue_sat_min = self.get_parameter('landing_pad_h_blue_sat_min').value
        self.landing_pad_h_min_area = self.get_parameter('landing_pad_h_min_area').value
        
        self._dir_marker_hue_min = self.get_parameter('direction_marker_hue_min').value
        self._dir_marker_hue_max = self.get_parameter('direction_marker_hue_max').value
        self._dir_marker_sat_min = self.get_parameter('direction_marker_sat_min').value
        self._dir_marker_val_min = self.get_parameter('direction_marker_val_min').value
        self._dir_marker_min_area = self.get_parameter('direction_marker_min_area').value
        
        self.qr_below_bottom_frac = self.get_parameter('qr_below_zone_bottom_fraction').value
        self.qr_below_center_width = self.get_parameter('qr_below_zone_center_width').value
        
        self.camera_qos_reliable = self.get_parameter('camera_qos_reliable').value
        self.pose_qos_reliable = self.get_parameter('pose_qos_reliable').value
        self.use_adaptive_threshold = self.get_parameter('use_adaptive_threshold').value
        
        self.publish_debug_image = self.get_parameter('publish_debug_image').value
        self.pose_topic = self.get_parameter('pose_topic').value
        self.pose_yaw_enu = self.get_parameter('pose_yaw_enu').value

        # Performance: rate limiting and QR skip
        _proc_rate = self.get_parameter('processing_rate').value
        self._min_process_interval = 1.0 / max(1.0, _proc_rate) if _proc_rate > 0 else 0.0
        self._last_process_time = 0.0
        self._skip_qr_detection = self.get_parameter('skip_qr_detection').value
        
        # Yaw from pose (for compass: 0 = North, matches cancha/sim)
        self.current_yaw = None
        # Sticky H-pad suppression: once H is detected, suppress line detection
        # for this many remaining frames (handles intermittent H detection failures).
        self._h_suppress_remaining = 0
        self._img_frame_count = 0
        _H_SUPPRESS_FRAMES = 30  # ~2 s at 15 Hz
        self._H_SUPPRESS_FRAMES = _H_SUPPRESS_FRAMES
        # Last navigation state (from navigation_node) for debug overlay
        self.last_nav_state = ""
        # Current mission/target from navigation_node (e.g. "M1", "M2")
        self.last_nav_mission = ""
        # Mission status (from mission_manager_node) for debug overlay
        self.last_mission_state = ""
        self.last_mission_mode = ""
        self.last_mission_alt = ""
        # Target cardinal direction (from navigation_node) for debug overlay
        self.last_nav_direction = ""
        # Gate obstacle state (from obstacle_detector -> navigation_node)
        self.last_gate_state = ""  # e.g. "approaching:yellow", "passing:red", "none:"
        # Mission scores (from mission_manager_node)
        self.last_scores = None  # dict parsed from JSON
        # Line control debug (from navigation_node)
        self.last_line_debug = {}  # parsed key=value pairs
        # VLM Race Advisor state (from vlm_race_advisor_node)
        self._vlm_gate_mode = ""
        self._vlm_reasoning = ""
        self._vlm_busy = None
        self._vlm_steering = ""
        self._vlm_last_update = 0.0
        
        # State for line detection smoothing
        self.line_center_history = []
        self.LINE_CENTER_HISTORY_MAX = 9
        self.last_valid_offset = 0.0
        self._consecutive_no_detection = 0
        self._detection_source = 'none'
        self._last_line_center_x = None
        self._last_street_threshold = 0.0
        self._diag_frame_count = 0
        self._diag_save_interval = 300
        self._line_angle = 0.0
        self._line_angle_history = []
        self._LINE_ANGLE_HISTORY_MAX = 9
        self._prev_poly = None
        self._poly_lost_frames = 0
        
        # Stale offset detection: reset when locked on wrong feature
        self._stale_offset_value = None
        self._stale_offset_start = None
        self._STALE_OFFSET_THRESH = 0.05
        self._STALE_OFFSET_TIMEOUT = 3.0
        # Exclusion zone after stale reset
        self._stale_exclusion_cx = None
        self._stale_exclusion_start = None
        self._STALE_EXCLUSION_RADIUS_FRAC = 0.15
        self._STALE_EXCLUSION_SEC = 3.0
        
        # Dashed-line persistence: bridge gaps between dashes
        self._last_detection_time = None
        self._DASH_PERSIST_SEC = 0.4
        self._last_valid_center_smooth = None
        # Pure pursuit: row points from last valid detection for fitLine
        self._last_row_centers = []
        
        # Bridge
        self.bridge = CvBridge()
        
        cam_reliability = QoSReliabilityPolicy.RELIABLE if self.camera_qos_reliable else QoSReliabilityPolicy.BEST_EFFORT
        qos_camera = QoSProfile(
            reliability=cam_reliability,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1
        )
        
        pose_reliability = QoSReliabilityPolicy.RELIABLE if self.pose_qos_reliable else QoSReliabilityPolicy.BEST_EFFORT
        qos_pose = QoSProfile(
            reliability=pose_reliability,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1
        )
        
        # Subscribers
        camera_topic = self.get_parameter('camera_topic').value
        self.image_sub = self.create_subscription(
            Image,
            camera_topic,
            self.image_callback,
            qos_camera
        )
        self.pose_sub = self.create_subscription(
            PoseStamped,
            self.pose_topic,
            self._pose_callback,
            qos_pose
        )
        self.nav_state_sub = self.create_subscription(
            String,
            '/vlm/navigation/state',
            self._nav_state_callback,
            10
        )
        self.nav_mission_sub = self.create_subscription(
            String,
            '/vlm/navigation/mission',
            self._nav_mission_callback,
            10
        )
        self.score_sub = self.create_subscription(
            String,
            '/vlm/score',
            self._score_callback,
            10
        )
        self.mission_status_sub = self.create_subscription(
            String,
            '/vlm/mission_status',
            self._mission_status_callback,
            10
        )
        self.mission_cmd_sub = self.create_subscription(
            String,
            '/vlm/mission_command',
            self._mission_command_callback,
            10
        )
        self.nav_direction_sub = self.create_subscription(
            String,
            '/vlm/navigation/direction',
            self._nav_direction_callback,
            10
        )
        qos_gate = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5
        )
        self.gate_state_sub = self.create_subscription(
            String,
            '/vlm/gate_state',
            self._gate_state_callback,
            qos_gate
        )
        self.line_debug_sub = self.create_subscription(
            String,
            '/vlm/navigation/line_debug',
            self._line_debug_callback,
            10
        )
        self.create_subscription(
            String, '/vlm/vlm/race/gate_mode',
            self._vlm_gate_mode_cb, 10)
        self.create_subscription(
            String, '/vlm/vlm/race/reasoning',
            self._vlm_reasoning_cb, 10)
        self.create_subscription(
            Bool, '/vlm/vlm/race/busy',
            self._vlm_busy_cb, 10)
        self.create_subscription(
            String, '/vlm/vlm/race/steering',
            self._vlm_steering_cb, 10)
        
        # New: VLM Indoor subscriptions
        self.create_subscription(
            Bool, '/vlm/vlm/indoor/busy',
            self._vlm_indoor_busy_cb, 10
        )
        self.create_subscription(
            String, '/vlm/vlm/indoor/reasoning',
            self._vlm_indoor_reasoning_cb, 10
        )
        
        # Publishers
        self.line_detected_pub = self.create_publisher(Bool, '/vlm/vision/line_detected', 10)
        self.line_offset_pub = self.create_publisher(Float64, '/vlm/vision/line_offset', 10)
        self.line_angle_pub = self.create_publisher(Float64, '/vlm/vision/line_angle', 10)
        self.t1_marker_detected_pub = self.create_publisher(Bool, '/vlm/vision/t1_marker_detected', 10)
        self.t1_marker_center_pub = self.create_publisher(Point, '/vlm/vision/t1_marker_center', 10)
        self.t1_marker_offset_pub = self.create_publisher(Float64, '/vlm/vision/t1_marker_offset', 10)
        self.t1_marker_offset_y_pub = self.create_publisher(Float64, '/vlm/vision/t1_marker_offset_y', 10)
        # T1 from down camera (challenge 2: centering and landing on moving delivery marker)
        self.t1_marker_down_detected_pub = self.create_publisher(Bool, '/vlm/vision/t1_marker_down_detected', 10)
        self.t1_marker_down_center_pub = self.create_publisher(Point, '/vlm/vision/t1_marker_down_center', 10)
        self.t1_marker_down_offset_pub = self.create_publisher(Float64, '/vlm/vision/t1_marker_down_offset', 10)
        self.landing_pad_h_detected_pub = self.create_publisher(Bool, '/vlm/vision/landing_pad_h_detected', 10)
        self.landing_pad_h_center_pub = self.create_publisher(Point, '/vlm/vision/landing_pad_h_center', 10)
        self.landing_pad_h_offset_pub = self.create_publisher(Float64, '/vlm/vision/landing_pad_h_offset', 10)
        self.dir_marker_detected_pub = self.create_publisher(
            Bool, '/vlm/vision/direction_marker_detected', 10)
        self.dir_marker_angle_pub = self.create_publisher(
            Float64, '/vlm/vision/direction_marker_angle', 10)
        self.qr_data_pub = self.create_publisher(String, '/vlm/vision/qr_data', 10)
        self.qr_below_camera_pub = self.create_publisher(Bool, '/vlm/vision/qr_below_camera', 10)
        self.qr_below_data_pub = self.create_publisher(String, '/vlm/vision/qr_below_data', 10)
        self.qr_below_offset_pub = self.create_publisher(Point, '/vlm/vision/qr_below_offset', 10)
        
        if self.publish_debug_image:
            self.debug_image_pub = self.create_publisher(Image, '/vlm/vision/debug_image', 10)
            _log.info(
                'Vision Detector Node started. Debug image: /vlm/vision/debug_image '
                '(view with: rqt_image_view or ros2 run rqt_image_view rqt_image_view)'
            )
        else:
            _log.info('Vision Detector Node started. Debug image disabled (publish_debug_image=false).')
        _log.info(f'VERSION={_VISION_VERSION} adaptive={self.use_adaptive_threshold} topic={camera_topic}')
        _log.info(f'Subscribed to {camera_topic}')
        camera_down_topic = (self.get_parameter('camera_down_topic').value or '').strip()
        if camera_down_topic:
            self.image_down_sub = self.create_subscription(
                Image,
                camera_down_topic,
                self._image_callback_down,
                qos_camera
            )
            _log.info(f'Subscribed to down camera: {camera_down_topic}')
    
    def _pose_callback(self, msg: PoseStamped):
        """Store yaw from pose for compass (cancha/sim frame: 0 = North)."""
        q = msg.pose.orientation
        w, x, y, z = getattr(q, 'w', 1), getattr(q, 'x', 0), getattr(q, 'y', 0), getattr(q, 'z', 0)
        if not all(math.isfinite(v) for v in (w, x, y, z)):
            return
        siny_cosp = 2 * (w * z + x * y)
        cosy_cosp = 1 - 2 * (y * y + z * z)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        if not math.isfinite(yaw):
            return
        if self.pose_yaw_enu:
            # ENU: 0=East, pi/2=North -> convert to compass 0=North
            yaw = yaw - math.pi / 2
        self.current_yaw = yaw
    
    def _nav_state_callback(self, msg: String):
        """Store last navigation state for debug overlay. Clear line history on state change to avoid stale data."""
        if msg.data and msg.data != self.last_nav_state:
            if self.last_nav_state in ('TURNING_AT_CROSSROAD', 'CENTERING_ON_CROSSROAD', 'MOVING_FORWARD'):
                self.line_center_history.clear()
                self._last_line_center_x = None
            self.last_nav_state = msg.data

    def _nav_mission_callback(self, msg: String):
        """Store current mission/target number (e.g. 'M1') for debug overlay."""
        if msg.data:
            self.last_nav_mission = msg.data

    def _score_callback(self, msg: String):
        try:
            self.last_scores = json.loads(msg.data)
        except (json.JSONDecodeError, TypeError):
            pass

    def _mission_command_callback(self, msg: String):
        if 'NAVIGATE' in msg.data:
            self.line_center_history.clear()
            self._line_angle_history.clear()
            self._last_line_center_x = None
            self._prev_poly = None
            self._poly_lost_frames = 0
            self._detection_source = 'none'
            self._line_angle = 0.0
            self._last_detection_time = None
            self._last_valid_center_smooth = None
            self._last_row_centers.clear()

    def _mission_status_callback(self, msg: String):
        """Parse mission status: 'STATE:XXX|MODE:YYY|ALT:Z.ZZ'"""
        try:
            parts = msg.data.split('|')
            for part in parts:
                if part.startswith('STATE:'):
                    self.last_mission_state = part[6:]
                elif part.startswith('MODE:'):
                    self.last_mission_mode = part[5:]
                elif part.startswith('ALT:'):
                    self.last_mission_alt = part[4:]
        except (AttributeError, ValueError):
            pass

    def _nav_direction_callback(self, msg: String):
        self.last_nav_direction = (msg.data or "").strip()

    def _gate_state_callback(self, msg: String):
        self.last_gate_state = (msg.data or "").strip()

    def _line_debug_callback(self, msg: String):
        """Parse 'key=val|key=val|...' line debug from navigation_node."""
        try:
            self.last_line_debug = {}
            for part in msg.data.split('|'):
                k, v = part.split('=', 1)
                self.last_line_debug[k] = v
        except (AttributeError, ValueError):
            pass

    def _vlm_gate_mode_cb(self, msg: String):
        self._vlm_gate_mode = (msg.data or "").strip()
        self._vlm_last_update = self.get_clock().now().nanoseconds / 1e9

    def _vlm_reasoning_cb(self, msg: String):
        self._vlm_reasoning = (msg.data or "").strip()
        self._vlm_last_update = self.get_clock().now().nanoseconds / 1e9

    def _vlm_busy_cb(self, msg: Bool):
        self._vlm_busy = msg.data

    def _vlm_indoor_busy_cb(self, msg: Bool):
        self._vlm_indoor_busy = msg.data

    def _vlm_indoor_reasoning_cb(self, msg: String):
        self._vlm_reasoning = (msg.data or "").strip()
        self._vlm_last_update = self.get_clock().now().nanoseconds / 1e9

    def _vlm_steering_cb(self, msg: String):
        try:
            import json as _json
            d = _json.loads(msg.data)
            sit = d.get('situation', '')
            yaw = d.get('yaw_correction', 0)
            lat = d.get('lateral_correction', 0)
            self._vlm_steering = f"{sit} y:{yaw:+.1f} l:{lat:+.1f}"
        except Exception:
            self._vlm_steering = (msg.data or "")[:40]

    def _draw_compass(self, debug_view, w, h):
        """Draw cardinal directions (N/S/E/W) on debug image with target direction highlighted."""
        target_dir = self.last_nav_direction.upper() if self.last_nav_direction else ""
        if self.current_yaw is None:
            dir_text = f" -> {target_dir}" if target_dir else ""
            cv2.putText(debug_view, f"N/S/E/W (no pose){dir_text}", (10, 28),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, (180, 180, 180), 1)
            return
        cx, cy = 58, 58
        r = 42
        cv2.circle(debug_view, (cx, cy), r, (80, 80, 80), 2)
        title = f"Heading: {target_dir}" if target_dir else "Compass"
        title_color = (0, 255, 255) if target_dir else (200, 200, 200)
        cv2.putText(debug_view, title, (cx - 30, cy - r - 6),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, title_color, 1)
        cardinals = [('N', 0), ('E', math.pi / 2), ('S', math.pi), ('W', -math.pi / 2)]
        for label, world_angle in cardinals:
            img_angle = -self.current_yaw + world_angle
            px = int(cx + r * math.sin(img_angle))
            py = int(cy - r * math.cos(img_angle))
            is_target = (label == target_dir)
            if is_target:
                color = (0, 255, 255)
                font_scale = 0.8
                thickness = 2
                # Arrow from center to target direction
                arrow_r = int(r * 0.7)
                ax = int(cx + arrow_r * math.sin(img_angle))
                ay = int(cy - arrow_r * math.cos(img_angle))
                cv2.arrowedLine(debug_view, (cx, cy), (ax, ay), (0, 255, 255), 2, tipLength=0.3)
            elif label == 'N':
                color = (0, 200, 0)
                font_scale = 0.6
                thickness = 2
            else:
                color = (160, 160, 160)
                font_scale = 0.55
                thickness = 1
            cv2.putText(debug_view, label, (px - 6, py + 5),
                        cv2.FONT_HERSHEY_SIMPLEX, font_scale, color, thickness)
        # Drone forward indicator (small dot at top of circle = body forward)
        cv2.circle(debug_view, (cx, cy - r - 3), 4, (255, 255, 255), -1)
    
    def _draw_score_panel(self, debug_view, img_w, img_h):
        """Draw mission scoring panel on the left side, below mission state."""
        if self.last_scores is None:
            return
        s = self.last_scores
        font = cv2.FONT_HERSHEY_SIMPLEX
        fs = 0.42
        th = 1
        pad = 5
        line_h = 16

        is_race = 'race_time' in s or 'total_gates' in s
        lines_text = []

        if is_race:
            race_t = s.get('race_time', 0)
            gates = s.get('gates', 0)
            total_g = s.get('total_gates', 0)
            lines_text.append((f'TIME: {race_t}s', (180, 220, 180)))
            lines_text.append((f'GATES: {gates}/{total_g}', (0, 255, 0) if gates > 0 else (180, 180, 180)))
            lines_text.append((f'RECORD: {s.get("total", "---")}', (0, 255, 255)))
        else:
            labels = [
                ('NAV',      'navigation'),
                ('GATES',    'gates'),
                ('DELIVERY', 'delivery'),
                ('TOWER',    'tower_qr'),
                ('BLDG',     'building_qr'),
                ('LANDING',  'landing'),
            ]
            total = s.get('total', 0)
            for display, key in labels:
                val = s.get(key, 0)
                if val != 0:
                    sign = '+' if val > 0 else ''
                    lines_text.append((f'{display}: {sign}{val}', (180, 220, 180) if val > 0 else (180, 180, 255)))
            lines_text.append((f'TOTAL: {total}', (0, 255, 255)))

        n = len(lines_text)
        box_w = 160
        box_h = n * line_h + 2 * pad + line_h
        x0 = 10
        y0 = 200

        overlay = debug_view.copy()
        cv2.rectangle(overlay, (x0, y0), (x0 + box_w, y0 + box_h), (30, 30, 30), -1)
        cv2.rectangle(overlay, (x0, y0), (x0 + box_w, y0 + box_h), (0, 200, 200), 1)
        cv2.addWeighted(overlay, 0.85, debug_view, 0.15, 0, debug_view)

        cv2.putText(debug_view, 'SCORE', (x0 + pad, y0 + pad + 12), font, 0.5, (0, 255, 255), 1)
        for i, (txt, color) in enumerate(lines_text):
            y = y0 + pad + line_h + (i + 1) * line_h - 2
            cv2.putText(debug_view, txt, (x0 + pad, y), font, fs, color, th)

    def _draw_line_diag(self, debug_view, img_w, img_h, line_detected, line_offset):
        """Draw line-following diagnostic HUD at bottom-left of debug image."""
        font = cv2.FONT_HERSHEY_SIMPLEX
        fs = 0.5
        th = 1
        pad = 6
        lh = 18
        if line_detected:
            src = getattr(self, '_detection_source', 'line')
            det_str = src.upper()
            det_color = (0, 255, 0) if src in ('line', 'hls') else (0, 200, 255)
        else:
            det_str = "NO"
            det_color = (0, 0, 255)
        lines = [
            f"Det: {det_str}  Off: {line_offset:+.3f}",
        ]
        box_w = 240
        box_h = len(lines) * lh + 2 * pad + 12
        x0 = 10
        y0 = img_h - box_h - 4
        overlay = debug_view.copy()
        cv2.rectangle(overlay, (x0, y0), (x0 + box_w, y0 + box_h), (30, 30, 30), -1)
        cv2.rectangle(overlay, (x0, y0), (x0 + box_w, y0 + box_h), det_color, 1)
        cv2.addWeighted(overlay, 0.8, debug_view, 0.2, 0, debug_view)
        for i, s in enumerate(lines):
            y = y0 + pad + (i + 1) * lh - 3
            cv2.putText(debug_view, s, (x0 + pad, y), font, fs, det_color, th)
        bar_w = box_w - 2 * pad
        bar_y = y0 + box_h - 8
        bar_cx = x0 + pad + bar_w // 2
        bar_x = int(bar_cx + line_offset * (bar_w // 2))
        bar_x = max(x0 + pad, min(x0 + pad + bar_w, bar_x))
        cv2.line(debug_view, (bar_cx, bar_y), (bar_cx, bar_y + 6), (255, 255, 255), 1)
        cv2.circle(debug_view, (bar_x, bar_y + 3), 4, det_color, -1)

    def _draw_nav_state(self, debug_view, img_w, img_h):
        """Draw navigation state panel (from navigation_node) on debug image."""
        state_str = self.last_nav_state if self.last_nav_state else "---"
        x0, y0 = 10, 112
        pad = 6
        font = cv2.FONT_HERSHEY_SIMPLEX
        font_scale = 0.55
        thickness = 1
        (tw, th), _ = cv2.getTextSize(f"State: {state_str}", font, font_scale, thickness)
        box_w = max(tw + 2 * pad, 180)
        box_h = th + 2 * pad
        overlay = debug_view.copy()
        cv2.rectangle(overlay, (x0, y0), (x0 + box_w, y0 + box_h), (40, 40, 40), -1)
        cv2.rectangle(overlay, (x0, y0), (x0 + box_w, y0 + box_h), (200, 200, 0), 1)
        cv2.addWeighted(overlay, 0.85, debug_view, 0.15, 0, debug_view)
        cv2.putText(debug_view, f"State: {state_str}", (x0 + pad, y0 + pad + th),
                    font, font_scale, (200, 255, 200), thickness)
    
    def _draw_mission_state(self, debug_view, img_w, img_h):
        """Draw mission manager state panel on debug image."""
        mission = self.last_mission_state or "---"
        mode = self.last_mission_mode or "---"
        alt_str = self.last_mission_alt or "?"

        # Friendly mission label (supports both vlm_mission and vlm_race states)
        mission_labels = {
            'IDLE': 'IDLE',
            'WAITING_FOR_FCU': 'Connecting...',
            'WAITING_FOR_POSITION_OK': 'Waiting pos...',
            'EKF_STABILIZATION': 'EKF stabilizing',
            'EKF_STABILIZING': 'EKF stabilizing',
            'ARMING': 'Arming',
            'WAITING_FOR_ARM_STABILITY': 'Arm stability',
            'TAKEOFF': 'Takeoff',
            'WAITING_FOR_ALTITUDE': 'Climbing',
            'STREAMING_FOR_OFFBOARD': 'Streaming SP',
            'SWITCHING_TO_OFFBOARD': 'OFFBOARD switch',
            'FLYING_TO_CROSSROAD': 'Mission: NAV',
            'DECIDING_DIRECTION': 'Mission: QR',
            'PASSING_CHALLENGE': 'Mission: GATE',
            'RETURN_TO_H': 'RTH',
            'CENTERING_ON_H': 'RTH: Centering',
            'LANDING': 'LANDING',
            'CENTERING_ON_T1': 'M1: Centering T1',
            'HOVERING_OVER_T1': 'M1: Hover Release',
            'LANDING_T1': 'M1: Landing T1',
            'RELEASING_PACKAGE': 'M1: Releasing',
            'RESUMING_AFTER_DELIVERY': 'M1: Resuming',
            'APPROACHING_TOWER': 'M2: Approaching',
            'INSPECTING_TOWER': 'M2: Tower Orbit',
            'APPROACHING_BUILDING': 'M3: Approaching',
            'SCANNING_BUILDING': 'M3: Building Orbit',
            'SAFETY_LAND': '!! EMERGENCY LAND',
            'SAFETY_RTL': '!! RETURN HOME',
            # VLM Race states
            'RACING': 'RACING',
            'RETURNING_TO_PAD': 'Return to Pad',
            'LANDED': 'LANDED',
            'ABORTED': '!! ABORTED',
        }
        label = mission_labels.get(mission, mission)
        is_safety = mission.startswith('SAFETY_')
        label_color = (0, 0, 255) if is_safety else (100, 255, 255)
        nav_mission = self.last_nav_mission or "---"

        x0, y0 = 10, 140
        pad = 6
        font = cv2.FONT_HERSHEY_SIMPLEX
        line_h = 18
        lines = [
            (f"Target: {nav_mission}  |  {label}", label_color),
            (f"PX4: {mode}  Alt: {alt_str}m", (180, 180, 180)),
        ]

        max_tw = 0
        for txt, _ in lines:
            (tw, _th), _ = cv2.getTextSize(txt, font, 0.5, 1)
            max_tw = max(max_tw, tw)
        box_w = max(max_tw + 2 * pad, 200)
        box_h = len(lines) * line_h + 2 * pad

        overlay = debug_view.copy()
        cv2.rectangle(overlay, (x0, y0), (x0 + box_w, y0 + box_h), (40, 30, 30), -1)
        cv2.rectangle(overlay, (x0, y0), (x0 + box_w, y0 + box_h), (100, 255, 255), 1)
        cv2.addWeighted(overlay, 0.85, debug_view, 0.15, 0, debug_view)

        for i, (txt, color) in enumerate(lines):
            y = y0 + pad + (i + 1) * line_h - 3
            cv2.putText(debug_view, txt, (x0 + pad, y), font, 0.48, color, 1)

    def _draw_gate_state(self, debug_view, img_w, img_h):
        """Draw gate obstacle avoidance state on debug image (top-right, below QR panel)."""
        gate_str = self.last_gate_state or "none:"
        parts = gate_str.split(':')
        phase = parts[0] if len(parts) > 0 else 'none'
        color_name = parts[1] if len(parts) > 1 else ''

        if phase == 'none':
            return

        phase_colors = {
            'approaching': (0, 200, 255),
            'passing': (0, 0, 255),
            'clearing': (0, 255, 0),
        }
        text_color = phase_colors.get(phase, (200, 200, 200))
        gate_label = f"GATE: {phase.upper()}"
        if color_name:
            gate_label += f" ({color_name})"

        font = cv2.FONT_HERSHEY_SIMPLEX
        fs, th = 0.65, 2
        (tw, text_h), _ = cv2.getTextSize(gate_label, font, fs, th)
        pad = 8
        box_w = tw + 2 * pad
        box_h = text_h + 2 * pad
        x0 = img_w - box_w - 10
        y0 = 120
        overlay = debug_view.copy()
        cv2.rectangle(overlay, (x0, y0), (x0 + box_w, y0 + box_h), (30, 30, 30), -1)
        cv2.rectangle(overlay, (x0, y0), (x0 + box_w, y0 + box_h), text_color, 2)
        cv2.addWeighted(overlay, 0.85, debug_view, 0.15, 0, debug_view)
        cv2.putText(debug_view, gate_label, (x0 + pad, y0 + pad + text_h),
                    font, fs, text_color, th)

    def _draw_vlm_status(self, debug_view, img_w, img_h):
        """Draw VLM Advisor status panel on the debug image (right side)."""
        busy_race = getattr(self, '_vlm_busy', False)
        busy_indoor = getattr(self, '_vlm_indoor_busy', False)
        
        # If both are None or False, we might skip, but we'll show if we have any data
        is_busy = busy_race or busy_indoor
        
        # We also check if we've ever received an update
        if not hasattr(self, '_vlm_last_update'):
            return

        font = cv2.FONT_HERSHEY_SIMPLEX
        pad = 6
        fs = 0.38
        line_h = 16

        lines = []
        busy_str = "BUSY" if is_busy else "idle"
        busy_col = (0, 200, 255) if is_busy else (120, 200, 120)
        
        # Label depends on which one is active
        label = "VLM (Indoor)" if busy_indoor else "VLM (Race)"
        lines.append((f"{label}: {busy_str}", busy_col))

        if getattr(self, '_vlm_gate_mode', None):
            mode_col = (255, 120, 255)
            lines.append((f"Gate: {self._vlm_gate_mode}", mode_col))

        steering = getattr(self, '_vlm_steering', None)
        if steering:
            lines.append((f"Steer: {steering[:35]}", (80, 220, 255)))

        reasoning = getattr(self, '_vlm_reasoning', "")
        if reasoning:
            reason_short = reasoning[:50]
            if len(reasoning) > 50:
                reason_short += "..."
            lines.append((reason_short, (210, 210, 210)))
        else:
            lines.append(("(waiting for VLM...)", (128, 128, 128)))

        box_w = 260
        box_h = len(lines) * line_h + 2 * pad
        x0 = img_w - box_w - 10
        y0 = 160
        overlay = debug_view.copy()
        cv2.rectangle(overlay, (x0, y0), (x0 + box_w, y0 + box_h),
                      (20, 20, 40), -1)
        cv2.rectangle(overlay, (x0, y0), (x0 + box_w, y0 + box_h),
                      (180, 100, 255), 1)
        cv2.addWeighted(overlay, 0.85, debug_view, 0.15, 0, debug_view)
        for i, (txt, col) in enumerate(lines):
            cv2.putText(debug_view, txt, (x0 + pad, y0 + pad + (i + 1) * line_h - 3),
                        font, fs, col, 1)

    def _draw_qr_debug_panel(self, debug_view, img_w, img_h, qr_data, qr_below_camera, barcodes):
        """Draw QR reading panel on debug image: current QR data and all decoded QRs."""
        # Panel top-right: "QR (nav): DATA" or "QR (nav): ---"
        pad = 8
        font = cv2.FONT_HERSHEY_SIMPLEX
        font_scale = 0.5
        thickness = 1
        line_h = 20
        lines = []
        lines.append("QR (nav): " + (qr_data if qr_data else "---"))
        if qr_data and "," in qr_data:
            parts = qr_data.split(",")
            if len(parts) >= 5:
                lines.append(f"  T1:{parts[0]} T2:{parts[1]} T3:{parts[2]} T4:{parts[3]} Tgt:{parts[4]}")
        # All QRs in frame (raw read)
        if barcodes:
            lines.append("Decoded: " + str(len(barcodes)))
            for i, b in enumerate(barcodes[:3]):
                raw = b.data.decode("utf-8", errors="replace")
                below = " [below]" if self._qr_is_below_camera(
                    b.rect.left + b.rect.width // 2, b.rect.top + b.rect.height // 2, img_w, img_h) else ""
                lines.append(f"  #{i+1}: {raw}{below}")
        else:
            lines.append("Decoded: 0")
        # Measure and draw background
        max_w = 0
        for s in lines:
            (tw, _), _ = cv2.getTextSize(s, font, font_scale, thickness)
            max_w = max(max_w, tw)
        box_w = max_w + 2 * pad
        box_h = len(lines) * line_h + 2 * pad
        x0 = max(0, img_w - box_w - 10)
        y0 = 10
        overlay = debug_view.copy()
        cv2.rectangle(overlay, (x0, y0), (x0 + box_w, y0 + box_h), (40, 40, 40), -1)
        cv2.rectangle(overlay, (x0, y0), (x0 + box_w, y0 + box_h), (0, 255, 255), 1)
        cv2.addWeighted(overlay, 0.85, debug_view, 0.15, 0, debug_view)
        color_txt = (0, 255, 0) if qr_below_camera else (180, 180, 180)
        for i, s in enumerate(lines):
            y = y0 + pad + (i + 1) * line_h - 5
            cv2.putText(debug_view, s, (x0 + pad, y), font, font_scale, color_txt, thickness)
    
    def _draw_line_control_debug(self, debug_view, img_w, img_h):
        """Draw the line-following control chain debug panel (data from navigation_node)."""
        d = self.last_line_debug
        if not d:
            return
        pad = 6
        font = cv2.FONT_HERSHEY_SIMPLEX
        fs = 0.42
        th = 1
        line_h = 16

        raw = float(d.get('raw', 0))
        smooth = float(d.get('smooth', 0))
        p_val = float(d.get('P', 0))
        d_val = float(d.get('D', 0))
        yaw_val = float(d.get('yaw', 0))
        lat_val = float(d.get('lat', 0))
        fwd_val = float(d.get('fwd', 0))
        det = d.get('det', '0') == '1'
        gate = d.get('gate', '0') == '1'

        lines_data = [
            ('LINE CTRL DEBUG', (0, 255, 255)),
            (f'Raw off: {raw:+.4f}', (200, 200, 200)),
            (f'Smooth:  {smooth:+.4f}  (diff={raw - smooth:+.4f})', (200, 200, 200)),
            (f'P term:  {p_val:+.4f}', (100, 255, 100)),
            (f'D term:  {d_val:+.4f}', (255, 200, 100)),
            (f'Yaw cmd: {yaw_val:+.4f} rad/s', (255, 255, 100)),
            (f'Lat cmd: {lat_val:+.4f} m/s', (255, 150, 150)),
            (f'Fwd:     {fwd_val:.3f} m/s', (180, 180, 180)),
        ]
        if gate:
            lines_data.append(('** GATE ACTIVE **', (0, 0, 255)))

        max_tw = 0
        for txt, _ in lines_data:
            (tw, _), _ = cv2.getTextSize(txt, font, fs, th)
            max_tw = max(max_tw, tw)
        box_w = max_tw + 2 * pad
        box_h = len(lines_data) * line_h + 2 * pad + 40

        x0 = max(0, img_w - box_w - 10)
        y0 = img_h - box_h - 10

        overlay = debug_view.copy()
        cv2.rectangle(overlay, (x0, y0), (x0 + box_w, y0 + box_h), (30, 30, 30), -1)
        border_color = (0, 255, 0) if det else (0, 0, 255)
        cv2.rectangle(overlay, (x0, y0), (x0 + box_w, y0 + box_h), border_color, 1)
        cv2.addWeighted(overlay, 0.85, debug_view, 0.15, 0, debug_view)

        for i, (txt, color) in enumerate(lines_data):
            y = y0 + pad + (i + 1) * line_h
            cv2.putText(debug_view, txt, (x0 + pad, y), font, fs, color, th)

        bar_y = y0 + pad + (len(lines_data) + 1) * line_h
        bar_w = box_w - 2 * pad
        bar_cx = x0 + pad + bar_w // 2
        cv2.line(debug_view, (x0 + pad, bar_y), (x0 + pad + bar_w, bar_y), (80, 80, 80), 1)
        cv2.line(debug_view, (bar_cx, bar_y - 8), (bar_cx, bar_y + 8), (255, 255, 255), 1)

        raw_x = int(bar_cx + raw * (bar_w // 2))
        raw_x = max(x0 + pad, min(x0 + pad + bar_w, raw_x))
        cv2.circle(debug_view, (raw_x, bar_y), 5, (0, 100, 255), -1)

        smooth_x = int(bar_cx + smooth * (bar_w // 2))
        smooth_x = max(x0 + pad, min(x0 + pad + bar_w, smooth_x))
        cv2.circle(debug_view, (smooth_x, bar_y), 4, (0, 255, 0), -1)

        cv2.putText(debug_view, 'R', (raw_x - 4, bar_y - 10), font, 0.35, (0, 100, 255), 1)
        cv2.putText(debug_view, 'S', (smooth_x - 4, bar_y + 18), font, 0.35, (0, 255, 0), 1)

    def _detect_line_center_by_rows(self, binary, gray_roi=None, row_points_out=None,
                                     reference_x=None):
        """Detecta el centro X de la linea punteada escaneando por filas.
        Usa deteccion de runs contiguos para separar la linea real de artefactos
        (helices, sombra del dron) que aparecen en otras posiciones de la fila.
        gray_roi: RAW grayscale (pre-CLAHE) for shadow rejection checks, or None
          to skip shadow checks (when adaptive threshold is on, CLAHE breaks
          absolute brightness thresholds so shadow checks must be disabled).
        row_points_out: optional list to collect (cx, y, left, right, rejected) per detected row for debug.
        reference_x: if provided, prefer runs near this X instead of image center (tracking)."""
        h, w = binary.shape
        at_crossroad = self.last_nav_state in (
            'TURNING_AT_CROSSROAD', 'CENTERING_ON_CROSSROAD'
        )
        band_frac = self.line_center_band_frac if at_crossroad else self.line_nav_band_frac
        band_half = int(w * band_frac / 2)
        img_cx = w // 2
        ref_cx = reference_x if reference_x is not None else img_cx
        x_min = max(0, img_cx - band_half)
        x_max = min(w, img_cx + band_half)
        shadow_max = self.line_shadow_max_gray
        min_contrast = self.line_min_contrast
        xs = []
        rows_scanned = 0
        for y in range(h - 1, int(h * 0.3), -4):
            rows_scanned += 1
            row = binary[y, x_min:x_max]
            black_idx = np.where(row > 0)[0]
            if len(black_idx) < 3:
                continue

            gaps = np.diff(black_idx)
            split_at = np.where(gaps > 3)[0]
            runs = []
            start = 0
            for sp in split_at:
                left = int(black_idx[start]) + x_min
                right = int(black_idx[sp]) + x_min
                runs.append((left, right))
                start = sp + 1
            runs.append((int(black_idx[start]) + x_min, int(black_idx[-1]) + x_min))

            best_run = None
            best_dist = float('inf')
            for left_b, right_b in runs:
                sw = right_b - left_b
                if sw < self.line_min_width_px or sw > self.line_max_width_px:
                    continue
                if gray_roi is not None:
                    run_mean = float(np.mean(gray_roi[y, left_b:right_b + 1]))
                    if run_mean > shadow_max:
                        continue
                    # Local contrast: compare run darkness to surroundings.
                    # Real line = strong contrast vs white street;
                    # shadow = uniform darkness, low contrast.
                    margin = max(10, sw)
                    l_start = max(0, left_b - margin)
                    r_end = min(w, right_b + 1 + margin)
                    left_strip = gray_roi[y, l_start:left_b]
                    right_strip = gray_roi[y, right_b + 1:r_end]
                    surround_samples = []
                    if len(left_strip) > 2:
                        surround_samples.append(float(np.mean(left_strip)))
                    if len(right_strip) > 2:
                        surround_samples.append(float(np.mean(right_strip)))
                    if surround_samples:
                        surround_mean = sum(surround_samples) / len(surround_samples)
                        if surround_mean - run_mean < min_contrast:
                            continue
                rc = (left_b + right_b) * 0.5
                dist = abs(rc - ref_cx)
                if dist < best_dist:
                    best_dist = dist
                    best_run = (left_b, right_b)

            if best_run is None:
                if row_points_out is not None:
                    span_l = int(np.min(black_idx)) + x_min
                    span_r = int(np.max(black_idx)) + x_min
                    row_points_out.append(((span_l + span_r) // 2, y, span_l, span_r, True))
                continue

            left_b, right_b = best_run
            center_row = (float(left_b) + float(right_b)) * 0.5
            xs.append(center_row)
            if row_points_out is not None:
                row_points_out.append((int(center_row), y, left_b, right_b, False))

        if len(xs) < 5:
            return None

        if rows_scanned > 0:
            density = len(xs) / rows_scanned
            if density > self.line_max_row_density:
                if row_points_out is not None:
                    for i in range(len(row_points_out)):
                        pt = row_points_out[i]
                        if not pt[4]:
                            row_points_out[i] = (pt[0], pt[1], pt[2], pt[3], True)
                return None

        arr = np.array(xs)
        med = float(np.median(arr))
        mad = float(np.median(np.abs(arr - med)))
        threshold = max(3.0 * mad, 8.0)
        xs_clean = [x for x in xs if abs(x - med) <= threshold]
        if len(xs_clean) < 5:
            return None
        return float(np.median(xs_clean))
    
    def _detect_street_center(self, gray, edge_points_out=None, center_points_out=None):
        """Detect the center of the white street by finding the widest continuous white run.
        VLM arena: white streets on dark ground. Uses contiguous runs to avoid
        being thrown off by scattered white pixels or noise.
        edge_points_out: optional list to collect (left, right, y) per detected row for debug.
        center_points_out: optional list to collect (cx, y) per row for fitLine angle."""
        h, w = gray.shape
        at_crossroad = self.last_nav_state in (
            'TURNING_AT_CROSSROAD', 'CENTERING_ON_CROSSROAD'
        )
        band_frac = self.line_center_band_frac if at_crossroad else self.line_nav_band_frac
        band_half = int(w * band_frac / 2)
        cx = w // 2
        x_min = max(0, cx - band_half)
        x_max = min(w, cx + band_half)
        if self.use_adaptive_threshold:
            otsu_thresh, white_mask = cv2.threshold(
                gray, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
            self._last_street_threshold = otsu_thresh
        else:
            _, white_mask = cv2.threshold(
                gray, self.street_white_threshold, 255, cv2.THRESH_BINARY)
            self._last_street_threshold = self.street_white_threshold
        centers = []
        for y in range(h - 1, int(h * 0.3), -4):
            row = white_mask[y, x_min:x_max]
            white_cols = np.where(row > 0)[0]
            if len(white_cols) < 5:
                continue
            gaps = np.diff(white_cols)
            split_at = np.where(gaps > 3)[0]
            best_left = None
            best_right = None
            best_width = 0
            start = 0
            for sp in split_at:
                left = int(white_cols[start]) + x_min
                right = int(white_cols[sp]) + x_min
                rw = right - left
                if rw > best_width:
                    best_width = rw
                    best_left = left
                    best_right = right
                start = sp + 1
            left = int(white_cols[start]) + x_min
            right = int(white_cols[-1]) + x_min
            rw = right - left
            if rw > best_width:
                best_width = rw
                best_left = left
                best_right = right
            if best_left is not None and self.street_min_width_px <= best_width <= self.street_max_width_px:
                center_val = (best_left + best_right) / 2.0
                centers.append(center_val)
                if edge_points_out is not None:
                    edge_points_out.append((best_left, best_right, y))
                if center_points_out is not None:
                    center_points_out.append((int(center_val), y))
        if len(centers) < 5:
            return None
        return float(np.median(centers))
    
    def _detect_t1_marker(self, cv_image, debug_view=None):
        """Detecta el marcador T1 (cruz roja) en la imagen."""
        h, w = cv_image.shape[:2]
        hsv = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)
        
        # Máscara para rojo (dos rangos HSV)
        lower_red1 = np.array([self.t1_marker_hue_min, self.t1_marker_sat_min, self.t1_marker_val_min])
        upper_red1 = np.array([self.t1_marker_hue_max, 255, 255])
        mask1 = cv2.inRange(hsv, lower_red1, upper_red1)
        
        lower_red2 = np.array([170, self.t1_marker_sat_min, self.t1_marker_val_min])
        upper_red2 = np.array([180, 255, 255])
        mask2 = cv2.inRange(hsv, lower_red2, upper_red2)
        
        red_mask = cv2.bitwise_or(mask1, mask2)
        kernel = np.ones((5, 5), np.uint8)
        red_mask = cv2.morphologyEx(red_mask, cv2.MORPH_CLOSE, kernel)
        red_mask = cv2.morphologyEx(red_mask, cv2.MORPH_OPEN, kernel)
        
        contours, _ = cv2.findContours(red_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if len(contours) == 0:
            return None
        
        largest_contour = None
        largest_area = 0
        for contour in contours:
            area = cv2.contourArea(contour)
            if area > self.t1_marker_min_area and area > largest_area:
                largest_area = area
                largest_contour = contour
        
        if largest_contour is None:
            return None
        
        M = cv2.moments(largest_contour)
        if M["m00"] == 0:
            return None
        
        center_x = int(M["m10"] / M["m00"])
        center_y = int(M["m01"] / M["m00"])
        
        if debug_view is not None:
            cv2.drawContours(debug_view, [largest_contour], -1, (0, 255, 255), 2)
            cv2.circle(debug_view, (center_x, center_y), 10, (0, 255, 255), 2)
            cv2.line(debug_view, (center_x - 20, center_y), (center_x + 20, center_y), (0, 255, 255), 2)
            cv2.line(debug_view, (center_x, center_y - 20), (center_x, center_y + 20), (0, 255, 255), 2)
            cv2.putText(debug_view, "T1 Marker", (center_x - 40, center_y - 25),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 2)
        
        return (center_x, center_y)
    
    def _detect_landing_pad_h(self, cv_image, debug_view=None):
        """Detecta el marcador H del landing pad (letra H blanca sobre fondo azul)."""
        h, w = cv_image.shape[:2]
        hsv = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)
        
        # Detectar fondo azul
        lower_blue = np.array([self.landing_pad_h_blue_hue_min, self.landing_pad_h_blue_sat_min, 50])
        upper_blue = np.array([self.landing_pad_h_blue_hue_max, 255, 255])
        blue_mask = cv2.inRange(hsv, lower_blue, upper_blue)
        
        kernel = np.ones((7, 7), np.uint8)
        blue_mask = cv2.morphologyEx(blue_mask, cv2.MORPH_CLOSE, kernel)
        blue_mask = cv2.morphologyEx(blue_mask, cv2.MORPH_OPEN, kernel)
        
        blue_contours, _ = cv2.findContours(blue_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if len(blue_contours) == 0:
            return None
        
        largest_blue_contour = None
        largest_blue_area = 0
        for contour in blue_contours:
            area = cv2.contourArea(contour)
            if area > 1000 and area > largest_blue_area:
                largest_blue_area = area
                largest_blue_contour = contour
        
        if largest_blue_contour is None:
            return None
        
        blue_roi_mask = np.zeros((h, w), dtype=np.uint8)
        cv2.drawContours(blue_roi_mask, [largest_blue_contour], -1, 255, -1)
        
        gray = cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)
        _, white_mask = cv2.threshold(gray, self.landing_pad_h_white_min, 255, cv2.THRESH_BINARY)
        white_in_blue = cv2.bitwise_and(white_mask, blue_roi_mask)
        
        kernel_h = np.ones((3, 3), np.uint8)
        white_in_blue = cv2.morphologyEx(white_in_blue, cv2.MORPH_CLOSE, kernel_h)
        
        h_contours, _ = cv2.findContours(white_in_blue, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if len(h_contours) == 0:
            return None
        
        largest_h_contour = None
        largest_h_area = 0
        for contour in h_contours:
            area = cv2.contourArea(contour)
            if area > self.landing_pad_h_min_area and area > largest_h_area:
                largest_h_area = area
                largest_h_contour = contour
        
        if largest_h_contour is None:
            return None
        
        M = cv2.moments(largest_h_contour)
        if M["m00"] == 0:
            return None
        
        center_x = int(M["m10"] / M["m00"])
        center_y = int(M["m01"] / M["m00"])
        
        if debug_view is not None:
            cv2.drawContours(debug_view, [largest_blue_contour], -1, (255, 0, 0), 2)
            cv2.drawContours(debug_view, [largest_h_contour], -1, (255, 255, 255), 2)
            cv2.circle(debug_view, (center_x, center_y), 10, (255, 255, 0), 2)
            cv2.putText(debug_view, "Landing Pad H", (center_x - 50, center_y - 25),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 2)
        
        return (center_x, center_y)

    def _detect_direction_marker(self, cv_image, debug_view=None):
        """Detect green direction marker on the guide line near a gate.

        Returns the marker's orientation angle (radians, in image frame)
        if detected, or None otherwise.  The angle points from the shaft
        toward the arrowhead, indicating the gate approach direction.
        """
        h, w = cv_image.shape[:2]
        hsv = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)

        lower = np.array([self._dir_marker_hue_min,
                          self._dir_marker_sat_min,
                          self._dir_marker_val_min])
        upper = np.array([self._dir_marker_hue_max, 255, 255])
        mask = cv2.inRange(hsv, lower, upper)

        kernel = np.ones((3, 3), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)

        contours, _ = cv2.findContours(
            mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        best_cnt = None
        best_area = 0
        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area > self._dir_marker_min_area and area > best_area:
                best_area = area
                best_cnt = cnt

        if best_cnt is None:
            return None

        rect = cv2.minAreaRect(best_cnt)
        (cx, cy), (rw, rh), angle_deg = rect

        if rw < rh:
            marker_angle = math.radians(angle_deg + 90)
        else:
            marker_angle = math.radians(angle_deg)

        if debug_view is not None:
            box = cv2.boxPoints(rect)
            box = np.int0(box)
            cv2.drawContours(debug_view, [box], 0, (0, 255, 0), 2)
            cx_i, cy_i = int(cx), int(cy)
            end_x = int(cx + 30 * math.cos(marker_angle))
            end_y = int(cy + 30 * math.sin(marker_angle))
            cv2.arrowedLine(debug_view, (cx_i, cy_i),
                            (end_x, end_y), (0, 255, 0), 2)
            cv2.putText(debug_view, "DIR", (cx_i - 15, cy_i - 15),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

        return marker_angle

    def _qr_is_below_camera(self, cx_qr, cy_qr, img_w, img_h):
        """Verifica si el QR está en la zona 'below camera' (bottom-center)."""
        bottom_y_min = int(img_h * (1.0 - self.qr_below_bottom_frac))
        half_w = int(img_w * self.qr_below_center_width / 2)
        cx_center = img_w // 2
        return (cy_qr >= bottom_y_min and
                cx_qr >= (cx_center - half_w) and
                cx_qr <= (cx_center + half_w))
    
    def _sliding_window_center(self, mask, n_windows=10, margin=None,
                               min_pix=20, prev_poly=None):
        """Sliding-window search on a binary mask to find the street centerline.

        Returns (window_cx, window_cy, poly_coeffs) or (None, None, None).
        poly_coeffs: 2nd-order  x = a*y^2 + b*y + c  fitted through the
        window centres so the caller can evaluate offset and heading at any row.

        The algorithm naturally follows ONE branch at crossroads because each
        window searches near the previous window's centre."""
        roi_h, w = mask.shape
        if margin is None:
            margin = max(30, int(w * 0.12))

        col_sum = np.sum(mask[roi_h // 2:, :], axis=0)
        k = 15
        col_smooth = cv2.GaussianBlur(col_sum.reshape(1, -1).astype(np.float32),
                                      (k, 1), 0).flatten()
        if prev_poly is not None:
            base_x = int(np.clip(np.polyval(prev_poly, roi_h - 1), 0, w - 1))
        else:
            edge_margin = w // 5
            peak = int(np.argmax(col_smooth))
            if peak < edge_margin or peak > w - edge_margin:
                inner = col_smooth[edge_margin:w - edge_margin]
                base_x = int(np.argmax(inner)) + edge_margin
            else:
                base_x = peak

        win_h = roi_h // n_windows
        cx_list, cy_list = [], []
        current_x = base_x

        for win_idx in range(n_windows):
            y_lo = roi_h - (win_idx + 1) * win_h
            y_hi = roi_h - win_idx * win_h
            x_lo = max(0, current_x - margin)
            x_hi = min(w, current_x + margin)

            win = mask[y_lo:y_hi, x_lo:x_hi]
            good = np.where(win > 0)
            if len(good[1]) >= min_pix:
                new_cx = int(np.mean(good[1])) + x_lo
                current_x = new_cx
                cx_list.append(float(new_cx))
                cy_list.append(float((y_lo + y_hi) / 2.0))

        if len(cx_list) < 4:
            return None, None, None

        cx_arr = np.array(cx_list)
        cy_arr = np.array(cy_list)
        poly = np.polyfit(cy_arr, cx_arr, 2)
        return cx_arr, cy_arr, poly

    def _process_line_detection(self, cv_image, debug_view):
        """Street-edge-primary line detection.

        Key insight: the street edges (white-on-dark boundary) are CONTINUOUS
        and always visible, unlike the dashed center line. Centering between
        edges is geometrically stable and robust to shadows.

        Pipeline:
        1. Detect street edges (widest white run per row) — PRIMARY.
        2. Detect dashed center line (dark run on white) — SECONDARY/refinement.
        3. fitLine on the chosen center points for street angle.
        4. Offset = deviation of street center from image center.

        Returns (line_detected, line_offset, line_angle, binary)."""
        h, w = cv_image.shape[:2]
        roi_top = int(h * self.line_roi_top_frac)
        roi = cv_image[roi_top:h, :]
        roi_h = h - roi_top
        gray_raw = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        now = self.get_clock().now()

        gray = gray_raw.copy()
        if self.use_adaptive_threshold:
            clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
            gray = clahe.apply(gray)

        if self.line_blur_kernel >= 1:
            k = self.line_blur_kernel if self.line_blur_kernel % 2 == 1 else self.line_blur_kernel + 1
            gray = cv2.GaussianBlur(gray, (k, k), 0)

        if self.use_adaptive_threshold:
            binary = cv2.adaptiveThreshold(gray, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
                                           cv2.THRESH_BINARY_INV, 21, 10)
        else:
            _, binary = cv2.threshold(gray, self.line_black_threshold, 255, cv2.THRESH_BINARY_INV)

        if self.line_morph_closing >= 1:
            ks = self.line_morph_closing if self.line_morph_closing % 2 == 1 else self.line_morph_closing + 1
            kernel_sq = np.ones((ks, ks), np.uint8)
            binary = cv2.morphologyEx(binary, cv2.MORPH_CLOSE, kernel_sq)

        if self.line_dash_close_h > 1:
            kh = self.line_dash_close_h if self.line_dash_close_h % 2 == 1 else self.line_dash_close_h + 1
            kw = self.line_dash_close_w if self.line_dash_close_w % 2 == 1 else self.line_dash_close_w + 1
            dash_kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (kw, kh))
            binary = cv2.morphologyEx(binary, cv2.MORPH_CLOSE, dash_kernel)

        # When adaptive threshold is on:
        #   - CLAHE gray for street-edge detection (Otsu auto-threshold)
        #   - Shadow rejection disabled (adaptiveThreshold already rejects shadows;
        #     CLAHE shifts dark pixels upward, breaking absolute thresholds)
        #   - roi_not_white_street check disabled (CLAHE normalizes mean ~128)
        # When adaptive is off: raw gray for everything (original behavior).
        gray_for_street = gray if self.use_adaptive_threshold else gray_raw
        gray_for_shadow = None if self.use_adaptive_threshold else gray_raw

        roi_mean_raw = float(np.mean(gray_raw))
        roi_mean_gray = float(np.mean(gray_for_street))
        if self.use_adaptive_threshold:
            roi_not_white_street = False
        else:
            roi_not_white_street = roi_mean_gray < self.line_street_min_mean_gray

        line_row_points = []
        street_edge_points = []
        street_center_points = []

        # --- Street edge detection (PRIMARY) ---
        street_center_x = self._detect_street_center(
            gray_for_street, edge_points_out=street_edge_points,
            center_points_out=street_center_points
        ) if self.use_street_detection else None

        # --- Dashed center line detection (SECONDARY) ---
        line_center_x = self._detect_line_center_by_rows(
            binary, gray_roi=gray_for_shadow, row_points_out=line_row_points,
            reference_x=self._last_line_center_x
        )
        if roi_not_white_street and line_center_x is not None:
            line_center_x = None

        # Diagnostic logging (throttled) — critical for remote debugging
        self._diag_frame_count += 1
        if self._diag_frame_count % 60 == 1:
            n_binary_white = int(np.count_nonzero(binary))
            n_total = binary.shape[0] * binary.shape[1]
            _log.info(
                f'DIAG: raw_mean={roi_mean_raw:.0f} clahe_mean={roi_mean_gray:.0f} '
                f'street_thresh={self._last_street_threshold:.0f} '
                f'binary_pct={100.0*n_binary_white/max(n_total,1):.1f}% '
                f'street_edges={len(street_edge_points)} line_rows={len(line_row_points)} '
                f'street_cx={"None" if street_center_x is None else f"{street_center_x:.0f}"} '
                f'line_cx={"None" if line_center_x is None else f"{line_center_x:.0f}"} '
                f'adaptive={self.use_adaptive_threshold}'
            )
            if self._diag_frame_count <= 2 or self._diag_frame_count % self._diag_save_interval == 1:
                import os
                diag_dir = '/tmp/vlm_vision_diag'
                os.makedirs(diag_dir, exist_ok=True)
                cv2.imwrite(f'{diag_dir}/raw.png', gray_raw)
                cv2.imwrite(f'{diag_dir}/clahe.png', gray_for_street)
                cv2.imwrite(f'{diag_dir}/binary.png', binary)
                cv2.imwrite(f'{diag_dir}/roi_color.png', roi)
                _log.info(f'DIAG: saved frames to {diag_dir}/')

        # --- Priority: street edges (continuous) > dashed line (intermittent) ---
        if street_center_x is not None:
            best_center_x = street_center_x
            self._detection_source = 'street'
        elif line_center_x is not None:
            best_center_x = line_center_x
            self._detection_source = 'line'
        else:
            best_center_x = None
            self._detection_source = 'none'

        # --- Instantaneous detection (this frame) ---
        frame_detected = False
        center_smooth = None

        if best_center_x is not None:
            best_center_x = max(0.0, min(float(w), best_center_x))
            max_jump_px = w * 0.20
            if self.line_center_history:
                prev_median = float(np.median(self.line_center_history))
                if abs(best_center_x - prev_median) > max_jump_px:
                    best_center_x = None
                    self._detection_source = 'jump_rejected'

        if best_center_x is not None:
            self.line_center_history.append(best_center_x)
            if len(self.line_center_history) > self.LINE_CENTER_HISTORY_MAX:
                self.line_center_history.pop(0)
            center_smooth = float(np.median(self.line_center_history))
            self._last_line_center_x = center_smooth
            self._last_valid_center_smooth = center_smooth
            self._last_detection_time = now
            self._consecutive_no_detection = 0
            frame_detected = True
        else:
            self._consecutive_no_detection += 1

        # --- Dash persistence: bridge gaps between dashes ---
        line_detected = False
        line_offset = 0.0

        if frame_detected:
            line_detected = True
            line_offset = (center_smooth - (w / 2.0)) / (w / 2.0) if w > 0 else 0.0
            self.last_valid_offset = line_offset
        elif (self._last_detection_time is not None and
              self._last_valid_center_smooth is not None):
            gap_sec = (now - self._last_detection_time).nanoseconds / 1e9
            if gap_sec < self._DASH_PERSIST_SEC:
                line_detected = True
                center_smooth = self._last_valid_center_smooth
                line_offset = (center_smooth - (w / 2.0)) / (w / 2.0) if w > 0 else 0.0
                if self._detection_source == 'none':
                    self._detection_source = 'persist'

        if not line_detected:
            if self._consecutive_no_detection >= 20:
                self.line_center_history.clear()
                self._last_line_center_x = None
                self._last_valid_center_smooth = None
                self._last_detection_time = None
                self._line_angle_history.clear()
                self._last_row_centers.clear()
            line_offset = 0.0
            self._line_angle = 0.0

        # --- Geometric angle via fitLine ---
        # Prefer street edge centers (continuous, more points) over dashed line
        fit_source_pts = []
        if len(street_center_points) >= 8:
            fit_source_pts = street_center_points
        else:
            accepted_pts = [(cx, y) for (cx, y, _l, _r, rej) in line_row_points if not rej]
            if len(accepted_pts) >= 8:
                fit_source_pts = accepted_pts

        if len(fit_source_pts) >= 8:
            self._last_row_centers = fit_source_pts
        elif not line_detected:
            self._last_row_centers.clear()

        if line_detected and len(self._last_row_centers) >= 8:
            pts = np.array(self._last_row_centers, dtype=np.float32)
            vx_f, vy_f, x0_f, y0_f = cv2.fitLine(pts, cv2.DIST_L2, 0, 0.01, 0.01)
            vx_f = float(vx_f[0]); vy_f = float(vy_f[0])
            x0_f = float(x0_f[0]); y0_f = float(y0_f[0])

            if vy_f > 0:
                vx_f, vy_f = -vx_f, -vy_f
            raw_angle = max(-0.40, min(0.40, math.atan2(vx_f, -vy_f)))

            if (self._line_angle_history
                    and abs(raw_angle - self._line_angle_history[-1]) > 0.35
                    and raw_angle * self._line_angle_history[-1] < 0):
                raw_angle = self._line_angle_history[-1] * 0.9

            self._line_angle_history.append(raw_angle)
            if len(self._line_angle_history) > self._LINE_ANGLE_HISTORY_MAX:
                self._line_angle_history.pop(0)
            median_angle = float(np.median(self._line_angle_history))
            self._line_angle = 0.6 * median_angle + 0.4 * self._line_angle

        # --- Debug visualisation ---
        if debug_view is not None:
            img_cx = w // 2

            mask_overlay = np.zeros((roi_h, w, 3), dtype=np.uint8)
            mask_overlay[binary > 0] = (0, 0, 200)
            debug_view[roi_top:h, :] = cv2.addWeighted(
                debug_view[roi_top:h, :], 0.8, mask_overlay, 0.2, 0
            )

            rejected_count = 0
            accepted_count = 0
            if line_row_points:
                for row_pt in line_row_points:
                    cx_r, y_r, left_b, right_b, rejected = row_pt
                    ya = y_r + roi_top
                    if rejected:
                        rejected_count += 1
                        cv2.line(debug_view, (left_b, ya), (right_b, ya), (0, 0, 150), 1)
                        cv2.circle(debug_view, (cx_r, ya), 2, (0, 0, 255), -1)
                    else:
                        accepted_count += 1
                        cv2.line(debug_view, (left_b, ya), (right_b, ya), (0, 100, 0), 1)
                        cv2.circle(debug_view, (cx_r, ya), 2, (0, 255, 0), -1)

            # Draw street edge points
            if street_edge_points:
                for (sl, sr, y_s) in street_edge_points:
                    ya = y_s + roi_top
                    cv2.circle(debug_view, (sl, ya), 2, (255, 255, 0), -1)
                    cv2.circle(debug_view, (sr, ya), 2, (255, 0, 255), -1)

            # Draw fitted line from whichever source
            if line_detected and len(self._last_row_centers) >= 8:
                pts_d = np.array(self._last_row_centers, dtype=np.float32)
                vx_d, vy_d, x0_d, y0_d = cv2.fitLine(pts_d, cv2.DIST_L2, 0, 0.01, 0.01)
                vx_d = float(vx_d[0]); vy_d = float(vy_d[0])
                x0_d = float(x0_d[0]); y0_d = float(y0_d[0])
                if vy_d > 0:
                    vx_d, vy_d = -vx_d, -vy_d
                if abs(vy_d) > 1e-6:
                    t_top = (0 - y0_d) / vy_d
                    t_bot = (roi_h - y0_d) / vy_d
                    lx1 = int(x0_d + vx_d * t_top)
                    lx2 = int(x0_d + vx_d * t_bot)
                    fit_color = (0, 255, 255) if self._detection_source == 'street' else (255, 0, 255)
                    cv2.line(debug_view, (lx1, roi_top), (lx2, h), fit_color, 2)

            info_parts = [f'ang={self._line_angle:+.2f}', f'src={self._detection_source}']
            if self._detection_source == 'persist':
                info_parts.append('[PERSIST]')
            if line_row_points:
                total_scanned = accepted_count + rejected_count
                dens = accepted_count / max(1, total_scanned)
                dens_color = (0, 255, 0) if dens <= self.line_max_row_density else (0, 0, 255)
                info_parts.insert(0, f'Line:{accepted_count}/{total_scanned} d={dens:.0%}')
            else:
                dens_color = (0, 255, 255)
            if street_center_points:
                info_parts.insert(0, f'Edge:{len(street_center_points)}pts')
            cv2.putText(debug_view, ' '.join(info_parts),
                       (5, roi_top + 12), cv2.FONT_HERSHEY_SIMPLEX, 0.4, dens_color, 1)

            if line_detected and center_smooth is not None:
                cx_int = int(round(center_smooth))
                src_color = (0, 255, 255) if self._detection_source == 'street' else (
                    (255, 128, 0) if self._detection_source == 'line' else (180, 180, 0))

                cv2.line(debug_view, (cx_int, roi_top), (cx_int, h), src_color, 2)
                cv2.putText(debug_view, self._detection_source.upper(),
                           (cx_int + 5, roi_top + 15),
                           cv2.FONT_HERSHEY_SIMPLEX, 0.4, src_color, 1)

                off_label = f'off={line_offset:+.3f} ang={self._line_angle:+.2f}'
                arrow_y = roi_top + roi_h // 2
                arrow_color = (0, 255, 0) if abs(line_offset) < 0.08 else (
                    (0, 200, 255) if abs(line_offset) < 0.2 else (0, 0, 255)
                )
                cv2.putText(debug_view, off_label,
                           (5, arrow_y - 8),
                           cv2.FONT_HERSHEY_SIMPLEX, 0.4, arrow_color, 1)
            else:
                last_cx = int(round((w / 2.0) + (w / 2.0) * self.last_valid_offset))
                cv2.line(debug_view, (last_cx, roi_top), (last_cx, h), (180, 180, 180), 2)
                cv2.putText(debug_view, "No line/street", (last_cx - 40, roi_top - 5),
                           cv2.FONT_HERSHEY_SIMPLEX, 0.45, (100, 100, 100), 1)

        return line_detected, line_offset, self._line_angle, binary

    # ------------------------------------------------------------------
    # Solid-line detector v3: contour-based with thinness metric.
    #
    # Uses perimeter / sqrt(area) ("thinness") instead of minAreaRect
    # aspect ratio.  Thinness is robust to curves: a curved thin line
    # has high perimeter relative to its area regardless of bending,
    # while a compact shadow blob has low thinness.
    #
    # Also: longer persistence (1.5 s default), slower history decay
    # (60 frames), and morphological closing to bridge small gaps.
    # ------------------------------------------------------------------

    def _process_solid_line_detection(self, cv_image, debug_view):
        """Detect a thin solid dark line on uniform light ground.

        Returns (line_detected, line_offset, line_angle, binary) — same
        interface as ``_process_line_detection``."""

        h, w = cv_image.shape[:2]
        roi_top = int(h * self.line_roi_top_frac)
        roi = cv_image[roi_top:h, :]
        roi_h = h - roi_top
        now = self.get_clock().now()

        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)

        if self.line_blur_kernel >= 1:
            k = self.line_blur_kernel | 1
            gray = cv2.GaussianBlur(gray, (k, k), 0)

        _, binary = cv2.threshold(
            gray, self.line_black_threshold, 255, cv2.THRESH_BINARY_INV
        )

        if self._solid_dilate_px > 0:
            dk = self._solid_dilate_px | 1
            binary = cv2.dilate(
                binary, np.ones((dk, dk), np.uint8), iterations=1
            )

        # Morphological closing to bridge small gaps (e.g. near gates)
        close_k = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 9))
        binary = cv2.morphologyEx(binary, cv2.MORPH_CLOSE, close_k)

        # --- Contour analysis ---
        contours, _ = cv2.findContours(
            binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
        )

        max_short = float(self._solid_max_width_px)
        min_thinness = float(self._solid_min_thinness)
        min_area = float(self._solid_min_area)
        img_cx = w // 2

        # Always score relative to image center to avoid tracking bias.

        candidates = []
        rejected_rects = []

        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area < min_area:
                continue

            perim = cv2.arcLength(cnt, True)
            sqrt_area = math.sqrt(area) if area > 0 else 1.0
            thinness = perim / sqrt_area

            rect = cv2.minAreaRect(cnt)
            (cx_r, cy_r), (rw, rh), angle = rect
            short_side = min(rw, rh)
            long_side = max(rw, rh)

            if short_side > max_short:
                rejected_rects.append(rect)
                continue
            if thinness < min_thinness:
                rejected_rects.append(rect)
                continue
            if long_side < 30:
                rejected_rects.append(rect)
                continue

            dist_to_center = abs(cx_r - img_cx)
            score = long_side - dist_to_center * 0.25
            candidates.append((score, cnt, rect))

        # --- Exclusion zone: reject candidates near a previous stale pos ---
        excl_radius = w * self._STALE_EXCLUSION_RADIUS_FRAC
        in_exclusion = False
        if (self._stale_exclusion_cx is not None
                and self._stale_exclusion_start is not None):
            excl_elapsed = (now - self._stale_exclusion_start).nanoseconds / 1e9
            if excl_elapsed < self._STALE_EXCLUSION_SEC:
                in_exclusion = True
            else:
                self._stale_exclusion_cx = None
                self._stale_exclusion_start = None

        # Max distance from image center: reject shadow detections at edges.
        # At w*0.25 = ~160px, max detectable offset ≈ 0.50.
        max_center_dist = w * 0.25

        filtered_candidates = []
        for item in candidates:
            _, cnt_item, rect_item = item
            (cx_item, _), _, _ = rect_item
            if abs(cx_item - img_cx) > max_center_dist:
                rejected_rects.append(rect_item)
                continue
            if in_exclusion and abs(cx_item - self._stale_exclusion_cx) < excl_radius:
                rejected_rects.append(rect_item)
                continue
            filtered_candidates.append(item)

        # --- Select best candidate ---
        best_center_x = None
        best_contour = None
        best_rect = None

        if filtered_candidates:
            filtered_candidates.sort(key=lambda t: t[0], reverse=True)
            _, best_contour, best_rect = filtered_candidates[0]
            (cx_r, _), _, _ = best_rect
            best_center_x = float(cx_r)

        # --- Smoothing ---
        frame_detected = False
        center_smooth = None

        if best_center_x is not None:
            best_center_x = max(0.0, min(float(w), best_center_x))
            max_jump_px = w * 0.15
            if self.line_center_history:
                prev_median = float(np.median(self.line_center_history))
                if abs(best_center_x - prev_median) > max_jump_px:
                    best_center_x = None
                    self._detection_source = 'jump_rejected'

        if best_center_x is not None:
            self.line_center_history.append(best_center_x)
            if len(self.line_center_history) > self.LINE_CENTER_HISTORY_MAX:
                self.line_center_history.pop(0)
            center_smooth = float(np.median(self.line_center_history))
            self._last_line_center_x = center_smooth
            self._last_valid_center_smooth = center_smooth
            self._last_detection_time = now
            self._consecutive_no_detection = 0
            self._detection_source = 'solid'
            frame_detected = True
        else:
            self._consecutive_no_detection += 1

        line_detected = False
        line_offset = 0.0

        persist_sec = self._solid_persist_sec

        if frame_detected:
            line_offset = (
                (center_smooth - (w / 2.0)) / (w / 2.0) if w > 0 else 0.0
            )
            line_detected = True
            self.last_valid_offset = line_offset
        elif (self._last_detection_time is not None
              and self._last_valid_center_smooth is not None):
            gap_sec = (now - self._last_detection_time).nanoseconds / 1e9
            if gap_sec < persist_sec:
                line_detected = True
                center_smooth = self._last_valid_center_smooth
                line_offset = (
                    (center_smooth - (w / 2.0)) / (w / 2.0) if w > 0 else 0.0
                )
                if self._detection_source == 'none':
                    self._detection_source = 'persist'

        # --- Stale offset detection with exclusion zone ---
        if line_detected:
            if self._stale_offset_value is not None:
                if abs(line_offset - self._stale_offset_value) < self._STALE_OFFSET_THRESH:
                    if self._stale_offset_start is not None:
                        stale_dur = (now - self._stale_offset_start).nanoseconds / 1e9
                        if stale_dur > self._STALE_OFFSET_TIMEOUT and abs(line_offset) > 0.35:
                            stale_cx = self._last_line_center_x
                            self.line_center_history.clear()
                            self._last_line_center_x = None
                            self._last_valid_center_smooth = None
                            self._last_detection_time = None
                            self._line_angle_history.clear()
                            self._last_row_centers.clear()
                            self._stale_offset_value = None
                            self._stale_offset_start = None
                            if stale_cx is not None:
                                self._stale_exclusion_cx = stale_cx
                                self._stale_exclusion_start = now
                            line_detected = False
                            line_offset = 0.0
                            self._line_angle = 0.0
                            self._detection_source = 'stale_reset'
                else:
                    self._stale_offset_value = line_offset
                    self._stale_offset_start = now
            else:
                self._stale_offset_value = line_offset
                self._stale_offset_start = now

        if not line_detected:
            if self._consecutive_no_detection >= 45:
                self.line_center_history.clear()
                self._last_line_center_x = None
                self._last_valid_center_smooth = None
                self._last_detection_time = None
                self._line_angle_history.clear()
                self._last_row_centers.clear()
            line_offset = 0.0
            self._line_angle = 0.0

        # --- Angle via fitLine on the winning contour ---
        if best_contour is not None and len(best_contour) >= 5:
            pts_fit = best_contour.reshape(-1, 2).astype(np.float32)
            self._last_row_centers = [
                (float(p[0]), float(p[1])) for p in pts_fit
            ]
        elif not line_detected:
            self._last_row_centers.clear()

        if frame_detected and len(self._last_row_centers) >= 5:
            pts_arr = np.array(self._last_row_centers, dtype=np.float32)
            vx_f, vy_f, _, _ = cv2.fitLine(
                pts_arr, cv2.DIST_L2, 0, 0.01, 0.01
            )
            vx_f = float(vx_f[0])
            vy_f = float(vy_f[0])
            if vy_f > 0:
                vx_f, vy_f = -vx_f, -vy_f
            raw_angle = max(-0.40, min(0.40, math.atan2(vx_f, -vy_f)))

            # Reject direction flips: if angle sign changed AND jump > 0.35,
            # it's likely a fitLine ambiguity, not a real track change.
            if (self._line_angle_history
                    and abs(raw_angle - self._line_angle_history[-1]) > 0.35
                    and raw_angle * self._line_angle_history[-1] < 0):
                raw_angle = self._line_angle_history[-1] * 0.9

            self._line_angle_history.append(raw_angle)
            if len(self._line_angle_history) > self._LINE_ANGLE_HISTORY_MAX:
                self._line_angle_history.pop(0)
            median_angle = float(np.median(self._line_angle_history))
            self._line_angle = 0.6 * median_angle + 0.4 * self._line_angle
        elif not frame_detected:
            self._line_angle *= 0.90

        # --- Debug visualisation ---
        if debug_view is not None:
            mask_overlay = np.zeros((roi_h, w, 3), dtype=np.uint8)
            mask_overlay[binary > 0] = (200, 80, 0)
            debug_view[roi_top:h, :] = cv2.addWeighted(
                debug_view[roi_top:h, :], 0.8, mask_overlay, 0.2, 0
            )

            for rr in rejected_rects:
                box = cv2.boxPoints(rr).astype(int)
                box[:, 1] += roi_top
                cv2.drawContours(debug_view, [box], 0, (0, 0, 180), 1)

            if best_contour is not None:
                shifted = best_contour.copy()
                shifted[:, :, 1] += roi_top
                cv2.drawContours(debug_view, [shifted], 0, (0, 255, 0), 2)

            if best_rect is not None:
                box = cv2.boxPoints(best_rect).astype(int)
                box[:, 1] += roi_top
                cv2.drawContours(debug_view, [box], 0, (0, 255, 255), 2)

            if line_detected and len(self._last_row_centers) >= 5:
                pts_d = np.array(self._last_row_centers, dtype=np.float32)
                vx_d, vy_d, x0_d, y0_d = cv2.fitLine(
                    pts_d, cv2.DIST_L2, 0, 0.01, 0.01
                )
                vx_d = float(vx_d[0]); vy_d = float(vy_d[0])
                x0_d = float(x0_d[0]); y0_d = float(y0_d[0])
                if vy_d > 0:
                    vx_d, vy_d = -vx_d, -vy_d
                if abs(vy_d) > 1e-6:
                    t_top = -y0_d / vy_d
                    t_bot = (roi_h - y0_d) / vy_d
                    lx1 = int(x0_d + vx_d * t_top)
                    lx2 = int(x0_d + vx_d * t_bot)
                    cv2.line(debug_view, (lx1, roi_top), (lx2, h),
                             (0, 255, 255), 2)

            n_cand = len(candidates)
            n_rej = len(rejected_rects)
            info_parts = [
                f'SOLID c={n_cand} r={n_rej}',
                f'ang={self._line_angle:+.2f}',
                f'src={self._detection_source}',
            ]
            if self._detection_source == 'persist':
                info_parts.append('[PERSIST]')
            info_color = (0, 255, 0) if line_detected else (0, 0, 255)
            cv2.putText(debug_view, ' '.join(info_parts),
                        (5, roi_top + 12),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, info_color, 1)

            if line_detected and center_smooth is not None:
                cx_int = int(round(center_smooth))
                cv2.line(debug_view, (cx_int, roi_top), (cx_int, h),
                         (0, 255, 255), 2)
                cv2.putText(debug_view, 'SOLID',
                            (cx_int + 5, roi_top + 15),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 255), 1)
                off_label = (
                    f'off={line_offset:+.3f} ang={self._line_angle:+.2f}'
                )
                arrow_y = roi_top + roi_h // 2
                arrow_color = (
                    (0, 255, 0) if abs(line_offset) < 0.08
                    else (0, 200, 255) if abs(line_offset) < 0.2
                    else (0, 0, 255)
                )
                cv2.putText(debug_view, off_label, (5, arrow_y - 8),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.4, arrow_color, 1)
            else:
                last_cx = int(
                    round((w / 2.0) + (w / 2.0) * self.last_valid_offset)
                )
                cv2.line(debug_view, (last_cx, roi_top), (last_cx, h),
                         (180, 180, 180), 2)
                cv2.putText(debug_view, "No line",
                            (last_cx - 30, roi_top - 5),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                            (100, 100, 100), 1)

        return line_detected, line_offset, self._line_angle, binary

    _LINE_DETECTION_STATES = frozenset((
        'LINE_FOLLOWING', 'MOVING_FORWARD', 'SEARCHING_FOR_LINE',
    ))

    def _image_callback_down(self, msg: Image):
        """Process down-camera image: T1/delivery marker only (for challenge 2 centering and landing)."""
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
            h, w = cv_image.shape[:2]
            t1_center = self._detect_t1_marker(cv_image, None)
            if t1_center is not None:
                t1_cx, t1_cy = t1_center
                # Reject detections outside image bounds (spurious / partial-frame artifact)
                margin = 5  # px tolerance at edges
                if not (margin <= t1_cx <= w - margin and margin <= t1_cy <= h - margin):
                    _log.warn(f'Down cam: rejected out-of-bounds detection ({t1_cx:.0f},{t1_cy:.0f}) '
                              f'for {w}x{h} frame', throttle=1.0)
                    self.t1_marker_down_detected_pub.publish(Bool(data=False))
                    self.t1_marker_down_offset_pub.publish(Float64(data=0.0))
                    return
                t1_offset_x = (t1_cx - (w / 2.0)) / (w / 2.0) if w > 0 else 0.0
                self.t1_marker_down_detected_pub.publish(Bool(data=True))
                p = Point()
                p.x = float(t1_cx)
                p.y = float(t1_cy)
                p.z = 0.0
                self.t1_marker_down_center_pub.publish(p)
                self.t1_marker_down_offset_pub.publish(Float64(data=t1_offset_x))
            else:
                self.t1_marker_down_detected_pub.publish(Bool(data=False))
                self.t1_marker_down_offset_pub.publish(Float64(data=0.0))
        except Exception as e:
            _log.error(f'Down camera callback: {e}')
            self.t1_marker_down_detected_pub.publish(Bool(data=False))
            self.t1_marker_down_offset_pub.publish(Float64(data=0.0))

    def image_callback(self, msg: Image):
        """Procesa cada imagen y publica resultados de detección."""
        import time as _time
        if self._min_process_interval > 0:
            now_t = _time.monotonic()
            if (now_t - self._last_process_time) < self._min_process_interval:
                return
            self._last_process_time = now_t

        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
            h, w = cv_image.shape[:2]
            self._img_frame_count += 1
            if self._img_frame_count == 1:
                _log.info(f'FIRST FRAME received {w}x{h} ver={_VISION_VERSION}')
            elif self._img_frame_count % 100 == 0:
                _log.info(f'IMG_CB frame={self._img_frame_count} nav_state={self.last_nav_state} '
                          f'run_line={self.last_nav_state in self._LINE_DETECTION_STATES}')
            debug_view = cv_image.copy() if self.publish_debug_image else None

            # Pre-compute shared color conversions (reused by multiple detectors)
            gray_full = cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)
            hsv_full = None  # lazily computed only when needed

            # T1 marker: needed when approaching delivery AND during centering on T1
            nav = self.last_nav_state
            run_t1 = (nav in ('MOVING_FORWARD', 'LINE_FOLLOWING', 'CENTERING_ON_CROSSROAD')
                      or self.last_mission_state == 'CENTERING_ON_T1')
            t1_center = self._detect_t1_marker(cv_image, debug_view) if run_t1 else None
            if t1_center is not None:
                t1_cx, t1_cy = t1_center
                t1_offset_x = (t1_cx - (w / 2.0)) / (w / 2.0) if w > 0 else 0.0
                t1_offset_y = (t1_cy - (h / 2.0)) / (h / 2.0) if h > 0 else 0.0
                self.t1_marker_detected_pub.publish(Bool(data=True))
                p = Point()
                p.x = float(t1_cx)
                p.y = float(t1_cy)
                p.z = 0.0
                self.t1_marker_center_pub.publish(p)
                self.t1_marker_offset_pub.publish(Float64(data=t1_offset_x))
                self.t1_marker_offset_y_pub.publish(Float64(data=t1_offset_y))
            else:
                self.t1_marker_detected_pub.publish(Bool(data=False))
                self.t1_marker_offset_pub.publish(Float64(data=0.0))
                self.t1_marker_offset_y_pub.publish(Float64(data=0.0))
            
            # Direction marker detection (green arrow near gates)
            dir_angle = self._detect_direction_marker(cv_image, debug_view)
            self.dir_marker_detected_pub.publish(Bool(data=dir_angle is not None))
            if dir_angle is not None:
                self.dir_marker_angle_pub.publish(
                    Float64(data=float(dir_angle)))

            # Landing pad H detection (only during return to base)
            run_h = (nav == 'RETURNING_TO_BASE'
                     or self.last_mission_state == 'RETURN_TO_H')
            h_center = self._detect_landing_pad_h(cv_image, debug_view) if run_h else None
            h_pad_visible = h_center is not None
            if h_pad_visible:
                self._h_suppress_remaining = self._H_SUPPRESS_FRAMES
                h_cx, h_cy = h_center
                h_offset = (h_cx - (w / 2.0)) / (w / 2.0) if w > 0 else 0.0
                self.landing_pad_h_detected_pub.publish(Bool(data=True))
                p = Point()
                p.x = float(h_cx)
                p.y = float(h_cy)
                p.z = 0.0
                self.landing_pad_h_center_pub.publish(p)
                self.landing_pad_h_offset_pub.publish(Float64(data=h_offset))
            else:
                self.landing_pad_h_detected_pub.publish(Bool(data=False))
                self.landing_pad_h_offset_pub.publish(Float64(data=0.0))

            # Sticky H suppression: once H was seen, keep suppressing line
            # detection for several frames even if H detector misses it.
            h_suppressed = self._h_suppress_remaining > 0
            if h_suppressed and not h_pad_visible:
                self._h_suppress_remaining -= 1

            # Line detection — suppress when H pad is/was recently visible
            # (its white H confuses the street detector) or nav state doesn't need it.
            run_line = (self.last_nav_state in self._LINE_DETECTION_STATES
                        and not h_suppressed)
            if run_line:
                if self.line_detection_mode == 'solid':
                    line_detected, line_offset, line_angle, binary = self._process_solid_line_detection(cv_image, debug_view)
                else:
                    line_detected, line_offset, line_angle, binary = self._process_line_detection(cv_image, debug_view)
            else:
                line_detected = False
                line_offset = 0.0
                line_angle = 0.0
                binary = None
            self.line_detected_pub.publish(Bool(data=line_detected))
            self.line_offset_pub.publish(Float64(data=line_offset))
            self.line_angle_pub.publish(Float64(data=line_angle))
            
            # QR code detection (skippable on low-power boards where qr_reader_node handles it)
            qr_data = ""
            qr_below_camera = False
            qr_offset_x = 0.0
            qr_offset_y = 0.0
            any_qr_data = ""
            barcodes = []

            if not self._skip_qr_detection:
                if PYZBAR_AVAILABLE:
                    barcodes = pyzbar.decode(cv_image)
                else:
                    barcodes = []

                bottom_y_min = int(h * (1.0 - self.qr_below_bottom_frac))
                half_w = int(w * self.qr_below_center_width / 2)
                cx_center = w // 2

                if debug_view is not None:
                    cv2.rectangle(debug_view, (cx_center - half_w, bottom_y_min),
                                 (cx_center + half_w, h), (0, 255, 255), 1)
                    cv2.putText(debug_view, "QR below zone", (cx_center - half_w, bottom_y_min - 5),
                               cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)

                for barcode in barcodes:
                    (x_qr, y_qr, w_qr, h_qr) = barcode.rect
                    cx_qr = x_qr + w_qr // 2
                    cy_qr = y_qr + h_qr // 2
                    qr_in_below_zone = self._qr_is_below_camera(cx_qr, cy_qr, w, h)
                    decoded_text = barcode.data.decode("utf-8")
                    if not any_qr_data:
                        any_qr_data = decoded_text

                    if debug_view is not None:
                        color_qr = (0, 255, 0) if qr_in_below_zone else (255, 0, 0)
                        cv2.rectangle(debug_view, (x_qr, y_qr), (x_qr + w_qr, y_qr + h_qr), color_qr, 2)
                        cv2.putText(debug_view, f"QR: {decoded_text}" + (" [BELOW]" if qr_in_below_zone else ""),
                                   (x_qr, y_qr - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color_qr, 2)

                    if qr_in_below_zone:
                        qr_data = decoded_text
                        qr_below_camera = True
                        qr_offset_x = (cx_qr - (w / 2.0)) / (w / 2.0)
                        qr_offset_y = (cy_qr - (h / 2.0)) / (h / 2.0)
                        break

            self.qr_data_pub.publish(String(data=any_qr_data))
            self.qr_below_camera_pub.publish(Bool(data=qr_below_camera))
            self.qr_below_data_pub.publish(String(data=qr_data if qr_below_camera else ""))
            qr_offset_pt = Point()
            qr_offset_pt.x = qr_offset_x
            qr_offset_pt.y = qr_offset_y
            qr_offset_pt.z = 1.0 if qr_below_camera else 0.0
            self.qr_below_offset_pub.publish(qr_offset_pt)
            
            # Draw QR reading panel on debug (current QR used for navigation)
            if self.publish_debug_image and debug_view is not None:
                self._draw_qr_debug_panel(debug_view, w, h, qr_data, qr_below_camera, barcodes)
            
            # Publish debug image
            if self.publish_debug_image and debug_view is not None:
                # Cardinal directions (N/S/E/W) from sim/cancha
                self._draw_compass(debug_view, w, h)
                # Navigation state (from navigation_node)
                self._draw_nav_state(debug_view, w, h)
                # Mission state (from mission_manager_node)
                self._draw_mission_state(debug_view, w, h)
                # Gate obstacle state
                self._draw_gate_state(debug_view, w, h)
                # VLM Race Advisor status
                self._draw_vlm_status(debug_view, w, h)
                # Mission scoring
                self._draw_score_panel(debug_view, w, h)
                # Draw ROI for line
                roi_top_draw = int(h * self.line_roi_top_frac)
                cv2.rectangle(debug_view, (0, roi_top_draw), (w, h), (0, 255, 255), 1)
                cv2.putText(debug_view, "ROI street/line", (5, roi_top_draw - 5),
                           cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1)
                cx_img = w // 2
                cv2.line(debug_view, (cx_img, roi_top_draw), (cx_img, h), (0, 255, 0), 2)
                cv2.putText(debug_view, "Center (dashed line here)", (cx_img - 75, roi_top_draw - 22),
                           cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 1)
                # Line following diagnostic HUD (bottom-left)
                self._draw_line_diag(debug_view, w, h, line_detected, line_offset)
                # Line control chain debug (bottom-right)
                self._draw_line_control_debug(debug_view, w, h)
                
                debug_msg = self.bridge.cv2_to_imgmsg(debug_view, 'bgr8')
                debug_msg.header = msg.header
                self.debug_image_pub.publish(debug_msg)
        
        except Exception as e:
            _log.error(f'Error in image_callback: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = VisionDetectorNode()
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
