#!/usr/bin/python3
"""
VLM Air - Navigation Node
Handles visual line following and obstacle avoidance via a constant velocity stream.
Line following: follow the WHITE STREET with the BLACK DASHED LINE down the center (VLM: 2 cm line).
The drone stays on the white street by centering the black dashed line in the downward camera
and correcting yaw to keep it aligned. Detection ignores shadows and other dark blobs.
Ensures OFFBOARD mode stability with heartbeats.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy
from std_msgs.msg import String, Bool, Int32, Float64
from geometry_msgs.msg import Twist, PoseStamped, Vector3, Point
from mavros_msgs.msg import PositionTarget
import numpy as np
import math
from enum import Enum, auto
import time
import json
from node_logger import NodeLogger

# Default max values for setpoint sanitization (overridden by parameters)
TWIST_LINEAR_MAX_DEFAULT = 2.0   # m/s
TWIST_ANGULAR_MAX_DEFAULT = 2.0  # rad/s

_log = NodeLogger("Navigation", "orange")
log_info = _log.info
log_warn = _log.warn
log_error = _log.error


class NavigationState(Enum):
    IDLE = auto()
    MOVING_FORWARD = auto()
    LINE_FOLLOWING = auto()
    TURNING_AT_CROSSROAD = auto()
    CENTERING_ON_CROSSROAD = auto()
    SEARCHING_FOR_LINE = auto()
    RETURNING_TO_BASE = auto()
    BACKTRACKING_TO_CROSSROAD = auto()


class NavigationNode(Node):
    """ROS2 node for visual navigation using constant velocity stream."""
    
    def __init__(self):
        super().__init__('navigation_node')
        
        # Parameters
        self.declare_parameter('cmd_vel_topic', 'setpoint_velocity/cmd_vel_unstamped')
        self.declare_parameter('mavros_namespace', '/mavros')
        self.declare_parameter('enable_line_following', True)
        self.declare_parameter('line_follow_speed', 0.5)
        self.declare_parameter('turn_speed', 0.6)
        self.declare_parameter('line_centering_gain', 0.10)   # SMALL yaw gain for heading drift (lateral is primary correction)
        self.declare_parameter('line_offset_sign', -1)       # -1 = line right -> turn right; use +1 if drone drifts wrong way
        self.declare_parameter('max_line_yaw_rate', 0.15)    # max angular.z (rad/s) for line centering (keep low)
        self.declare_parameter('line_boost_when_off', 1.5)   # multiply yaw when |offset| > 0.12 (stronger correction when off center)
        self.declare_parameter('forward_after_turn_seconds', 1.5)       # go straight after centering, then switch to line follower
        self.declare_parameter('crossroad_center_tolerance', 0.08)     # normalized offset threshold to consider centered on QR
        self.declare_parameter('crossroad_center_hold_sec', 0.5)       # seconds to hold centered before proceeding
        self.declare_parameter('crossroad_center_timeout', 4.0)        # max seconds to attempt centering before proceeding
        self.declare_parameter('line_offset_smoothing', 0.62)             # alpha for offset (higher = faster centering response)
        self.declare_parameter('line_dead_zone', 0.012)                  # |offset| < this -> no yaw; smaller = better centering on street
        self.declare_parameter('line_slow_when_off', 0.5)                # min speed scale when offset is large
        self.declare_parameter('line_slow_off_threshold', 0.15)            # offset at which speed is fully reduced to line_slow_when_off
        self.declare_parameter('line_lateral_gain', 1.2)                  # PRIMARY: lateral velocity (m/s per unit offset) for crosstrack correction
        self.declare_parameter('line_derivative_gain', 0.01)              # D-term gain (time-normalized): dampens lateral oscillation
        self.declare_parameter('line_integral_gain', 0.0)                 # I-term gain: eliminates steady-state offset (anti-windup clamped)
        self.declare_parameter('line_angle_gain', 0.0)                    # Feedforward: anticipate curves via detected line angle
        self.declare_parameter('line_lookahead_gain', 0.3)                # lookahead weight: blend offset with projected-ahead target
        self.declare_parameter('line_street_min_mean_gray', 60)           # ROI mean gray >= this = white street visible; else ignore line
        self.declare_parameter('line_roi_top_fraction', 0.5)              # unused (vision in vision_detector_node); kept for compat
        self.declare_parameter('return_speed_factor', 0.55)               # speed multiplier during return-to-base (0-1)
        self.declare_parameter('return_turn_gain', 1.0)                    # yaw gain for turning at return crossroads
        self.declare_parameter('return_turn_max_rate', 0.8)                # max yaw rate (rad/s) for return turns
        self.declare_parameter('return_forward_after_turn_seconds', 3.0)   # seconds of forward motion after return turn
        self.declare_parameter('off_path_return_seconds', 5.0)           # if line lost this long while navigating, trigger return to H
        self.declare_parameter('off_path_offset_threshold', 0.6)         # if |offset| > this for off_path_return_seconds, treat as lost -> return to H
        self.declare_parameter('line_search_max_seconds', 30.0)         # max time in SEARCHING_FOR_LINE before return to H
        self.declare_parameter('max_distance_from_base', 35.0)           # if distance from base (H) > this while navigating, trigger return (safety)
        self.declare_parameter('arena_x_min', -12.0)                     # if position outside arena box (NED), trigger return to H
        self.declare_parameter('arena_x_max', 12.0)
        self.declare_parameter('arena_y_min', -12.0)
        self.declare_parameter('arena_y_max', 16.0)
        self.declare_parameter('waypoint_save_interval_sec', 2.0)        # save waypoint every N seconds during navigation
        self.declare_parameter('waypoint_reached_distance', 1.25)       # distance (m) to consider waypoint reached during return (1.25 avoids stuck at ~1.04m)
        # Altitude control during navigation
        self.declare_parameter('min_nav_altitude', 0.8)
        self.declare_parameter('target_altitude', 0.9)
        self.declare_parameter('altitude_gain', 1.0)
        # World positions for debug projection (must match vlm_arena.sdf); stored as ENU (x=East, y=North)
        self.declare_parameter('local_position_frame', 'enu')  # 'ned' or 'enu': frame of MAVROS local_position/pose
        # If True, pose yaw from MAVROS is ENU (0=East, pi/2=North). Convert to NED for turn comparison so QR E = turn East.
        self.declare_parameter('pose_yaw_enu', True)
        # After turn, velocity "forward": 'world_enu' = decompose speed into (East, North) using target_yaw.
        # MAVROS cmd_vel_unstamped Twist is LOCAL ENU: linear.x=East, linear.y=North.
        # 'body' does NOT work because cmd_vel_unstamped is always LOCAL, not body frame.
        self.declare_parameter('cmd_vel_after_turn_frame', 'world_enu')
        self.declare_parameter('cmd_vel_ned_axes', False)  # False: linear.x=East, linear.y=North (MAVROS ENU)
        
        # VLM Compensations (The "Paper" Implementation)
        self.declare_parameter('enable_vlm_compensations', True)
        self.declare_parameter('vlm_model_name', 'llama3')
        self.declare_parameter('backtrack_speed', 0.45)
        self.declare_parameter('backtrack_turn_threshold', 0.15)
        # Landing pad = takeoff origin (0,0,0); YAML overrides for SITL
        self.declare_parameter('landing_pad_x', 0.0)
        self.declare_parameter('landing_pad_y', 0.0)
        self.declare_parameter('landing_pad_z', 0.0)
        # T1 delivery: defaults overridden at runtime with drone's position when it arrives via QR nav
        self.declare_parameter('delivery_marker_t1_x', 0.0)
        self.declare_parameter('delivery_marker_t1_y', 0.0)
        self.declare_parameter('delivery_marker_t1_z', 0.0)
        self.declare_parameter('camera_hfov_rad', 1.74)  # downward camera horizontal FOV (rad), e.g. 1.74 for x500_vlm
        # QR fallback: position-based navigation when QR codes are missing
        self.declare_parameter('qr_fallback_enabled', True)
        self.declare_parameter('tower_t2_x', 9.0)
        self.declare_parameter('tower_t2_y', 6.0)
        self.declare_parameter('building_t3_x', 9.0)
        self.declare_parameter('building_t3_y', -6.0)
        self.declare_parameter('qr_fallback_target_radius', 3.0)
        # Depth-based obstacle avoidance (from depth_avoidance_node)
        self.declare_parameter('depth_avoidance_enabled', True)
        # Gate obstacle avoidance
        self.declare_parameter('gate_fly_over_climb_speed', 0.5)
        self.declare_parameter('gate_fly_over_extra_alt', 0.8)
        self.declare_parameter('gate_fly_over_forward_speed', 0.3)
        self.declare_parameter('gate_fly_over_pass_seconds', 2.5)
        self.declare_parameter('gate_fly_over_descend_speed', 0.3)
        self.declare_parameter('gate_fly_through_speed', 0.35)
        self.declare_parameter('gate_fly_through_centering_gain', 0.4)
        self.declare_parameter('gate_fly_through_opening_height', 2.0)
        self.declare_parameter('gate_fly_through_target_alt', 1.0)
        self.declare_parameter('gate_fly_through_safety_margin', 0.3)
        self.declare_parameter('gate_fly_through_descend_speed', 0.3)
        self.declare_parameter('gate_fly_through_pass_seconds', 3.0)
        # Velocity limits (configurable for safety on real drone)
        self.declare_parameter('twist_linear_max', TWIST_LINEAR_MAX_DEFAULT)
        self.declare_parameter('twist_angular_max', TWIST_ANGULAR_MAX_DEFAULT)
        # Decision/position log for tuning and state machine review (empty = no file)
        self.declare_parameter('nav_log_file', '')
        self.declare_parameter('nav_log_interval_sec', 1.0)  # periodic position log when navigating
        self.declare_parameter('nav_log_verbose', True)     # also print [NAV_LOG] to console
        
        ns = self.get_parameter('mavros_namespace').value
        if ns and not ns.startswith('/'): ns = '/' + ns
            
        self.enable_line_following = self.get_parameter('enable_line_following').value
        self.line_speed = self.get_parameter('line_follow_speed').value
        self.turn_speed = self.get_parameter('turn_speed').value
        self.line_centering_gain = self.get_parameter('line_centering_gain').value
        self.line_offset_sign = self.get_parameter('line_offset_sign').value
        self.max_line_yaw_rate = self.get_parameter('max_line_yaw_rate').value
        self.line_boost_when_off = max(1.0, self.get_parameter('line_boost_when_off').value)
        self.line_roi_top_frac = max(0.3, min(0.8, self.get_parameter('line_roi_top_fraction').value))
        self.forward_after_turn_seconds = self.get_parameter('forward_after_turn_seconds').value
        self.crossroad_center_tol = self.get_parameter('crossroad_center_tolerance').value
        self.crossroad_center_hold_sec = self.get_parameter('crossroad_center_hold_sec').value
        self.crossroad_center_timeout = self.get_parameter('crossroad_center_timeout').value
        self.line_dead_zone = max(0.0, min(0.1, self.get_parameter('line_dead_zone').value))
        self.line_slow_when_off = max(0.2, min(1.0, self.get_parameter('line_slow_when_off').value))
        self.line_slow_off_threshold = max(0.02, min(0.5, self.get_parameter('line_slow_off_threshold').value))
        self.line_lateral_gain = max(0.0, min(2.0, self.get_parameter('line_lateral_gain').value))
        self.line_offset_smoothing = max(0.1, min(1.0, self.get_parameter('line_offset_smoothing').value))
        self.line_derivative_gain = max(0.0, self.get_parameter('line_derivative_gain').value)
        self.line_integral_gain = max(0.0, min(1.0, self.get_parameter('line_integral_gain').value))
        self.line_angle_gain = max(0.0, min(2.0, self.get_parameter('line_angle_gain').value))
        self.line_lookahead_gain = max(0.0, min(1.0, self.get_parameter('line_lookahead_gain').value))
        self.return_speed_factor = max(0.2, min(1.0, self.get_parameter('return_speed_factor').value))
        self.return_turn_gain = max(0.3, min(3.0, self.get_parameter('return_turn_gain').value))
        self.return_turn_max_rate = max(0.2, min(2.0, self.get_parameter('return_turn_max_rate').value))
        self.return_fwd_after_turn_sec = max(0.5, self.get_parameter('return_forward_after_turn_seconds').value)
        self.off_path_return_seconds = self.get_parameter('off_path_return_seconds').value
        self.off_path_offset_threshold = self.get_parameter('off_path_offset_threshold').value
        self.line_search_max_seconds = self.get_parameter('line_search_max_seconds').value
        self.max_distance_from_base = self.get_parameter('max_distance_from_base').value
        self.arena_x_min = self.get_parameter('arena_x_min').value
        self.arena_x_max = self.get_parameter('arena_x_max').value
        self.arena_y_min = self.get_parameter('arena_y_min').value
        self.arena_y_max = self.get_parameter('arena_y_max').value
        self.waypoint_save_interval_sec = self.get_parameter('waypoint_save_interval_sec').value
        self.waypoint_reached_distance = self.get_parameter('waypoint_reached_distance').value
        self.min_nav_altitude = self.get_parameter('min_nav_altitude').value
        self.target_altitude = self.get_parameter('target_altitude').value
        self.altitude_gain = max(0.1, self.get_parameter('altitude_gain').value)
        self.local_position_frame = self.get_parameter('local_position_frame').value
        self.pose_yaw_enu = self.get_parameter('pose_yaw_enu').value
        self.cmd_vel_after_turn_frame = self.get_parameter('cmd_vel_after_turn_frame').value
        self.cmd_vel_ned_axes = self.get_parameter('cmd_vel_ned_axes').value
        self.landing_pad_x = self.get_parameter('landing_pad_x').value
        self.landing_pad_y = self.get_parameter('landing_pad_y').value
        self.landing_pad_z = self.get_parameter('landing_pad_z').value
        self.nav_log_file = (self.get_parameter('nav_log_file').value or '').strip()
        self.nav_log_interval_sec = max(0.2, float(self.get_parameter('nav_log_interval_sec').value))
        self.nav_log_verbose = self.get_parameter('nav_log_verbose').value
        self._nav_log_file_handle = None
        self._nav_log_header_written = False
        self.delivery_t1_x = self.get_parameter('delivery_marker_t1_x').value
        self.delivery_t1_y = self.get_parameter('delivery_marker_t1_y').value
        self.delivery_t1_z = self.get_parameter('delivery_marker_t1_z').value
        self.camera_hfov = self.get_parameter('camera_hfov_rad').value
        self.qr_fallback_enabled = self.get_parameter('qr_fallback_enabled').value
        self.tower_t2_x = self.get_parameter('tower_t2_x').value
        self.tower_t2_y = self.get_parameter('tower_t2_y').value
        self.building_t3_x = self.get_parameter('building_t3_x').value
        self.building_t3_y = self.get_parameter('building_t3_y').value
        self.qr_fallback_target_radius = self.get_parameter('qr_fallback_target_radius').value
        self.twist_linear_max = max(0.1, self.get_parameter('twist_linear_max').value)
        self.twist_angular_max = max(0.1, self.get_parameter('twist_angular_max').value)
        self.declare_parameter('center_t1_line_offset_tolerance', 0.08)  # |line_offset| < this = centered on black dashed line
        self.declare_parameter('center_t1_hold_seconds', 2.0)            # hold centered this long before signaling
        self.declare_parameter('t1_marker_center_tolerance', 0.05)       # |marker_offset| < this = centered on T1 marker
        self.declare_parameter('landing_pad_h_center_tolerance', 0.05)   # |marker_offset| < this = centered on H marker
        self.declare_parameter('landing_pad_approach_distance', 3.0)     # distance (m) to start centering on H marker
        self.center_t1_line_offset_tol = self.get_parameter('center_t1_line_offset_tolerance').value
        self.center_t1_hold_sec = self.get_parameter('center_t1_hold_seconds').value
        self.t1_marker_center_tol = self.get_parameter('t1_marker_center_tolerance').value
        self.landing_pad_h_center_tol = self.get_parameter('landing_pad_h_center_tolerance').value
        self.landing_pad_approach_dist = self.get_parameter('landing_pad_approach_distance').value
        
        self.off_path_start_time = None       # when we first lost the line (no detection) while navigating
        self.off_path_offset_start_time = None  # when we first had |offset| > threshold (drone far from line)
        self.return_to_h_sent = False         # only publish return_to_h once per mission
        self.forward_after_turn_timer = None
        self.forward_after_turn_phase = False  # True while going straight after turn (before LINE_FOLLOWING)
        
        # QR centering state
        self.qr_below_detected = False
        self.qr_below_offset_x = 0.0
        self.qr_below_offset_y = 0.0
        self.crossroad_center_ok_time = None
        self.crossroad_center_start_time = None
        self.crossroad_saved_pos = None       # (x, y) where QR was read
        
        # Waypoint tracking for autonomous return to base
        self.waypoints = []  # List of (x, y, z) tuples for periodic + crossroad saves
        self.last_waypoint_save_time = None
        self.current_return_waypoint_index = -1
        self.return_to_base_waypoint_reached = False
        
        # Crossroad route: exact path for return via street network
        self.route_crossroads = []       # [(x, y, z, entry_yaw)] saved at each crossroad during outbound
        self.return_crossroads = []      # reversed route for return
        self.return_crossroad_idx = 0    # current crossroad in return route
        self.return_phase = 'fly_to_crossroad'  # sub-state: fly_to_crossroad | turning | forward_after_turn
        self.return_heading_ref = 0.0    # heading to maintain between crossroads
        self.return_target_yaw = 0.0     # target yaw for current return turn
        self.return_turn_start_time = None
        self.return_forward_start = None
        
        # State
        self.nav_state = NavigationState.IDLE
        self.is_navigating = False
        self.mission_started = False
        self.current_twist = Twist()
        self.target_altitude_adj = 0.0
        
        # Gate obstacle avoidance state
        self.gate_phase = 'none'          # 'none', 'approaching', 'passing', 'clearing'
        self.gate_color = ''              # 'yellow' or 'red'
        self.gate_lateral_offset = 0.0    # -1..+1 from obstacle_detector
        self.gate_active = False          # True while executing a gate maneuver
        self.gate_maneuver = ''           # 'fly_through' or 'fly_over'
        self.gate_alt_before = 0.0        # altitude before climbing for fly_over
        self.gate_climb_done = False      # True once we reached target alt for fly_over
        self.gate_pass_start_time = None  # when we started flying forward over/through the gate
        self.gate_scored = False          # avoid double-scoring
        self.gate_yaw_hold = 0.0          # heading to hold during gate maneuvers
        self.gate_cooldown_until = None   # ignore gate detections until this time
        self.gate_fly_over_climb_speed = self.get_parameter('gate_fly_over_climb_speed').value
        self.gate_fly_over_extra_alt = self.get_parameter('gate_fly_over_extra_alt').value
        self.gate_fly_over_forward_speed = self.get_parameter('gate_fly_over_forward_speed').value
        self.gate_fly_over_pass_seconds = self.get_parameter('gate_fly_over_pass_seconds').value
        self.gate_fly_over_descend_speed = self.get_parameter('gate_fly_over_descend_speed').value
        self.gate_fly_through_speed = self.get_parameter('gate_fly_through_speed').value
        self.gate_fly_through_centering_gain = self.get_parameter('gate_fly_through_centering_gain').value
        self.gate_fly_through_opening_height = self.get_parameter('gate_fly_through_opening_height').value
        self.gate_fly_through_target_alt = self.get_parameter('gate_fly_through_target_alt').value
        self.gate_fly_through_safety_margin = self.get_parameter('gate_fly_through_safety_margin').value
        self.gate_fly_through_descend_speed = self.get_parameter('gate_fly_through_descend_speed').value
        self.gate_fly_through_pass_seconds = self.get_parameter('gate_fly_through_pass_seconds').value
        self.gate_descend_done = False
        self.gate_needs_descent = False
        self.gate_cleared_start = None
        
        # Depth-based obstacle avoidance state
        self.depth_avoidance_enabled = self.get_parameter('depth_avoidance_enabled').value
        self._depth_forward_scale = 1.0   # 0..1 from depth_avoidance_node
        self._depth_lateral_cmd = 0.0     # negative = go left, positive = go right
        self._depth_climb_cmd = 0.0       # positive = climb
        self._depth_last_update = 0.0
        self._depth_timeout = 2.0         # seconds: ignore stale depth commands

        # Extended State for Advanced Navigation
        self.latest_image = None
        self.line_offset = 0.0
        self.raw_line_offset = 0.0
        self.prev_line_offset = 0.0
        self.last_valid_offset = 0.0
        self.line_detected = False
        self.line_angle = 0.0
        self._smoothed_line_angle = 0.0
        self._filtered_d_term = 0.0
        self._integral_offset = 0.0
        self._last_offset_time = None
        self._last_pose_update_time = time.time()
        self._nav_startup_time = None
        self._nav_startup_grace = False
        self._NAV_STARTUP_GRACE_SEC = 3.0
        self._NAV_STARTUP_MAX_OFFSET = 0.25
        self._LANDING_PAD_LINE_SUPPRESS_RADIUS = 1.5  # metres — ignore line detection when this close to H pad
        self._last_p_cmd = 0.0
        self._last_d_cmd = 0.0
        self._last_yaw_cmd = 0.0
        self._last_lat_cmd = 0.0
        self._last_line_yaw_cmd = 0.0
        self.ever_detected_line = False  # True once we have seen the line this leg; only then "line lost" triggers return to H
        self.lost_frames = 0
        self.MAX_LOST_FRAMES = 10
        self._line_confirm_start = None  # time when consecutive True detections began (0.33s needed to confirm)
        self.line_center_history = []  # temporal smoothing: last N line_center_x (median used)
        self.LINE_CENTER_HISTORY_MAX = 5
        self.qr_data = ""
        self.latest_debug_view = None
        
        # Navigation Progress
        self.current_target_index = 0  # 0: Target 1, 1: Target 2, etc.
        self.targets_reached = set()   # Prevent re-triggering approach QRs on return path
        self._approaching_delivery = False  # True after reading target QR, waiting for red cross
        self._approaching_delivery_target_id = 0
        self.target_yaw = 0.0          # Radians
        self.qr_already_read = set()          # QR data strings already processed (never re-read)
        self.yaw_reached_threshold = 0.1 # Radians (approx 5 degrees)
        self.current_yaw = 0.0
        # Direction from last QR (N/E/S/W) used for turn; after turn we resume line_follower in this heading
        self.last_direction_from_qr = ""
        self._heading_reference = None    # Yaw to hold when line is lost (set by QR or good tracking)
        self.current_pose = None  # PoseStamped from local_position/pose
        # Centering on delivery_marker_t1 for Mission 1 landing
        self.centering_on_t1 = False
        self.centering_on_t1_ok_time = None
        self.centered_on_t1_sent = False
        self.t1_marker_detected = False
        self.t1_marker_center_x = None  # Marker center X in image (0..w)
        self.t1_marker_center_y = None  # Marker center Y in image (0..h)
        self.t1_marker_offset = 0.0     # Normalized X offset: (center_x - img_w/2) / (img_w/2)
        self.t1_marker_offset_y = 0.0  # Normalized Y offset: (center_y - img_h/2) / (img_h/2)
        # Landing pad H marker detection
        self.landing_pad_h_detected = False
        self.landing_pad_h_center_x = None
        self.landing_pad_h_center_y = None
        self.landing_pad_h_offset = 0.0
        self.centering_on_landing_pad = False
        self.centering_on_landing_pad_ok_time = None

        # QR fallback state (proximity-based target detection)
        self._fb_target_reached_set = set()
        
        # Publishers - velocity via cmd_vel_unstamped (LOCAL ENU frame; body→world converted in publish)
        self.cmd_vel_pub = self.create_publisher(Twist, f'{ns}/setpoint_velocity/cmd_vel_unstamped', 10)
        self._use_body_frame = True  # body-frame Twist is rotated to world ENU before publishing
        self.target_reached_pub = self.create_publisher(Int32, '/vlm/target_reached', 10)
        self.return_to_h_pub = self.create_publisher(Bool, '/vlm/return_to_h', 10)
        self.centered_on_t1_pub = self.create_publisher(Bool, '/vlm/centered_on_t1', 10)
        self.nav_state_pub = self.create_publisher(String, '/vlm/navigation/state', 10)
        self.nav_direction_pub = self.create_publisher(String, '/vlm/navigation/direction', 10)
        self.nav_mission_pub = self.create_publisher(String, '/vlm/navigation/mission', 10)
        self.nav_penalty_pub = self.create_publisher(String, '/vlm/navigation/penalty', 10)
        self.line_debug_pub = self.create_publisher(String, '/vlm/navigation/line_debug', 10)
        self._last_off_path_penalty_time = 0.0
        self._penalty_grace_until = 0.0  # suppress penalties until this time.time() (post-gate / post-turn recovery)
        
        # Timer: High-frequency heartbeat for MAVROS Offboard stability (20Hz)
        self.timer = self.create_timer(0.05, self.publish_velocity)
        
        # QoS Profile for MAVROS telemetry
        qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10
        )
        
        # Subscribers - Vision detection topics
        self.line_detected_sub = self.create_subscription(Bool, '/vlm/vision/line_detected', self.line_detected_callback, 10)
        self.line_offset_sub = self.create_subscription(Float64, '/vlm/vision/line_offset', self.line_offset_callback, 10)
        self.line_angle_sub = self.create_subscription(Float64, '/vlm/vision/line_angle', self.line_angle_callback, 10)
        self.t1_marker_detected_sub = self.create_subscription(Bool, '/vlm/vision/t1_marker_detected', self.t1_marker_detected_callback, 10)
        self.t1_marker_center_sub = self.create_subscription(Point, '/vlm/vision/t1_marker_center', self.t1_marker_center_callback, 10)
        self.t1_marker_offset_sub = self.create_subscription(Float64, '/vlm/vision/t1_marker_offset', self.t1_marker_offset_callback, 10)
        self.t1_marker_offset_y_sub = self.create_subscription(Float64, '/vlm/vision/t1_marker_offset_y', self.t1_marker_offset_y_callback, 10)
        self.landing_pad_h_detected_sub = self.create_subscription(Bool, '/vlm/vision/landing_pad_h_detected', self.landing_pad_h_detected_callback, 10)
        self.landing_pad_h_center_sub = self.create_subscription(Point, '/vlm/vision/landing_pad_h_center', self.landing_pad_h_center_callback, 10)
        self.landing_pad_h_offset_sub = self.create_subscription(Float64, '/vlm/vision/landing_pad_h_offset', self.landing_pad_h_offset_callback, 10)
        self.qr_data_sub = self.create_subscription(String, '/vlm/vision/qr_data', self.qr_data_callback, 10)
        self.qr_below_camera_sub = self.create_subscription(Bool, '/vlm/vision/qr_below_camera', self.qr_below_camera_callback, 10)
        self.qr_below_data_sub = self.create_subscription(String, '/vlm/vision/qr_below_data', self.qr_below_data_callback, 10)
        self.qr_below_offset_sub = self.create_subscription(Point, '/vlm/vision/qr_below_offset', self.qr_below_offset_callback, 10)
        
        # Subscribers - Mission control
        self.start_sub = self.create_subscription(Bool, '/vlm/mission_start', self.start_callback, 10)
        self.requested_target_sub = self.create_subscription(Int32, '/vlm/requested_target', self.requested_target_callback, 10)
        self.command_sub = self.create_subscription(String, '/vlm/mission_command', self.command_callback, 10)
        self.obstacle_action_sub = self.create_subscription(Vector3, '/vlm/obstacle_action', self.obstacle_action_callback, 10)
        qos_gate = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5
        )
        self.gate_state_sub = self.create_subscription(String, '/vlm/gate_state', self._gate_state_callback, qos_gate)
        self.gate_offset_sub = self.create_subscription(Float64, '/vlm/gate_lateral_offset', self._gate_offset_callback, qos_gate)
        if self.depth_avoidance_enabled:
            self.depth_avoidance_sub = self.create_subscription(
                Vector3, '/vlm/depth_avoidance', self._depth_avoidance_callback, 10)
        self.pose_sub = self.create_subscription(PoseStamped, f'{ns}/local_position/pose', self.pose_callback, qos_profile)
        self.centering_on_t1_sub = self.create_subscription(Bool, '/vlm/centering_on_t1', self.centering_on_t1_callback, 10)
        self.vlm_copilot_sub = self.create_subscription(String, '/vlm/vlm/indoor/copilot', self.vlm_copilot_callback, 10)
        self.vlm_busy_sub = self.create_subscription(Bool, '/vlm/vlm/indoor/busy', self.vlm_busy_callback, 10)
        self.vlm_busy = False
        
        self._nav_log_timer = self.create_timer(self.nav_log_interval_sec, self._nav_log_periodic)
        # Timer for velocity computation (runs at camera rate ~30Hz)
        self.velocity_timer = self.create_timer(0.033, self.compute_velocity)
        # Timer for periodic waypoint saving
        self.waypoint_save_timer = self.create_timer(self.waypoint_save_interval_sec, self._save_waypoint_periodic)
        
        # VLM Backtracking internals
        self.backtrack_target = None # (x, y) coordinates
        self.backtrack_pos_name = "none"
        self.enable_vlm_compensations = self.get_parameter('enable_vlm_compensations').value
        self.vlm_model_name = self.get_parameter('vlm_model_name').value.lower()
        self.is_baseline = self.vlm_model_name in ('no_vlm', 'baseline', 'baseline_cv')
        self.backtrack_speed = self.get_parameter('backtrack_speed').value
        self.backtrack_turn_threshold = self.get_parameter('backtrack_turn_threshold').value
        self.vlm_copilot_advice = {}
        self.last_vlm_advice_time = 0.0

        log_info(f"Navigation Node started (Model: {self.vlm_model_name}, Baseline: {self.is_baseline})")
        log_info(f'Line following: {"ENABLED" if self.enable_line_following else "DISABLED"}')

    def pose_callback(self, msg: PoseStamped):
        self.current_pose = msg
        self._last_pose_update_time = time.time()
        # Extract yaw from quaternion (sanitize to avoid NaN/Inf in velocity commands -> PX4 invalid setpoints)
        q = msg.pose.orientation
        w, x, y, z = getattr(q, 'w', 1), getattr(q, 'x', 0), getattr(q, 'y', 0), getattr(q, 'z', 0)
        if not all(math.isfinite(v) for v in (w, x, y, z)):
            self.current_yaw = 0.0
            return
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        self.current_yaw = math.atan2(siny_cosp, cosy_cosp)
        if not math.isfinite(self.current_yaw):
            self.current_yaw = 0.0
    
    # ==================================================
    # Vision detection callbacks (from vision_detector_node)
    # ==================================================
    _LINE_SUPPRESS_EXEMPT_STATES = frozenset((
        NavigationState.MOVING_FORWARD,
        NavigationState.LINE_FOLLOWING,
        NavigationState.SEARCHING_FOR_LINE,
        NavigationState.RETURNING_TO_BASE,
        NavigationState.BACKTRACKING_TO_CROSSROAD,
    ))

    def _near_marker(self) -> bool:
        """True when the drone is close to the H landing pad (line suppression).
        Only the H pad is checked — its white H confuses the street line detector.
        The delivery marker (red cross) does not cause false line detections."""
        if self.current_pose is None:
            return False
        px = self.current_pose.pose.position.x
        py = self.current_pose.pose.position.y
        r2 = self._LANDING_PAD_LINE_SUPPRESS_RADIUS ** 2
        dx_h = px - self.landing_pad_x
        dy_h = py - self.landing_pad_y
        return dx_h * dx_h + dy_h * dy_h <= r2

    def _should_suppress_line_near_pad(self) -> bool:
        """Suppress line detection near the H pad only in non-navigation states.
        Active navigation states (MOVING_FORWARD, LINE_FOLLOWING, etc.) need
        line detection even when departing from the pad."""
        return (self._near_marker()
                and self.nav_state not in self._LINE_SUPPRESS_EXEMPT_STATES)

    def _near_any_target(self, radius: float = 5.0) -> bool:
        """True when the drone is within *radius* m of any target (delivery, tower, building).
        Used to suppress return-to-base when the street ends near a target area.
        Skips targets with unconfigured (0,0) positions."""
        if self.current_pose is None:
            return False
        px = self.current_pose.pose.position.x
        py = self.current_pose.pose.position.y
        r2 = radius * radius
        for tx, ty in ((self.delivery_t1_x, self.delivery_t1_y),
                        (self.tower_t2_x, self.tower_t2_y),
                        (self.building_t3_x, self.building_t3_y)):
            if tx == 0.0 and ty == 0.0:
                continue
            dx = px - tx
            dy = py - ty
            if dx * dx + dy * dy <= r2:
                return True
        return False

    def line_detected_callback(self, msg: Bool):
        """Callback for line detection status."""
        if not self.enable_line_following:
            self.line_detected = False
            return
        if self._nav_startup_grace:
            self.line_detected = False
            return
        if self._should_suppress_line_near_pad():
            self.line_detected = False
            return
        was_detected = self.line_detected
        self.line_detected = msg.data
        if self.line_detected and not was_detected:
            self.ever_detected_line = True
            if self.nav_state == NavigationState.MOVING_FORWARD and not self.forward_after_turn_phase:
                self.nav_state = NavigationState.LINE_FOLLOWING
                log_info('✓ Line detected! Transitioning to LINE_FOLLOWING')
    
    def line_angle_callback(self, msg: Float64):
        if not self.enable_line_following or self._nav_startup_grace:
            return
        if self._should_suppress_line_near_pad():
            return
        self.line_angle = msg.data

    def line_offset_callback(self, msg: Float64):
        """Callback for line offset with EMA smoothing."""
        if not self.enable_line_following or self._nav_startup_grace:
            return
        if self._should_suppress_line_near_pad():
            return
        raw = msg.data
        self.raw_line_offset = raw
        self.prev_line_offset = self.line_offset
        self.line_offset = self.line_offset_smoothing * raw + (1.0 - self.line_offset_smoothing) * self.line_offset
        self.last_valid_offset = self.line_offset
        # Check off-path conditions
        if not self.is_navigating:
            return
        now = self.get_clock().now()
        in_nav = self.is_navigating and self.nav_state in (
            NavigationState.MOVING_FORWARD,
            NavigationState.LINE_FOLLOWING,
        ) and not self.return_to_h_sent and not self.forward_after_turn_phase and not self.gate_active
        # VLM penalty: -1 point when drone > 0.5m off center line (rate-limited to once per 3s)
        # Grace period after gate maneuvers and crossroad turns to allow re-centering
        if in_nav and abs(self.line_offset) > 0.3:
            now_sec = time.time()
            if now_sec - self._last_off_path_penalty_time > 3.0 and now_sec > self._penalty_grace_until:
                self._last_off_path_penalty_time = now_sec
                penalty_msg = String()
                penalty_msg.data = 'off_path'
                self.nav_penalty_pub.publish(penalty_msg)
                log_warn(f'VLM penalty: off path (offset={self.line_offset:.3f})')
        if self.line_detected:
            self.off_path_start_time = None
            if abs(self.line_offset) > self.off_path_offset_threshold and in_nav:
                if self.off_path_offset_start_time is None:
                    self.off_path_offset_start_time = now
                else:
                    elapsed = (now - self.off_path_offset_start_time).nanoseconds / 1e9
                    if elapsed >= self.off_path_return_seconds:
                        log_warn(
                            f'Offset too large ({self.line_offset:.2f}) for {elapsed:.1f}s -> return to H'
                        )
                        self._nav_log('RETURN_TO_H', reason='offset_too_large', line_offset=round(self.line_offset, 3), elapsed_sec=round(elapsed, 1))
                        self._nav_log('RETURN_TO_BASE_DISABLED', reason='offset_too_large', line_offset=round(self.line_offset, 3), elapsed_sec=round(elapsed, 1))
                        # self._start_return_to_base('offset_too_large')
                        log_warn('Offset too large! (Autonomous safety return DISABLED)')
            else:
                self.off_path_offset_start_time = None
        else:
            self.off_path_offset_start_time = None
            if in_nav and self.ever_detected_line:
                if self.off_path_start_time is None:
                    self.off_path_start_time = now
                else:
                    elapsed = (now - self.off_path_start_time).nanoseconds / 1e9
                    if elapsed >= self.off_path_return_seconds:
                        if self._near_any_target(radius=5.0):
                            pass  # handled in compute_velocity
                        else:
                            log_warn(
                                f'Line lost for {elapsed:.1f}s (>{self.off_path_return_seconds}s) -> return to H'
                            )
                            self._nav_log('RETURN_TO_H', reason='line_lost', elapsed_sec=round(elapsed, 1))
                            self._nav_log('RETURN_TO_BASE_DISABLED', reason='line_lost', elapsed_sec=round(elapsed, 1))
                            # self._start_return_to_base('line_lost')
                            log_warn('Line lost! (Autonomous safety return DISABLED)')
    
    def t1_marker_detected_callback(self, msg: Bool):
        """Callback for T1 marker detection status."""
        self.t1_marker_detected = msg.data
    
    def t1_marker_center_callback(self, msg: Point):
        """Callback for T1 marker center position."""
        self.t1_marker_center_x = msg.x
        self.t1_marker_center_y = msg.y
    
    def t1_marker_offset_callback(self, msg: Float64):
        self.t1_marker_offset = msg.data

    def t1_marker_offset_y_callback(self, msg: Float64):
        self.t1_marker_offset_y = msg.data
    
    def landing_pad_h_detected_callback(self, msg: Bool):
        """Callback for landing pad H marker detection status."""
        self.landing_pad_h_detected = msg.data
    
    def landing_pad_h_center_callback(self, msg: Point):
        """Callback for landing pad H marker center position."""
        self.landing_pad_h_center_x = msg.x
        self.landing_pad_h_center_y = msg.y
    
    def landing_pad_h_offset_callback(self, msg: Float64):
        """Callback for landing pad H marker offset."""
        self.landing_pad_h_offset = msg.data
        # Activate centering only when H marker is detected AND drone is close
        if self.nav_state == NavigationState.RETURNING_TO_BASE and self.landing_pad_h_detected and self.current_pose is not None:
            px = self.current_pose.pose.position.x
            py = self.current_pose.pose.position.y
            if math.isfinite(px) and math.isfinite(py):
                dx = self.landing_pad_x - px
                dy = self.landing_pad_y - py
                dist_to_pad = math.hypot(dx, dy)
                if dist_to_pad < self.landing_pad_approach_dist:
                    self.centering_on_landing_pad = True
    
    def qr_data_callback(self, msg: String):
        """Callback for any QR detected by vision_detector (unrestricted).
        Only processes QRs whose target_id matches the current expected target
        to avoid reading nearby QRs meant for other targets (e.g. Target 4 at
        the landing pad when heading to Target 1).
        Crossroad QRs (target_id==0) rely on qr_below_data (spatially filtered)."""
        qr_info = (msg.data or "").strip()
        if qr_info:
            self.qr_data = qr_info
            try:
                parts = qr_info.split(',')
                if len(parts) >= 5:
                    target_id = int(parts[4])
                    expected = self.current_target_index + 1
                    if target_id != 0 and target_id == expected:
                        self._try_process_qr(qr_info)
            except (ValueError, IndexError):
                pass
    
    def qr_below_camera_callback(self, msg: Bool):
        """Callback for QR code below camera zone status (kept for compatibility)."""
        pass

    def qr_below_offset_callback(self, msg: Point):
        """Callback for QR code center offset in image (x=lateral, y=fwd/bwd, z=1 if detected)."""
        self.qr_below_detected = msg.z > 0.5
        if self.qr_below_detected:
            self.qr_below_offset_x = msg.x
            self.qr_below_offset_y = msg.y

    def _qr_dedup_key(self, qr_text: str) -> str:
        """Build dedup key from QR text + rounded drone position + target index.
        Two different intersections can have the same QR data (e.g. C and NE both encode 'N,E,S,W,0').
        Rounding to 3m grid ensures the same physical QR is not re-read, but a different
        intersection with identical data IS read.
        Including target_index allows re-reading the same crossroad QR after target advancement
        (e.g. after tower/building inspection when the direction for the next target differs)."""
        ti = self.current_target_index
        if self.current_pose is not None:
            px = round(self.current_pose.pose.position.x / 3.0) * 3.0
            py = round(self.current_pose.pose.position.y / 3.0) * 3.0
            return f"{qr_text}@({px:.0f},{py:.0f})_t{ti}"
        return f"{qr_text}_t{ti}"

    def qr_below_data_callback(self, msg: String):
        """Callback with QR string only when QR is in below zone (vision_detector)."""
        qr_text = (msg.data or "").strip()
        if qr_text:
            self._try_process_qr(qr_text)

    def _try_process_qr(self, qr_text: str):
        """Shared QR processing with state filtering and dedup."""
        if self.nav_state in (NavigationState.IDLE,
                              NavigationState.RETURNING_TO_BASE,
                              NavigationState.TURNING_AT_CROSSROAD,
                              NavigationState.CENTERING_ON_CROSSROAD):
            return
        key = self._qr_dedup_key(qr_text)
        if key in self.qr_already_read:
            return
        log_info(f'QR read: {qr_text} (key={key})')
        self.qr_already_read.add(key)
        self.process_qr_navigation(qr_text)
    
    def _get_position(self):
        """Return (timestamp_sec, x, y, z, yaw_rad) or (None, None, None, None, None) if no pose."""
        if self.current_pose is None:
            return (None, None, None, None, None)
        t = self.get_clock().now().nanoseconds / 1e9
        p = self.current_pose.pose.position
        return (t, p.x, p.y, p.z, self.current_yaw)

    def _nav_log(self, event: str, **details):
        """Log position + state + event for algorithm and state machine review. Optional file + console."""
        t, x, y, z, yaw = self._get_position()
        state = self.nav_state.name
        detail_str = ';'.join(f'{k}={v}' for k, v in sorted(details.items())).replace(',', ' ')
        if self.nav_log_verbose:
            pos_str = f'({x:.2f},{y:.2f},{z:.2f})' if x is not None else '(no_pose)'
            yaw_deg = math.degrees(yaw) if yaw is not None else None
            log_info(
                f'[NAV_LOG] {event} | pos={pos_str} yaw_deg={yaw_deg} state={state} | {detail_str}'
            )
        if self.nav_log_file:
            try:
                if self._nav_log_file_handle is None:
                    self._nav_log_file_handle = open(self.nav_log_file, 'a', encoding='utf-8')
                if not self._nav_log_header_written:
                    self._nav_log_file_handle.write(
                        'timestamp_sec,x,y,z,yaw_rad,nav_state,event,details\n'
                    )
                    self._nav_log_header_written = True
                xs = '' if x is None else f'{x:.4f}'
                ys = '' if y is None else f'{y:.4f}'
                zs = '' if z is None else f'{z:.4f}'
                yaw_s = '' if yaw is None else f'{yaw:.4f}'
                ts = '' if t is None else f'{t:.3f}'
                self._nav_log_file_handle.write(
                    f'{ts},{xs},{ys},{zs},{yaw_s},{state},{event},{detail_str}\n'
                )
                self._nav_log_file_handle.flush()
            except Exception as e:
                log_warn(f'nav_log file write failed: {e}')

    def _nav_log_periodic(self):
        """Periodic position log when navigating (for trajectory review)."""
        if not getattr(self, 'is_navigating', False):
            return
        self._nav_log('POSITION', target_index=self.current_target_index)

    def world_to_image(self, px: float, py: float, pz: float, img_w: int, img_h: int):
        """Project world point to downward camera image. (px, py) must match pose frame: NED = (North, East), ENU = (East, North). Returns (u, v) or None if not visible."""
        if self.current_pose is None:
            return None
        dx = self.current_pose.pose.position.x
        dy = self.current_pose.pose.position.y
        dz = self.current_pose.pose.position.z
        yaw = self.current_yaw
        # Relative to drone (world)
        rx = px - dx
        ry = py - dy
        rz = pz - dz
        # Body frame: forward = (cos(yaw), sin(yaw)), right = (-sin(yaw), cos(yaw))
        x_b = math.cos(yaw) * rx + math.sin(yaw) * ry   # forward
        y_b = -math.sin(yaw) * rx + math.cos(yaw) * ry  # right
        # Downward camera: depth = drone height above point
        depth = dz - pz
        if depth <= 0.1:  # point above or at camera level
            return None
        # Camera frame: X_cam = body right (y_b), Y_cam = body forward (x_b) as "down" in image, Z_cam = depth
        fx = img_w / (2.0 * math.tan(self.camera_hfov / 2.0))
        fy = fx  # assume square pixels
        cx, cy = img_w / 2.0, img_h / 2.0
        u = cx + fx * (y_b / depth)
        v = cy + fy * (x_b / depth)
        # Clip to image with margin so we can still draw at edge
        if u < -50 or u > img_w + 50 or v < -50 or v > img_h + 50:
            return None
        return (int(round(u)), int(round(v)))

    def centering_on_t1_callback(self, msg: Bool):
        self.centering_on_t1 = msg.data
        if not self.centering_on_t1:
            self.centering_on_t1_ok_time = None
            self.centered_on_t1_sent = False
        else:
            # Save current position as T1 approach point (drone arrived here via QR navigation)
            if self.current_pose is not None:
                px = self.current_pose.pose.position.x
                py = self.current_pose.pose.position.y
                if math.isfinite(px) and math.isfinite(py):
                    self.delivery_t1_x = px
                    self.delivery_t1_y = py
                    log_info(f'Navigation: centering on T1, approach saved at ({px:.2f}, {py:.2f})')
            self._nav_log('CENTERING_T1_START')

    def start_callback(self, msg: Bool):
        self.mission_started = msg.data
        if self.mission_started:
            self.return_to_h_sent = False
            self._approaching_delivery = False
            self._approaching_delivery_target_id = 0
            self.off_path_start_time = None
            self.off_path_offset_start_time = None
            self._consecutive_det_true = 0
            self.qr_already_read = set()
            self.targets_reached = set()
            self.gate_cooldown_until = None
            # Clear waypoints and crossroad route; save initial position (base)
            self.waypoints = []
            self.route_crossroads = []
            self.last_waypoint_save_time = None
            if self.current_pose is not None:
                px = self.current_pose.pose.position.x
                py = self.current_pose.pose.position.y
                pz = self.current_pose.pose.position.z
                if math.isfinite(px) and math.isfinite(py) and math.isfinite(pz):
                    self._save_waypoint(px, py, pz, 'BASE')
            log_info('Navigation: mission_start received, heartbeats enabled')
            self._nav_log('MISSION_START')

    def requested_target_callback(self, msg: Int32):
        """Set which target (0-3) we are navigating to when mission_N_start was used."""
        self.current_target_index = max(0, min(3, msg.data))
        log_info(f'Navigation: requested_target = {self.current_target_index} (Mission {self.current_target_index + 1})')
        self._nav_log('REQUESTED_TARGET', target_index=self.current_target_index, mission=self.current_target_index + 1)

    def _reset_navigation_state(self):
        """Reset all accumulated navigation state for a new mission run."""
        log_info('Resetting navigation state for new run')
        self.is_navigating = False
        self.mission_started = False
        self.nav_state = NavigationState.IDLE
        self.current_twist = Twist()
        self.target_altitude_adj = 0.0
        self.line_offset = 0.0
        self.raw_line_offset = 0.0
        self.prev_line_offset = 0.0
        self.last_valid_offset = 0.0
        self.line_detected = False
        self.line_angle = 0.0
        self._smoothed_line_angle = 0.0
        self._filtered_d_term = 0.0
        self._integral_offset = 0.0
        self._last_line_yaw_cmd = 0.0
        self._last_p_cmd = 0.0
        self._last_d_cmd = 0.0
        self._last_yaw_cmd = 0.0
        self._last_lat_cmd = 0.0
        self._heading_reference = None
        self._nav_startup_time = None
        self._nav_startup_grace = False
        self.ever_detected_line = False
        self.lost_frames = 0
        self._consecutive_det_true = 0
        self.line_center_history = []
        self.off_path_start_time = None
        self.off_path_offset_start_time = None
        self.return_to_h_sent = False
        self.forward_after_turn_timer = None
        self.forward_after_turn_phase = False
        self.qr_below_detected = False
        self.qr_below_offset_x = 0.0
        self.qr_below_offset_y = 0.0
        self.crossroad_center_ok_time = None
        self.crossroad_center_start_time = None
        self.crossroad_saved_pos = None
        self.waypoints = []
        self.last_waypoint_save_time = None
        self.current_return_waypoint_index = -1
        self.return_to_base_waypoint_reached = False
        self.route_crossroads = []
        self.return_crossroads = []
        self.return_crossroad_idx = 0
        self.return_phase = 'fly_to_crossroad'
        self.return_heading_ref = 0.0
        self.return_target_yaw = 0.0
        self.return_turn_start_time = None
        self.return_forward_start = None
        self.current_target_index = 0
        self.targets_reached = set()
        self._approaching_delivery = False
        self._approaching_delivery_target_id = 0
        self.target_yaw = 0.0
        self.qr_already_read = set()
        self.current_yaw = 0.0
        self.last_direction_from_qr = ""
        self._fb_target_reached_set = set()
        self.centering_on_t1 = False
        self.centering_on_t1_ok_time = None
        self.centered_on_t1_sent = False
        self.t1_marker_detected = False
        self.t1_marker_center_x = None
        self.t1_marker_center_y = None
        self.t1_marker_offset = 0.0
        self.t1_marker_offset_y = 0.0
        self.landing_pad_h_detected = False
        self.landing_pad_h_center_x = None
        self.landing_pad_h_center_y = None
        self.landing_pad_h_offset = 0.0
        self.centering_on_landing_pad = False
        self.centering_on_landing_pad_ok_time = None
        self.gate_phase = 'none'
        self.gate_color = ''
        self.gate_lateral_offset = 0.0
        self.gate_active = False
        self.gate_maneuver = ''
        self.gate_alt_before = 0.0
        self.gate_climb_done = False
        self.gate_pass_start_time = None
        self.gate_scored = False
        self.gate_yaw_hold = 0.0
        self.gate_cooldown_until = None
        self.gate_descend_done = False
        self.gate_needs_descent = False
        self.gate_cleared_start = None
        self.qr_data = ""

    def command_callback(self, msg: String):
        if 'RESET' in msg.data:
            self._reset_navigation_state()
            return
        if 'CLEAR_QR_DIRECTION' in msg.data:
            self.last_direction_from_qr = ""
            self.target_yaw = float('nan')
            log_info('QR direction cleared (will use current heading on next NAVIGATE)')
            return
        if 'NAVIGATE' in msg.data:
            self.mission_started = True
            self.is_navigating = True
            self.nav_state = NavigationState.MOVING_FORWARD
            self.ever_detected_line = False
            if math.isfinite(self.target_yaw) and self.last_direction_from_qr:
                self._heading_reference = self.target_yaw
            else:
                self._heading_reference = self._current_yaw_for_turn()
            self.line_offset = 0.0
            self.prev_line_offset = 0.0
            self.raw_line_offset = 0.0
            self.line_angle = 0.0
            self._smoothed_line_angle = 0.0
            self._filtered_d_term = 0.0
            self._integral_offset = 0.0
            self._last_line_yaw_cmd = 0.0
            self._nav_startup_time = self.get_clock().now()
            self._nav_startup_grace = True
            if self.current_pose is not None and len(self.waypoints) == 0:
                px = self.current_pose.pose.position.x
                py = self.current_pose.pose.position.y
                pz = self.current_pose.pose.position.z
                if math.isfinite(px) and math.isfinite(py) and math.isfinite(pz):
                    self._save_waypoint(px, py, pz, 'NAV_START')
            self.last_waypoint_save_time = self.get_clock().now()
            log_info(f'Navigation ENABLED - MOVING_FORWARD (heading_ref={math.degrees(self._heading_reference):.0f}°)')
            self._nav_log('NAVIGATE_START', state_after='MOVING_FORWARD',
                          heading_ref_deg=round(math.degrees(self._heading_reference), 1))
            self.publish_velocity()
        elif 'RETURN_TO_BASE' in msg.data:
            self._start_return_to_base('mission_command')
        elif 'STOP' in msg.data:
            self.is_navigating = False
            self.nav_state = NavigationState.IDLE
            self.current_twist = Twist()
            log_info('Navigation DISABLED (Holding)')
            self._nav_log('NAVIGATE_STOP', state_after='IDLE')

    def obstacle_action_callback(self, msg: Vector3):
        """Receive obstacle action + gate phase encoded in Vector3.z.
        z encoding: 0=none, 1=approaching_yellow, 2=passing_yellow,
                    3=approaching_red, 4=passing_red
        """

        gate_z = msg.z
        if gate_z >= 0.5:
            if gate_z < 1.5:
                phase, color = 'approaching', 'yellow'
            elif gate_z < 2.5:
                phase, color = 'passing', 'yellow'
            elif gate_z < 3.5:
                phase, color = 'approaching', 'red'
            elif gate_z < 4.5:
                phase, color = 'passing', 'red'
            else:
                phase, color = 'none', ''
        else:
            phase, color = 'none', ''

        # During turns, don't let gate_phase go to 'none' - the gate leaving
        # the FOV is caused by rotation, not by flying past it
        turning = self.nav_state in (NavigationState.TURNING_AT_CROSSROAD, NavigationState.CENTERING_ON_CROSSROAD)
        if turning and self.gate_active and phase == 'none':
            pass
        else:
            self.gate_phase = phase
            self.gate_color = color

        if phase in ('approaching', 'passing'):
            log_info(
                f'GATE_VEC: phase={phase} color={color} nav={self.is_navigating} '
                f'state={self.nav_state.name} active={self.gate_active} '
                f'cooldown={self.gate_cooldown_until is not None}',
                throttle=2.0
            )

        self._process_gate_phase(phase, color)

    def _gate_state_callback(self, msg: String):
        """Backup channel: gate state from obstacle_detector String topic."""
        try:
            parts = msg.data.split(':')
            phase = parts[0] if len(parts) > 0 else 'none'
            color = parts[1] if len(parts) > 1 else ''
        except (AttributeError, IndexError):
            phase, color = 'none', ''

        if phase in ('approaching', 'passing'):
            log_info(
                f'GATE_STR: phase={phase} color={color} active={self.gate_active}',
                throttle=2.0
            )

        turning = self.nav_state in (NavigationState.TURNING_AT_CROSSROAD, NavigationState.CENTERING_ON_CROSSROAD)
        if turning and self.gate_active and phase == 'none':
            pass
        elif self.gate_phase == 'none' or phase == 'passing':
            self.gate_phase = phase
            self.gate_color = color
            self._process_gate_phase(phase, color)

    def _process_gate_phase(self, phase: str, color: str):
        """Common gate phase processing for both Vector3 and String channels."""
        if not self.is_navigating:
            return
        if self.nav_state not in (NavigationState.LINE_FOLLOWING, NavigationState.MOVING_FORWARD, NavigationState.RETURNING_TO_BASE):
            return

        if phase == 'passing' and color and not self.gate_active:
            if self.gate_cooldown_until is not None and self.get_clock().now() < self.gate_cooldown_until:
                log_warn(f'GATE: passing but cooldown active, ignoring')
                return
            self.gate_active = True
            self.gate_scored = False
            self.gate_yaw_hold = self._current_yaw_for_turn()
            self.off_path_start_time = None
            self.off_path_offset_start_time = None
            self._integral_offset = 0.0
            self._smoothed_line_angle = 0.0
            self._filtered_d_term = 0.0
            if color == 'red':
                self.gate_maneuver = 'fly_over'
                self.gate_climb_done = False
                self.gate_pass_start_time = None
                if self.current_pose is not None:
                    self.gate_alt_before = self.current_pose.pose.position.z
                else:
                    self.gate_alt_before = self.target_altitude
                log_info(f'GATE: Red detected -> FLY OVER (alt_before={self.gate_alt_before:.2f}m)')
                self._nav_log('GATE_START', maneuver='fly_over', color='red', alt_before=round(self.gate_alt_before, 2))
            else:
                self.gate_maneuver = 'fly_through'
                self.gate_pass_start_time = None
                self.gate_descend_done = False
                self.gate_cleared_start = None
                if self.current_pose is not None:
                    self.gate_alt_before = self.current_pose.pose.position.z
                else:
                    self.gate_alt_before = self.target_altitude
                safe_limit = self.gate_fly_through_opening_height - self.gate_fly_through_safety_margin
                self.gate_needs_descent = self.gate_alt_before > safe_limit
                if self.gate_needs_descent:
                    log_info(
                        f'GATE: Yellow detected -> FLY THROUGH + DESCEND '
                        f'(alt={self.gate_alt_before:.2f}m > limit={safe_limit:.2f}m, '
                        f'target={self.gate_fly_through_target_alt:.2f}m)')
                else:
                    log_info(
                        f'GATE: Yellow detected -> FLY THROUGH (alt={self.gate_alt_before:.2f}m, '
                        f'fits under opening={self.gate_fly_through_opening_height:.2f}m)')
                self._nav_log('GATE_START', maneuver='fly_through', color='yellow',
                              alt_before=round(self.gate_alt_before, 2),
                              needs_descent=self.gate_needs_descent)
        
        elif phase == 'none' and self.gate_active:
            in_progress = (
                self.gate_pass_start_time is not None
                or self.gate_descend_done
                or self.gate_climb_done
                or self.gate_cleared_start is not None
                or (self.gate_needs_descent and not self.gate_descend_done)
            )
            if in_progress:
                pass
            else:
                log_info(f'GATE: Lost before maneuver started, cancelling ({self.gate_maneuver})')
                self._nav_log('GATE_CANCELLED', maneuver=self.gate_maneuver, color=self.gate_color)
                self.gate_active = False
                self.gate_maneuver = ''
                self.gate_climb_done = False
                self.gate_descend_done = False
                self.gate_needs_descent = False
                self.gate_pass_start_time = None
                self.gate_cleared_start = None

    def _gate_offset_callback(self, msg: Float64):
        self.gate_lateral_offset = msg.data

    def _depth_avoidance_callback(self, msg: Vector3):
        """Receive depth-based avoidance: x=forward_scale, y=lateral, z=climb."""
        self._depth_forward_scale = max(0.0, min(1.0, msg.x))
        self._depth_lateral_cmd = msg.y
        self._depth_climb_cmd = msg.z
        self._depth_last_update = time.time()

    def _velocity_gate_maneuver(self):
        """Compute velocity for active gate avoidance maneuver."""
        t = Twist()
        
        if self.gate_maneuver == 'fly_over':
            return self._velocity_gate_fly_over(t)
        elif self.gate_maneuver == 'fly_through':
            return self._velocity_gate_fly_through(t)
        return t

    def _gate_yaw_hold_cmd(self, t: Twist):
        """Apply yaw hold during gate maneuvers to prevent spinning."""
        cur_yaw = self._current_yaw_for_turn()
        yaw_err = self.gate_yaw_hold - cur_yaw
        while yaw_err > math.pi:
            yaw_err -= 2 * math.pi
        while yaw_err < -math.pi:
            yaw_err += 2 * math.pi
        t.angular.z = max(-1.5, min(1.5, yaw_err * 2.0))

    def _gate_complete(self):
        """Finalize gate maneuver: set cooldown and clear state."""
        self.gate_active = False
        self.gate_maneuver = ''
        self.gate_cleared_start = None
        self.gate_cooldown_until = self.get_clock().now() + rclpy.duration.Duration(seconds=5.0)
        self.off_path_start_time = None
        self.off_path_offset_start_time = None
        self._penalty_grace_until = time.time() + 4.0
        log_info('GATE maneuver complete, 5s cooldown started, off-path timers reset')

    def _velocity_gate_fly_over(self, t: Twist) -> Twist:
        """Red gate: climb while advancing, fly forward over, clear, then descend.
        Similar to fly_through but ascending instead of descending."""
        self._use_body_frame = True
        target_alt = self.gate_alt_before + self.gate_fly_over_extra_alt
        current_alt = 0.0
        if self.current_pose is not None:
            current_alt = self.current_pose.pose.position.z
        self._gate_yaw_hold_cmd(t)
        gate_visible = self.gate_phase in ('approaching', 'passing') and self.gate_color == 'red'
        min_pass_seconds = self.gate_fly_over_pass_seconds
        post_clear_seconds = 2.0

        # Phase 1: Climb while advancing (must keep forward speed to pass over the gate)
        if not self.gate_climb_done:
            if current_alt < target_alt - 0.10:
                t.linear.z = self.gate_fly_over_climb_speed
                t.linear.x = self.gate_fly_over_forward_speed * 0.5
                log_info(f'GATE fly_over: climbing {current_alt:.2f} -> {target_alt:.2f}m', throttle=1.0)
            else:
                self.gate_climb_done = True
                self.gate_pass_start_time = self.get_clock().now()
                log_info(f'GATE fly_over: climb done at {current_alt:.2f}m, flying forward {min_pass_seconds}s')
            return t

        pass_elapsed = (self.get_clock().now() - self.gate_pass_start_time).nanoseconds / 1e9 if self.gate_pass_start_time else 0.0

        # Phase 2: Minimum forward pass (guarantees drone travels past the gate)
        if pass_elapsed < min_pass_seconds:
            t.linear.x = self.gate_fly_over_forward_speed
            alt_hold_err = target_alt - current_alt
            t.linear.z = max(-0.3, min(0.3, alt_hold_err * 0.8))
            log_info(f'GATE fly_over: passing {pass_elapsed:.1f}/{min_pass_seconds}s alt={current_alt:.2f}m', throttle=1.0)
            return t

        # Phase 3: After min time, continue while gate still visible (max 8s safety)
        max_visible_seconds = 8.0
        if gate_visible and (pass_elapsed - min_pass_seconds) < max_visible_seconds:
            self.gate_cleared_start = None
            t.linear.x = self.gate_fly_over_forward_speed
            alt_hold_err = target_alt - current_alt
            t.linear.z = max(-0.3, min(0.3, alt_hold_err * 0.8))
            log_info(f'GATE fly_over: gate still visible, continuing at alt={current_alt:.2f}m', throttle=1.0)
            return t

        # Phase 4: Gate left FOV - keep going for post_clear_seconds before descending
        if self.gate_cleared_start is None:
            self.gate_cleared_start = self.get_clock().now()
            log_info(f'GATE fly_over: gate cleared, holding altitude {post_clear_seconds}s before descent')

        cleared_elapsed = (self.get_clock().now() - self.gate_cleared_start).nanoseconds / 1e9
        if cleared_elapsed < post_clear_seconds:
            t.linear.x = self.gate_fly_over_forward_speed
            alt_hold_err = target_alt - current_alt
            t.linear.z = max(-0.3, min(0.3, alt_hold_err * 0.8))
            return t

        # Phase 5: Descend back to original altitude
        if current_alt > self.gate_alt_before + 0.15:
            t.linear.z = -self.gate_fly_over_descend_speed
            t.linear.x = self.gate_fly_over_forward_speed * 0.3
            log_info(f'GATE fly_over: descending {current_alt:.2f} -> {self.gate_alt_before:.2f}m', throttle=1.0)
        else:
            self._gate_complete()
            return self._velocity_line_following()
        return t

    def _velocity_gate_fly_through(self, t: Twist) -> Twist:
        """Yellow gate fly-through with minimum forward travel guarantee. BODY frame.
        Phase 1: Descend to target altitude (if needed).
        Phase 2: Fly forward at low altitude for at least gate_fly_through_pass_seconds.
        Phase 3: After min time, continue while gate still visible (first pass only).
        Phase 4: Post-clear safety delay (continue at low alt). Once entered, no re-entry to Phase 3.
        Phase 5: Ascend back to original altitude."""
        self._use_body_frame = True
        current_alt = self.current_pose.pose.position.z if self.current_pose else self.gate_alt_before
        offset = self.gate_lateral_offset
        lat_correction = max(-0.3, min(0.3, -offset * self.gate_fly_through_centering_gain))
        self._gate_yaw_hold_cmd(t)
        gate_visible = self.gate_phase in ('approaching', 'passing') and self.gate_color == 'yellow'
        post_clear_seconds = 2.0
        min_pass_seconds = self.gate_fly_through_pass_seconds
        min_alt_floor = self.get_parameter('min_nav_altitude').value * 0.5

        def _alt_hold_z():
            if self.gate_needs_descent:
                err = self.gate_fly_through_target_alt - max(current_alt, min_alt_floor)
                return max(-0.3, min(0.3, err * 1.5))
            return 0.0

        # --- Phase 1: Descent ---
        if self.gate_needs_descent and not self.gate_descend_done:
            target_alt = self.gate_fly_through_target_alt
            if current_alt > target_alt + 0.05:
                t.linear.z = -self.gate_fly_through_descend_speed
                t.linear.x = 0.0
                t.linear.y = lat_correction
                log_info(f'GATE fly_through: descending {current_alt:.2f} -> {target_alt:.2f}m', throttle=1.0)
            else:
                self.gate_descend_done = True
                self.gate_pass_start_time = self.get_clock().now()
                log_info(f'GATE fly_through: descent done at {current_alt:.2f}m, start forward pass ({min_pass_seconds}s min)')
            return t

        # Start pass timer for no-descent case
        if self.gate_pass_start_time is None:
            self.gate_pass_start_time = self.get_clock().now()

        pass_elapsed = (self.get_clock().now() - self.gate_pass_start_time).nanoseconds / 1e9

        # Altitude floor protection
        if current_alt < min_alt_floor:
            t.linear.z = 0.3
            t.linear.x = 0.0
            log_warn(f'GATE fly_through: ALT FLOOR {current_alt:.2f}m < {min_alt_floor:.2f}m, climbing!')
            return t

        # --- Phase 2: Minimum forward pass ---
        if pass_elapsed < min_pass_seconds:
            t.linear.x = self.gate_fly_through_speed
            if gate_visible:
                t.linear.y = lat_correction
            t.linear.z = _alt_hold_z()
            log_info(
                f'GATE fly_through: forward {pass_elapsed:.1f}/{min_pass_seconds}s '
                f'vis={gate_visible} alt={current_alt:.2f}m', throttle=1.0)
            return t

        # --- Phase 3: Continue while gate visible (only before first clear) ---
        in_post_clear = self.gate_cleared_start is not None
        max_visible_seconds = 4.0
        if (gate_visible and not in_post_clear
                and (pass_elapsed - min_pass_seconds) < max_visible_seconds):
            t.linear.x = self.gate_fly_through_speed
            t.linear.y = lat_correction
            t.linear.z = _alt_hold_z()
            log_info(f'GATE fly_through: passing (gate visible) alt={current_alt:.2f}m off={offset:+.2f}', throttle=1.0)
            return t

        # --- Phase 4: Post-clear safety delay (no re-entry to Phase 3) ---
        # Begin ascending during post-clear to avoid arriving at the next gate
        # at low altitude (root cause of double-gate collisions).
        if self.gate_cleared_start is None:
            self.gate_cleared_start = self.get_clock().now()
            log_info(f'GATE fly_through: gate cleared after {pass_elapsed:.1f}s, post-clear {post_clear_seconds}s')

        cleared_elapsed = (self.get_clock().now() - self.gate_cleared_start).nanoseconds / 1e9
        if cleared_elapsed < post_clear_seconds:
            t.linear.x = self.gate_fly_through_speed
            if self.gate_needs_descent and current_alt < self.gate_alt_before - 0.15:
                t.linear.z = self.gate_fly_through_descend_speed
            else:
                t.linear.z = _alt_hold_z()
            log_info(f'GATE fly_through: post-clear {cleared_elapsed:.1f}/{post_clear_seconds}s', throttle=0.5)
            return t

        # --- Phase 5: Ascend back (if not already recovered during post-clear) ---
        if self.gate_needs_descent and current_alt < self.gate_alt_before - 0.15:
            t.linear.z = self.gate_fly_through_descend_speed
            t.linear.x = self.gate_fly_through_speed * 0.3
            log_info(f'GATE fly_through: ascending {current_alt:.2f} -> {self.gate_alt_before:.2f}m', throttle=1.0)
            return t

        self._gate_complete()
        return self._velocity_line_following()

    # ==================================================
    # Capa: cálculo de velocidad por estado (caja de estados simple)
    # ==================================================
    def _velocity_centering_t1(self):
        """Centrado visual en T1 (delivery marker). BODY frame.
        Priority: red cross marker first (that's the landing target),
        QR code as fallback to approach the area if cross not yet visible."""
        t = Twist()
        t.linear.z = 0.0
        self._use_body_frame = True
        tol = self.t1_marker_center_tol

        if self.t1_marker_detected:
            gain = 0.3
            mx = 0.2
            t.linear.x = max(-mx, min(mx, -self.t1_marker_offset_y * gain))
            t.linear.y = max(-mx, min(mx, -self.t1_marker_offset * gain))
            log_info(f'T1 centering (red cross): ox={self.t1_marker_offset:.3f} oy={self.t1_marker_offset_y:.3f}', throttle=2.0)

            centered = abs(self.t1_marker_offset) < tol and abs(self.t1_marker_offset_y) < tol
            if centered:
                now = self.get_clock().now()
                if self.centering_on_t1_ok_time is None:
                    self.centering_on_t1_ok_time = now
                elif (now - self.centering_on_t1_ok_time).nanoseconds / 1e9 >= self.center_t1_hold_sec:
                    self.centered_on_t1_sent = True
                    self.centered_on_t1_pub.publish(Bool(data=True))
                    log_info(f'✓ Centered on delivery marker (red cross) ox={self.t1_marker_offset:.3f} oy={self.t1_marker_offset_y:.3f}')
            else:
                self.centering_on_t1_ok_time = None
        elif self.qr_below_detected:
            ox = self.qr_below_offset_x
            oy = self.qr_below_offset_y
            gain = 0.2
            mx = 0.15
            t.linear.x = max(-mx, min(mx, -oy * gain))
            t.linear.y = max(-mx, min(mx, -ox * gain))
            log_info(f'T1 approaching via QR (red cross not visible): ox={ox:.3f} oy={oy:.3f}', throttle=2.0)
            self.centering_on_t1_ok_time = None
        else:
            self.centering_on_t1_ok_time = None
            t.linear.x = 0.15
            ref = self._heading_reference
            if ref is not None:
                current_yaw = self._current_yaw_for_turn()
                yaw_err = ref - current_yaw
                while yaw_err > math.pi: yaw_err -= 2 * math.pi
                while yaw_err < -math.pi: yaw_err += 2 * math.pi
                t.angular.z = max(-0.5, min(0.5, yaw_err * 1.0))
        return t

    def _compute_line_centering(self, fwd_speed: float, lateral_gain: float = None,
                                yaw_scale: float = 1.0, lat_clamp: float = 0.5) -> 'Twist':
        """Lateral-dominant controller for street centering.

        For a downward-facing camera on a multirotor, crosstrack error must be
        corrected via LATERAL velocity (linear.y), NOT yaw rotation (angular.z).
        Yaw rotation only rotates the camera view without translating the drone,
        which causes the runaway oscillation seen in previous approaches.

        Controller structure:
        - PRIMARY: Lateral velocity proportional to offset (high gain).
        - SECONDARY: Very gentle yaw correction for heading drift (low gain).
        - HEADING HOLD: IMU-based yaw hold for straight segments.
        - D-term applied to lateral for oscillation damping."""
        t = Twist()
        t.linear.z = 0.0
        self._use_body_frame = True
        if not self.enable_line_following:
            t.linear.x = fwd_speed
            return t
        if lateral_gain is None:
            lateral_gain = self.line_lateral_gain

        abs_off = abs(self.line_offset)
        p_cmd = 0.0
        d_cmd = 0.0

        if self.line_detected and abs_off >= self.line_dead_zone:
            signed_offset = self.line_offset_sign * self.line_offset

            # --- PRIMARY: Lateral velocity for crosstrack correction ---
            lat_p = signed_offset * lateral_gain

            # D-term with low-pass filter (dampens lateral oscillation), normalized by dt
            now_t = time.time()
            dt = now_t - self._last_offset_time if self._last_offset_time else 0.033
            dt = max(0.005, min(dt, 0.5))
            self._last_offset_time = now_t
            raw_d = self.line_offset_sign * (self.line_offset - self.prev_line_offset) / dt * self.line_derivative_gain
            d_alpha = 0.3
            self._filtered_d_term = d_alpha * raw_d + (1.0 - d_alpha) * self._filtered_d_term
            d_cmd = self._filtered_d_term

            # I-term: accumulates offset over time for zero steady-state error
            i_cmd = 0.0
            if self.line_integral_gain > 0.0:
                self._integral_offset += signed_offset * dt
                i_max = 0.3 / max(self.line_integral_gain, 0.001)
                self._integral_offset = max(-i_max, min(i_max, self._integral_offset))
                i_cmd = self._integral_offset * self.line_integral_gain

            # Feedforward from line angle: anticipate curves
            angle_ff = 0.0
            if self.line_angle_gain > 0.0:
                ang_alpha = 0.3
                self._smoothed_line_angle = ang_alpha * self.line_angle + (1.0 - ang_alpha) * self._smoothed_line_angle
                angle_ff = self.line_offset_sign * self._smoothed_line_angle * self.line_angle_gain

            lat_cmd = lat_p + d_cmd + i_cmd + angle_ff
            t.linear.y = max(-lat_clamp, min(lat_clamp, lat_cmd))

            # --- SECONDARY: Very gentle yaw for heading drift ---
            yaw_cmd = signed_offset * self.line_centering_gain * yaw_scale
            yaw_cmd = max(-self.max_line_yaw_rate, min(self.max_line_yaw_rate, yaw_cmd))

            max_delta = 0.05
            prev = self._last_line_yaw_cmd
            if abs(yaw_cmd - prev) > max_delta:
                yaw_cmd = prev + max_delta * (1.0 if yaw_cmd > prev else -1.0)

            t.angular.z = yaw_cmd
            self._last_line_yaw_cmd = yaw_cmd
            self._update_heading_reference_safe()
            p_cmd = lat_p
        elif self.line_detected:
            self._update_heading_reference_safe()
            self._last_line_yaw_cmd *= 0.85
            t.angular.z = self._last_line_yaw_cmd
            self._filtered_d_term *= 0.8
            self._integral_offset *= 0.9
        else:
            self._last_line_yaw_cmd *= 0.85
            self._filtered_d_term *= 0.8
            self._integral_offset *= 0.8
            ref = self._heading_reference
            if ref is not None:
                current_yaw = self._current_yaw_for_turn()
                yaw_error = ref - current_yaw
                while yaw_error > math.pi: yaw_error -= 2 * math.pi
                while yaw_error < -math.pi: yaw_error += 2 * math.pi
                hold_cmd = max(-0.3, min(0.3, yaw_error * 0.8))
                t.angular.z = hold_cmd

        if self.line_detected and abs_off > self.line_dead_zone:
            ramp = min(1.0, (abs_off - self.line_dead_zone) /
                        max(0.01, self.line_slow_off_threshold - self.line_dead_zone))
            fwd_speed *= 1.0 - ramp * (1.0 - self.line_slow_when_off)

        t.linear.x = fwd_speed

        self._last_p_cmd = p_cmd
        self._last_d_cmd = d_cmd
        self._last_yaw_cmd = t.angular.z
        self._last_lat_cmd = t.linear.y
        return t

    def _velocity_moving_forward(self):
        if self._nav_startup_grace and self._nav_startup_time is not None:
            elapsed = (self.get_clock().now() - self._nav_startup_time).nanoseconds / 1e9
            min_grace = 1.5
            on_street = (elapsed >= min_grace
                         and self.line_detected
                         and abs(self.raw_line_offset) < self._NAV_STARTUP_MAX_OFFSET)
            if elapsed < self._NAV_STARTUP_GRACE_SEC and not on_street:
                t = Twist()
                t.linear.z = 0.0
                self._use_body_frame = True
                t.linear.x = self.line_speed * 0.7
                ref = self._heading_reference
                if ref is not None:
                    current_yaw = self._current_yaw_for_turn()
                    yaw_err = ref - current_yaw
                    while yaw_err > math.pi: yaw_err -= 2 * math.pi
                    while yaw_err < -math.pi: yaw_err += 2 * math.pi
                    t.angular.z = max(-0.5, min(0.5, yaw_err * 1.0))
                return t
            else:
                self._nav_startup_grace = False
                self.line_offset = 0.0
                self.prev_line_offset = 0.0
                self.raw_line_offset = 0.0
                self.line_angle = 0.0
                self._smoothed_line_angle = 0.0
                self._filtered_d_term = 0.0
                self._integral_offset = 0.0
                self._last_line_yaw_cmd = 0.0
                log_info(f'Startup grace ended (elapsed={elapsed:.1f}s, on_street={on_street})')

        if self.forward_after_turn_phase:
            t = Twist()
            t.linear.z = 0.0
            self._use_body_frame = True
            t.linear.x = self.line_speed * 0.8
            ref = self._heading_reference
            if ref is not None:
                current_yaw = self._current_yaw_for_turn()
                yaw_err = ref - current_yaw
                while yaw_err > math.pi: yaw_err -= 2 * math.pi
                while yaw_err < -math.pi: yaw_err += 2 * math.pi
                t.angular.z = max(-0.5, min(0.5, yaw_err * 1.0))
            return t
        fwd = self.line_speed * 0.9 if self.line_detected else self.line_speed * 0.7
        return self._compute_line_centering(fwd)

    def _velocity_backtracking_to_crossroad(self):
        """Maneuver back to the intersection pinpointed by the VLM. World Frame."""
        t = Twist()
        self._use_body_frame = False # Use World ENU for precise retracing
        
        if self.backtrack_target is None or self.current_pose is None:
            self.nav_state = NavigationState.LINE_FOLLOWING
            return t
            
        px = self.current_pose.pose.position.x
        py = self.current_pose.pose.position.y
        ix, iy = self.backtrack_target
        
        # Calculate error in world frame
        ex = ix - px
        ey = iy - py
        dist = math.hypot(ex, ey)
        
        # If reached target (with tight tolerance for intersections)
        if dist < 0.15: # Arrival threshold
            log_info(f"✓ Reached backtrack target ({ix:.1f}, {iy:.1f}). Proceeding with turn.")
            self.backtrack_target = None
            self.nav_state = NavigationState.TURNING_AT_CROSSROAD
            self.nav_state_pub.publish(String(data=self.nav_state.name))
            return t
            
        # P-control for velocity
        speed = self.backtrack_speed
        # Blend speed if very close to avoid oscillations
        if dist < 0.3:
            speed *= (dist / 0.3)
            
        # Velocity in World ENU (x=East, y=North)
        t.linear.x = speed * (ex / dist)
        t.linear.y = speed * (ey / dist)
        
        # Orient toward the re-traced target for visual feedback, or keep current yaw?
        # Better to keep current target yaw as rotation target to prepare for the turn.
        current_yaw = self.current_yaw
        yaw_err = self.target_yaw - current_yaw
        while yaw_err > math.pi: yaw_err -= 2*math.pi
        while yaw_err < -math.pi: yaw_err += 2*math.pi
        t.angular.z = max(-0.5, min(0.5, yaw_err * 0.8))
        
        return t

    def vlm_busy_callback(self, msg: Bool):
        self.vlm_busy = msg.data

    def vlm_copilot_callback(self, msg: String):
        """Callback for the VLM Visual Copilot JSON advice."""
        try:
            data = json.loads(msg.data)
            self.vlm_copilot_advice = data
            self.last_vlm_advice_time = time.time()
        except Exception as e:
            log_warn(f"Error parsing VLM Copilot advice: {e}")

    def _velocity_line_following(self):
        base_speed = self.line_speed if self.line_detected else self.line_speed * 0.5
        
        # ── VLM-Induced Slowdown ──
        # If the VLM is busy (thinking), slow down to minimize overshoot
        if self.vlm_busy and not self.is_baseline:
            base_speed *= 0.4
            log_info("VLM Busy: Slowing down...", throttle=2.0)
        
        # ── Proactive Slowdown (Paper Feature) ──
        # Slow down when approaching a grid point (multiple of 3.0m) 
        # to give the VLM more time to "think" as we approach a crossroad.
        if (self.enable_vlm_compensations and not self.is_baseline 
            and self.current_pose is not None):
            px = self.current_pose.pose.position.x
            py = self.current_pose.pose.position.y
            dist_to_grid_x = abs(px % 3.0)
            dist_to_grid_y = abs(py % 3.0)
            # If within 0.8m of ANY grid intersection point
            if (dist_to_grid_x < 0.8 or dist_to_grid_x > 2.2) and \
               (dist_to_grid_y < 0.8 or dist_to_grid_y > 2.2):
                base_speed *= 0.5 # Give the "Copilot" 2x more time at the intersection

        t = self._compute_line_centering(base_speed)

        # ── VLM Inference-Driven Guidance (Option 2) ──
        # If line is lost OR very uncertain, apply a bias from the VLM Advisor.
        # TTL increased to 10s for high-latency models like Llama 3.2 Vision
        if (self.enable_vlm_compensations and not self.is_baseline 
            and self.vlm_copilot_advice and (time.time() - self.last_vlm_advice_time) < 10.0):
            
            advice = self.vlm_copilot_advice.get("advice", "none")
            line_pos = self.vlm_copilot_advice.get("line_pos", "none")
            
            # Use lateral velocity bias if VLM says move!
            lateral_bias = 0.0
            if advice == "move_left" or line_pos == "right": 
                lateral_bias = -0.15 # Move left (negative y in body frame)
            elif advice == "move_right" or line_pos == "left":
                lateral_bias = 0.15  # Move right
                
            if not self.line_detected:
                # If blind, rely purely on VLM advice for lateral centering
                t.linear.y = lateral_bias
                t.linear.x = self.line_speed * 0.4 # Creep forward carefully
                log_info(f"VLM BLIND GUIDANCE: {advice}")
            else:
                # If we see the line, apply VLM as a small corrective bias
                t.linear.y += lateral_bias * 0.5

        return t

    def _velocity_turning_at_crossroad(self):
        """Pure yaw rotation to reach target_yaw. Body frame (only angular.z).
        Uses proportional control with a minimum speed to avoid stalling near target."""
        t = Twist()
        t.linear.x = t.linear.y = t.linear.z = 0.0
        self._use_body_frame = True
        current_yaw = self._current_yaw_for_turn()
        yaw_error = self.target_yaw - current_yaw
        while yaw_error > math.pi: yaw_error -= 2 * math.pi
        while yaw_error < -math.pi: yaw_error += 2 * math.pi
        if abs(yaw_error) < self.yaw_reached_threshold:
            self.nav_state = NavigationState.CENTERING_ON_CROSSROAD
            self.crossroad_center_ok_time = None
            self.crossroad_center_start_time = self.get_clock().now()
            self.line_offset = 0.0
            self.prev_line_offset = 0.0
            self.line_angle = 0.0
            self._smoothed_line_angle = 0.0
            self._filtered_d_term = 0.0
            self._integral_offset = 0.0
            self._last_line_yaw_cmd = 0.0
            self._heading_reference = self.target_yaw
            log_info(f'✓ Turn complete! Centering on crossroad, then forward {self.forward_after_turn_seconds}s (direction: {self.last_direction_from_qr})')
            self._nav_log('TURN_COMPLETE', direction=self.last_direction_from_qr, target_yaw_rad=round(self.target_yaw, 4), current_yaw_rad=round(current_yaw, 4), yaw_error_rad=round(yaw_error, 4), state_after='CENTERING_ON_CROSSROAD')
        else:
            raw_rate = yaw_error * 1.5
            min_rate = 0.2
            if 0 < abs(raw_rate) < min_rate:
                raw_rate = min_rate if raw_rate > 0 else -min_rate
            t.angular.z = max(-1.2, min(1.2, raw_rate))
        return t

    def _velocity_centering_on_crossroad(self):
        """Center drone at crossroad after turn. BODY frame.
        Priority: 1) QR visual centering, 2) line lateral centering, 3) slow forward creep.
        In body frame: linear.x=forward, linear.y=left(+)/right(-), angular.z=yaw."""
        t = Twist()
        t.linear.z = 0.0
        self._use_body_frame = True
        now = self.get_clock().now()
        elapsed = (now - self.crossroad_center_start_time).nanoseconds / 1e9 if self.crossroad_center_start_time else 0.0

        if elapsed >= self.crossroad_center_timeout:
            log_info(f'Centering timeout ({self.crossroad_center_timeout}s) - proceeding to MOVING_FORWARD')
            self._transition_to_moving_forward()
            return self._velocity_moving_forward()

        if self.qr_below_detected:
            ox = self.qr_below_offset_x
            oy = self.qr_below_offset_y
            t.linear.x = max(-0.15, min(0.15, -oy * 0.3))
            t.linear.y = max(-0.3, min(0.3, -ox * 0.5))

            if abs(ox) < self.crossroad_center_tol and abs(oy) < self.crossroad_center_tol:
                if self.crossroad_center_ok_time is None:
                    self.crossroad_center_ok_time = now
                elif (now - self.crossroad_center_ok_time).nanoseconds / 1e9 >= self.crossroad_center_hold_sec:
                    log_info(f'Centered on QR crossroad (offset: x={ox:.3f}, y={oy:.3f})')
                    self._transition_to_moving_forward()
                    return self._velocity_moving_forward()
            else:
                self.crossroad_center_ok_time = None
        elif self.line_detected:
            lateral = self.line_offset_sign * self.line_offset * 1.5
            t.linear.y = max(-0.5, min(0.5, lateral))
            yaw_cmd = self.line_offset_sign * self.line_offset * self.turn_speed * self.line_centering_gain * 0.5
            t.angular.z = max(-0.5, min(0.5, yaw_cmd))
            t.linear.x = 0.05
            if abs(self.line_offset) < self.crossroad_center_tol:
                if self.crossroad_center_ok_time is None:
                    self.crossroad_center_ok_time = now
                elif (now - self.crossroad_center_ok_time).nanoseconds / 1e9 >= self.crossroad_center_hold_sec:
                    log_info(f'Centered on line at crossroad (offset: {self.line_offset:.3f})')
                    self._transition_to_moving_forward()
                    return self._velocity_moving_forward()
            else:
                self.crossroad_center_ok_time = None
        else:
            self.crossroad_center_ok_time = None
            t.linear.x = 0.08
            ref = self._heading_reference
            if ref is not None:
                current_yaw = self._current_yaw_for_turn()
                yaw_err = ref - current_yaw
                while yaw_err > math.pi: yaw_err -= 2 * math.pi
                while yaw_err < -math.pi: yaw_err += 2 * math.pi
                t.angular.z = max(-0.5, min(0.5, yaw_err * 1.0))
        return t

    def _start_line_search(self):
        """Initialize line search pattern after turn."""
        self._line_search_start_time = self.get_clock().now()
        self._line_search_phase = 0  # 0: rotate left, 1: rotate right, 2: move forward
        self._line_search_last_switch = self.get_clock().now()
        log_info('Starting line search pattern')

    def _velocity_searching_for_line(self):
        """Search for line by rotating and moving forward. BODY frame.
        Returns to H after line_search_max_seconds if line is never found."""
        t = Twist()
        t.linear.z = 0.0
        self._use_body_frame = True
        
        if self.line_detected:
            log_info('Line found during search! Switching to LINE_FOLLOWING')
            self.nav_state = NavigationState.LINE_FOLLOWING
            return self._velocity_line_following()
        
        now = self.get_clock().now()
        total_elapsed = (now - self._line_search_start_time).nanoseconds / 1e9
        
        if total_elapsed >= self.line_search_max_seconds:
            log_warn(f'Line search timed out after {total_elapsed:.1f}s -> return to H')
            self._nav_log('RETURN_TO_H', reason='line_search_timeout', elapsed_sec=round(total_elapsed, 1))
            # self._start_return_to_base('line_search_timeout')
            log_warn('Line search timeout! (Autonomous safety return DISABLED)')
            return t
        
        cycle_elapsed = total_elapsed % 9.0
        
        if cycle_elapsed < 2.0:
            t.angular.z = 0.4
            t.linear.x = 0.1
            if self._line_search_phase != 0:
                log_info(f'Line search: rotating left (cycle {int(total_elapsed / 9) + 1}, {total_elapsed:.0f}s/{self.line_search_max_seconds:.0f}s)')
                self._line_search_phase = 0
        elif cycle_elapsed < 6.0:
            t.angular.z = -0.4
            t.linear.x = 0.1
            if self._line_search_phase != 1:
                log_info('Line search: rotating right')
                self._line_search_phase = 1
        else:
            t.angular.z = 0.0
            t.linear.x = 0.2
            if self._line_search_phase != 2:
                log_info('Line search: moving forward')
                self._line_search_phase = 2
        
        return t

    def _velocity_returning_to_base(self):
        """Return to base following crossroads in reverse with line following between them.
        Sub-states: fly_to_crossroad → turning → forward_after_turn → (next crossroad).
        Final segment flies to landing pad, then visual centering on H marker."""
        t = Twist()
        self._use_body_frame = True

        # Landing pad centering (activated when close to H)
        if self.centering_on_landing_pad:
            return self._velocity_return_centering_h(t)

        # Crossroad-based return
        if self.return_crossroads and self.return_crossroad_idx < len(self.return_crossroads):
            if self.return_phase == 'fly_to_crossroad':
                return self._velocity_return_fly_to_crossroad(t)
            elif self.return_phase == 'turning':
                return self._velocity_return_turning(t)
            elif self.return_phase == 'forward_after_turn':
                return self._velocity_return_forward_after_turn(t)

        # All crossroads done (or none saved): fly to landing pad
        return self._velocity_return_to_base_direct(t)

    def _velocity_return_centering_h(self, t):
        """Visual centering on landing pad H marker (body frame)."""
        if self.landing_pad_h_detected:
            t.linear.x = self.line_speed * 0.3
            yaw_cmd = -self.landing_pad_h_offset * self.turn_speed * self.line_centering_gain * 1.5
            t.angular.z = max(-self.max_line_yaw_rate, min(self.max_line_yaw_rate, yaw_cmd))
            t.linear.y = -self.landing_pad_h_offset * self.line_speed * 0.3
            if abs(self.landing_pad_h_offset) < self.landing_pad_h_center_tol:
                now = self.get_clock().now()
                if self.centering_on_landing_pad_ok_time is None:
                    self.centering_on_landing_pad_ok_time = now
                elif (now - self.centering_on_landing_pad_ok_time).nanoseconds / 1e9 >= self.center_t1_hold_sec:
                    log_info(f'✓ Centered on landing pad H (offset: {self.landing_pad_h_offset:.3f}) - ready for landing')
                    self._nav_log('CENTERED_ON_LANDING_PAD', marker_offset=round(self.landing_pad_h_offset, 3))
                    self.nav_state = NavigationState.IDLE
                    self.is_navigating = False
                    self.return_to_h_pub.publish(Bool(data=True))
            else:
                self.centering_on_landing_pad_ok_time = None
            t.linear.z = 0.0
        else:
            self.centering_on_landing_pad_ok_time = None
            if self.current_pose is not None:
                px = self.current_pose.pose.position.x
                py = self.current_pose.pose.position.y
                dx = self.landing_pad_x - px
                dy = self.landing_pad_y - py
                d = math.hypot(dx, dy)
                if d > 0.1:
                    yaw_to = math.atan2(dy, dx)
                    cy = self._current_yaw_for_turn()
                    ye = yaw_to - cy
                    while ye > math.pi: ye -= 2 * math.pi
                    while ye < -math.pi: ye += 2 * math.pi
                    approach_speed = min(self.line_speed * 0.5, max(0.1, d * 0.25))
                    t.linear.x = approach_speed
                    t.angular.z = max(-0.5, min(0.5, ye * 0.8))
                else:
                    self.centering_on_landing_pad = False
            t.linear.z = 0.0
        return t

    def _velocity_return_fly_to_crossroad(self, t):
        """Fly toward the current return crossroad in two phases:
        Far (>1.0m): line following or heading hold to stay on the street.
        Close (<=1.0m): fly directly toward the crossroad position so the
        drone arrives at the exact intersection (<0.3m) before turning.
        Includes overshoot detection: if distance was <0.5m and starts
        increasing, declare reached to prevent flying past."""
        if self.current_pose is None:
            return t
        cx = self.return_crossroads[self.return_crossroad_idx]
        wp_x, wp_y = cx[0], cx[1]
        px = self.current_pose.pose.position.x
        py = self.current_pose.pose.position.y
        dist = math.hypot(wp_x - px, wp_y - py)

        self.return_min_dist = min(self.return_min_dist, dist)

        overshot = self.return_min_dist < 0.4 and dist > self.return_min_dist + 0.12
        if dist < 0.25 or overshot:
            if overshot and dist >= 0.3:
                log_warn(
                    f'⚠ Overshoot detected at crossroad {self.return_crossroad_idx + 1} '
                    f'(min_dist={self.return_min_dist:.2f}m, now={dist:.2f}m)'
                )
            log_info(
                f'✓ Reached return crossroad {self.return_crossroad_idx + 1}/'
                f'{len(self.return_crossroads)} ({wp_x:.2f},{wp_y:.2f})'
            )
            self.return_phase = 'turning'
            self.return_turn_start_time = self.get_clock().now()
            entry_yaw = cx[3]
            self.return_target_yaw = entry_yaw + math.pi
            while self.return_target_yaw > math.pi: self.return_target_yaw -= 2 * math.pi
            while self.return_target_yaw < -math.pi: self.return_target_yaw += 2 * math.pi
            log_info(f'Turning to return heading {math.degrees(self.return_target_yaw):.0f}°')
            return t

        ret_speed = self.line_speed * self.return_speed_factor

        # --- Far phase (>1.0m): line following or direct aim ---
        if dist > 1.0:
            if self.line_detected:
                return self._compute_line_centering(ret_speed)

            yaw_to = math.atan2(wp_y - py, wp_x - px)
            current_yaw = self._current_yaw_for_turn()
            yaw_err = yaw_to - current_yaw
            while yaw_err > math.pi: yaw_err -= 2 * math.pi
            while yaw_err < -math.pi: yaw_err += 2 * math.pi
            t.linear.x = ret_speed * 0.8
            t.angular.z = max(-0.4, min(0.4, yaw_err * 0.8))
            t.linear.z = 0.0
            return t

        # --- Close phase (<=1.0m): slow down to converge accurately ---
        close_speed = ret_speed * 0.6
        if self.line_detected and dist > 0.35:
            return self._compute_line_centering(close_speed)

        return self._fly_toward_point(t, wp_x, wp_y)

    def _velocity_return_turning(self, t):
        """Pure yaw rotation at return crossroad to face the return direction."""
        current_yaw = self._current_yaw_for_turn()
        yaw_error = self.return_target_yaw - current_yaw
        while yaw_error > math.pi: yaw_error -= 2 * math.pi
        while yaw_error < -math.pi: yaw_error += 2 * math.pi

        if abs(yaw_error) < self.yaw_reached_threshold:
            log_info(
                f'✓ Return turn complete at crossroad {self.return_crossroad_idx + 1} '
                f'(yaw={math.degrees(current_yaw):.0f}°)'
            )
            self.return_phase = 'forward_after_turn'
            self.return_forward_start = self.get_clock().now()
            self.return_heading_ref = self.return_target_yaw
            self._heading_reference = self.return_target_yaw
            self.line_offset = 0.0
            self.prev_line_offset = 0.0
            self.line_angle = 0.0
            self._smoothed_line_angle = 0.0
            self._filtered_d_term = 0.0
            self._integral_offset = 0.0
            self._last_line_yaw_cmd = 0.0
            return t

        elapsed = (self.get_clock().now() - self.return_turn_start_time).nanoseconds / 1e9
        if elapsed > 10.0:
            log_warn(f'Return turn timeout ({elapsed:.1f}s, err={math.degrees(yaw_error):.1f}°) - proceeding')
            self.return_phase = 'forward_after_turn'
            self.return_forward_start = self.get_clock().now()
            self.return_heading_ref = current_yaw
            self._heading_reference = current_yaw
            return t

        raw_rate = yaw_error * self.return_turn_gain
        min_rate = 0.15
        if 0 < abs(raw_rate) < min_rate:
            raw_rate = min_rate if raw_rate > 0 else -min_rate
        t.angular.z = max(-self.return_turn_max_rate, min(self.return_turn_max_rate, raw_rate))
        t.linear.z = 0.0
        return t

    def _velocity_return_forward_after_turn(self, t):
        """Brief forward movement after return turn, then advance to next crossroad."""
        elapsed = (self.get_clock().now() - self.return_forward_start).nanoseconds / 1e9

        if elapsed > self.return_fwd_after_turn_sec:
            self.return_crossroad_idx += 1
            self.return_phase = 'fly_to_crossroad'
            self.return_min_dist = float('inf')
            self.line_offset = 0.0
            self.prev_line_offset = 0.0
            self._filtered_d_term = 0.0
            self._integral_offset = 0.0
            self._smoothed_line_angle = 0.0
            self._last_line_yaw_cmd = 0.0
            if self.return_crossroad_idx >= len(self.return_crossroads):
                log_info('✓ All return crossroads done — flying to landing pad')
            else:
                cx = self.return_crossroads[self.return_crossroad_idx]
                log_info(
                    f'Flying to return crossroad {self.return_crossroad_idx + 1}/'
                    f'{len(self.return_crossroads)} ({cx[0]:.2f},{cx[1]:.2f})'
                )
            return t

        ret_speed = self.line_speed * self.return_speed_factor
        if self.line_detected:
            return self._compute_line_centering(ret_speed)

        # Heading hold when line not visible
        t.linear.x = ret_speed * 0.8
        ref = self.return_heading_ref
        current_yaw = self._current_yaw_for_turn()
        yaw_err = ref - current_yaw
        while yaw_err > math.pi: yaw_err -= 2 * math.pi
        while yaw_err < -math.pi: yaw_err += 2 * math.pi
        t.angular.z = max(-0.4, min(0.4, yaw_err * 0.8))
        t.linear.z = 0.0
        return t

    def _fly_toward_point(self, t, target_x, target_y):
        """Body-frame navigation toward a world point: yaw toward it + forward."""
        if self.current_pose is None:
            return t
        px = self.current_pose.pose.position.x
        py = self.current_pose.pose.position.y
        pz = self.current_pose.pose.position.z
        if not (math.isfinite(px) and math.isfinite(py) and math.isfinite(pz)):
            return t
        dx = target_x - px
        dy = target_y - py
        dist_xy = math.hypot(dx, dy)
        if not math.isfinite(dist_xy) or dist_xy < 1e-6:
            return t
        is_returning = self.nav_state == NavigationState.RETURNING_TO_BASE
        max_speed = self.line_speed * (self.return_speed_factor if is_returning else 1.0)
        yaw_to = math.atan2(dy, dx)
        cy = self._current_yaw_for_turn()
        yaw_error = yaw_to - cy
        while yaw_error > math.pi: yaw_error -= 2 * math.pi
        while yaw_error < -math.pi: yaw_error += 2 * math.pi
        if abs(yaw_error) > 0.25:
            t.angular.z = yaw_error * (self.return_turn_gain if is_returning else 1.5)
        else:
            gain = 0.3 if dist_xy < 2.0 else 0.45
            speed = min(max_speed, max(0.06, dist_xy * gain))
            t.linear.x = speed
            t.angular.z = yaw_error * 0.5
        t.linear.z = 0.0 if pz > self.min_nav_altitude else 0.4
        return t

    def _velocity_return_to_base_direct(self, t):
        if self.current_pose is None:
            return t
        px = self.current_pose.pose.position.x
        py = self.current_pose.pose.position.y
        dx = self.landing_pad_x - px
        dy = self.landing_pad_y - py
        dist_xy = math.hypot(dx, dy)
        if not math.isfinite(dist_xy) or dist_xy < 1e-6:
            return t
        if dist_xy < self.waypoint_reached_distance:
            if not self.centering_on_landing_pad:
                log_info('✓ Reached base position - starting centering on landing pad H marker')
                self.centering_on_landing_pad = True
            elif self.centering_on_landing_pad_ok_time is not None:
                now = self.get_clock().now()
                if (now - self.centering_on_landing_pad_ok_time).nanoseconds / 1e9 >= self.center_t1_hold_sec:
                    self.nav_state = NavigationState.IDLE
                    self.is_navigating = False
                    self.return_to_h_pub.publish(Bool(data=True))
                    log_info('✓ Reached base (landing pad) - centered and ready for landing')
            return t
        return self._fly_toward_point(t, self.landing_pad_x, self.landing_pad_y)


    def _velocity_by_nav_state(self):
        """Despacho único por estado: devuelve Twist según nav_state."""
        if self.nav_state == NavigationState.MOVING_FORWARD:
            return self._velocity_moving_forward()
        if self.nav_state == NavigationState.LINE_FOLLOWING:
            return self._velocity_line_following()
        if self.nav_state == NavigationState.TURNING_AT_CROSSROAD:
            return self._velocity_turning_at_crossroad()
        if self.nav_state == NavigationState.CENTERING_ON_CROSSROAD:
            return self._velocity_centering_on_crossroad()
        if self.nav_state == NavigationState.SEARCHING_FOR_LINE:
            return self._velocity_searching_for_line()
        if self.nav_state == NavigationState.RETURNING_TO_BASE:
            return self._velocity_returning_to_base()
        if self.nav_state == NavigationState.BACKTRACKING_TO_CROSSROAD:
            return self._velocity_backtracking_to_crossroad()
        return Twist()

    def compute_velocity(self):
        """Compute velocity command based on current state and vision detections."""
        if not self.is_navigating:
            return
        
        # Check if we're close to landing pad and should start centering
        if self.nav_state == NavigationState.RETURNING_TO_BASE and self.current_pose is not None:
            px = self.current_pose.pose.position.x
            py = self.current_pose.pose.position.y
            if math.isfinite(px) and math.isfinite(py):
                dx = self.landing_pad_x - px
                dy = self.landing_pad_y - py
                dist_to_pad = math.hypot(dx, dy)
                if dist_to_pad < self.landing_pad_approach_dist:
                    self.centering_on_landing_pad = True
                else:
                    self.centering_on_landing_pad = False
                    self.centering_on_landing_pad_ok_time = None
            else:
                self.centering_on_landing_pad = False
                self.centering_on_landing_pad_ok_time = None

        # Off path: trigger return to H if (1) line lost too long, (2) offset too large too long, or (3) too far from base
        now = self.get_clock().now()
        in_nav = self.is_navigating and self.nav_state in (
            NavigationState.MOVING_FORWARD,
            NavigationState.LINE_FOLLOWING,
            NavigationState.CENTERING_ON_CROSSROAD,
        ) and not self.return_to_h_sent

        # (3) Position safety: outside arena box or too far from base -> return to H
        if in_nav and self.current_pose is not None:
            px = self.current_pose.pose.position.x
            py = self.current_pose.pose.position.y
            if math.isfinite(px) and math.isfinite(py):
                # (3a) Outside arena bounds - only if bounds are configured (all non-zero)
                arena_configured = (self.arena_x_min != 0.0 or self.arena_x_max != 0.0
                                    or self.arena_y_min != 0.0 or self.arena_y_max != 0.0)
                if arena_configured:
                    if px < self.arena_x_min or px > self.arena_x_max or py < self.arena_y_min or py > self.arena_y_max:
                        log_warn(
                            f'Outside arena (pos=({px:.1f},{py:.1f}) not in [{self.arena_x_min},{self.arena_x_max}]x[{self.arena_y_min},{self.arena_y_max}]) -> return to H'
                        )
                        self._nav_log('RETURN_TO_H', reason='outside_arena', px=round(px, 1), py=round(py, 1))
                        self._nav_log('RETURN_TO_BASE_DISABLED', reason='outside_arena', px=round(px, 1), py=round(py, 1))
                        # self._start_return_to_base('outside_arena')
                        log_warn('Outside arena! (Autonomous safety return DISABLED)')
                        return
                # (3b) Too far from base (Euclidean distance) - always active
                dist_from_base = math.hypot(px - self.landing_pad_x, py - self.landing_pad_y)
                if dist_from_base > self.max_distance_from_base:
                    log_warn(
                        f'Too far from base ({dist_from_base:.1f}m > {self.max_distance_from_base}m) -> return to H'
                    )
                    self._nav_log('RETURN_TO_H', reason='out_of_bounds', dist_from_base=round(dist_from_base, 1), limit=round(self.max_distance_from_base, 1))
                    self._nav_log('RETURN_TO_BASE_DISABLED', reason='out_of_bounds', dist_from_base=round(dist_from_base, 1), limit=round(self.max_distance_from_base, 1))
                    # self._start_return_to_base('out_of_bounds')
                    log_warn('Too far from base! (Autonomous safety return DISABLED)')
                    return

        in_nav_line = self.is_navigating and self.nav_state in (
            NavigationState.MOVING_FORWARD,
            NavigationState.LINE_FOLLOWING,
        ) and not self.return_to_h_sent and not self.forward_after_turn_phase

        if self.line_detected:
            if self._line_confirm_start is None:
                self._line_confirm_start = now
            confirm_elapsed = (now - self._line_confirm_start).nanoseconds / 1e9
            if confirm_elapsed >= 0.33:
                self.off_path_start_time = None
            if abs(self.line_offset) > self.off_path_offset_threshold and in_nav_line:
                if self.off_path_offset_start_time is None:
                    self.off_path_offset_start_time = now
                else:
                    elapsed = (now - self.off_path_offset_start_time).nanoseconds / 1e9
                    if elapsed >= self.off_path_return_seconds:
                        log_warn(
                            f'Offset too large ({self.line_offset:.2f}) for {elapsed:.1f}s -> return to H'
                        )
                        self._nav_log('RETURN_TO_H', reason='offset_too_large', line_offset=round(self.line_offset, 3), elapsed_sec=round(elapsed, 1))
                        self._nav_log('RETURN_TO_BASE_DISABLED', reason='offset_too_large', line_offset=round(self.line_offset, 3), elapsed_sec=round(elapsed, 1))
                        # self._start_return_to_base('offset_too_large')
                        log_warn('Offset too large! (Autonomous safety return DISABLED)')
            else:
                self.off_path_offset_start_time = None
        else:
            self._line_confirm_start = None
            self.off_path_offset_start_time = None
            if in_nav_line and self.ever_detected_line:
                if self.off_path_start_time is None:
                    self.off_path_start_time = now
                else:
                    elapsed = (now - self.off_path_start_time).nanoseconds / 1e9
                    if elapsed >= self.off_path_return_seconds:
                        if self._near_any_target(radius=5.0):
                            log_info(
                                f'Line lost {elapsed:.1f}s but near target — keeping heading hold',
                                throttle=3.0,
                            )
                        else:
                            log_warn(
                                f'Line lost for {elapsed:.1f}s (>{self.off_path_return_seconds}s) -> return to H'
                            )
                            self._nav_log('RETURN_TO_H', reason='line_lost', elapsed_sec=round(elapsed, 1))
                            self._nav_log('RETURN_TO_BASE_DISABLED', reason='line_lost', elapsed_sec=round(elapsed, 1))
                            # self._start_return_to_base('line_lost')
                            log_warn('Line lost! (Autonomous safety return DISABLED)')

        # If approaching delivery marker and red cross is visible, trigger target_reached
        if (self._approaching_delivery and self.t1_marker_detected
                and self.nav_state in (NavigationState.LINE_FOLLOWING,
                                       NavigationState.MOVING_FORWARD)):
            tid = self._approaching_delivery_target_id
            log_info(f'★ DELIVERY MARKER (red cross) FOUND for Target {tid} — triggering target_reached ★')
            self._approaching_delivery = False
            self._nav_log('TARGET_REACHED', target_id=tid)
            self.nav_state = NavigationState.IDLE
            msg_reached = Int32()
            msg_reached.data = tid
            self.target_reached_pub.publish(msg_reached)
            self.current_target_index = min(3, tid)

        # QR Fallback: proximity-based target detection (any active nav state)
        fb_active_states = (NavigationState.LINE_FOLLOWING, NavigationState.MOVING_FORWARD,
                            NavigationState.SEARCHING_FOR_LINE, NavigationState.CENTERING_ON_CROSSROAD,
                            NavigationState.RETURNING_TO_BASE)
        if (self.qr_fallback_enabled and self.is_navigating and not self.return_to_h_sent
                and self.nav_state in fb_active_states):
            fb_tid = self._check_fallback_proximity()
            if fb_tid > 0 and fb_tid not in self.targets_reached:
                log_info(f'★ QR_FALLBACK: Target {fb_tid} reached by proximity ★')
                self._fb_target_reached_set.add(fb_tid)
                self.targets_reached.add(fb_tid)
                self._nav_log('FALLBACK_TARGET_REACHED', target_id=fb_tid)
                self.nav_state = NavigationState.IDLE
                msg_reached = Int32()
                msg_reached.data = fb_tid
                self.target_reached_pub.publish(msg_reached)
                self.current_target_index = min(3, fb_tid)
                return

        # Safety: stop if pose is stale (VIO died, camera disconnected, etc.)
        pose_age = time.time() - self._last_pose_update_time
        if pose_age > 3.0 and self.is_navigating:
            new_twist = Twist()
            if int(pose_age) % 3 == 0:
                log_warn(f'Pose stale ({pose_age:.1f}s) - holding zero velocity')
            self.current_twist = self._sanitize_twist(new_twist)
            return

        # Velocity: gate maneuver takes priority, then T1 centering, then normal nav
        if self.gate_active and self.gate_maneuver:
            if self.nav_state in (NavigationState.TURNING_AT_CROSSROAD, NavigationState.CENTERING_ON_CROSSROAD):
                new_twist = self._velocity_by_nav_state()
                if self.current_pose is not None:
                    current_alt = self.current_pose.pose.position.z
                    if self.gate_maneuver == 'fly_through':
                        target_alt = self.gate_fly_through_target_alt
                        alt_err = target_alt - current_alt
                        new_twist.linear.z = max(-0.3, min(0.3, alt_err * 1.0))
                    elif self.gate_maneuver == 'fly_over':
                        target_alt = self.gate_alt_before + self.gate_fly_over_extra_alt
                        alt_err = target_alt - current_alt
                        new_twist.linear.z = max(-0.5, min(0.5, alt_err * 1.0))
            else:
                new_twist = self._velocity_gate_maneuver()
        elif self.centering_on_t1 and not self.centered_on_t1_sent:
            new_twist = self._velocity_centering_t1()
        else:
            new_twist = self._velocity_by_nav_state()

        # Active altitude maintenance (skip during gate maneuvers which control z)
        if not self.gate_active and self.current_pose is not None:
            current_alt = self.current_pose.pose.position.z
            if math.isfinite(current_alt) and self.nav_state in (
                NavigationState.LINE_FOLLOWING, NavigationState.MOVING_FORWARD,
                NavigationState.TURNING_AT_CROSSROAD, NavigationState.CENTERING_ON_CROSSROAD,
                NavigationState.SEARCHING_FOR_LINE, NavigationState.RETURNING_TO_BASE,
            ):
                effective_target = self.target_altitude
                alt_error = effective_target - current_alt
                if abs(alt_error) > 0.03:
                    alt_correction = max(-0.5, min(0.5, alt_error * self.altitude_gain))
                    new_twist.linear.z = alt_correction
                    if abs(alt_error) > 0.5:
                        log_warn(
                            f'Altitude: {current_alt:.2f}m -> {effective_target:.1f}m (err={alt_error:+.2f})',
                            throttle=2.0
                        )
                if current_alt < self.min_nav_altitude:
                    new_twist.linear.z = max(new_twist.linear.z, 0.4)

        # Sanitize to avoid PX4 "invalid setpoint" / blind land failsafe
        self.current_twist = self._sanitize_twist(new_twist)
        self.line_offset = self._sanitize_offset(self.line_offset)
        self.last_valid_offset = self._sanitize_offset(self.last_valid_offset)

        # Periodic diagnostic log during active line following
        if self.nav_state in (NavigationState.MOVING_FORWARD, NavigationState.LINE_FOLLOWING,
                              NavigationState.CENTERING_ON_CROSSROAD, NavigationState.TURNING_AT_CROSSROAD):
            t = self.current_twist
            phase = 'post-turn' if self.forward_after_turn_phase else 'normal'
            cur_yaw = self._current_yaw_for_turn()
            # Show body-frame cmd and what it converts to in world
            world = self._body_to_world_twist(t) if self._use_body_frame else t
            pos_str = ''
            alt_str = ''
            if self.current_pose is not None:
                px = self.current_pose.pose.position.x
                py = self.current_pose.pose.position.y
                pz = self.current_pose.pose.position.z
                pos_str = f' pos=({px:.1f},{py:.1f})'
                alt_str = f' alt={pz:.1f}m'
            href_str = ''
            if self._heading_reference is not None:
                href_str = f' hold={math.degrees(self._heading_reference):.0f}°'
            log_info(
                f'[DIAG] {self.nav_state.name}({phase}) det={self.line_detected} '
                f'raw={self.raw_line_offset:+.3f} smooth={self.line_offset:+.3f} ang={self.line_angle:+.3f} '
                f'P={self._last_p_cmd:+.3f} D={self._last_d_cmd:+.3f} '
                f'body=({t.linear.x:.2f},{t.linear.y:.2f},{t.linear.z:+.2f}) '
                f'yaw_r={t.angular.z:.2f} yaw={math.degrees(cur_yaw):.0f}°{href_str}{pos_str}{alt_str}',
                throttle=0.5
            )
            debug_msg = String()
            debug_msg.data = (
                f'raw={self.raw_line_offset:+.4f}|'
                f'smooth={self.line_offset:+.4f}|'
                f'prev={self.prev_line_offset:+.4f}|'
                f'P={self._last_p_cmd:+.4f}|'
                f'D={self._last_d_cmd:+.4f}|'
                f'yaw={self._last_yaw_cmd:+.4f}|'
                f'lat={self._last_lat_cmd:+.4f}|'
                f'fwd={t.linear.x:.3f}|'
                f'det={1 if self.line_detected else 0}|'
                f'gate={1 if self.gate_active else 0}'
            )
            self.line_debug_pub.publish(debug_msg)
    
    def _save_waypoint_periodic(self):
        """Periodically save waypoints during navigation."""
        if not self.is_navigating:
            return
        if self.nav_state not in (NavigationState.LINE_FOLLOWING, NavigationState.MOVING_FORWARD):
            return
        if self.current_pose is None:
            return
        px = self.current_pose.pose.position.x
        py = self.current_pose.pose.position.y
        pz = self.current_pose.pose.position.z
        if math.isfinite(px) and math.isfinite(py) and math.isfinite(pz):
            self._save_waypoint(px, py, pz, 'PERIODIC')

    def _sanitize_twist(self, t: Twist) -> Twist:
        """Ensure no NaN/Inf and clamp to safe limits to avoid PX4 'invalid setpoint' failsafe."""
        out = Twist()
        for attr in ('x', 'y', 'z'):
            v = getattr(t.linear, attr)
            if not math.isfinite(v):
                v = 0.0
            setattr(out.linear, attr, max(-self.twist_linear_max, min(self.twist_linear_max, float(v))))
        for attr in ('x', 'y', 'z'):
            v = getattr(t.angular, attr)
            if not math.isfinite(v):
                v = 0.0
            setattr(out.angular, attr, max(-self.twist_angular_max, min(self.twist_angular_max, float(v))))
        return out

    def _update_heading_reference_safe(self):
        """Update heading reference with rate limiting to prevent spiral after collisions.
        Max 0.15 rad (~8.6°) change per call; rejects sudden yaw jumps from EKF disturbances."""
        new_ref = self._current_yaw_for_turn()
        if self._heading_reference is None:
            self._heading_reference = new_ref
            return
        delta = new_ref - self._heading_reference
        while delta > math.pi: delta -= 2 * math.pi
        while delta < -math.pi: delta += 2 * math.pi
        max_heading_delta = 0.15
        if abs(delta) > max_heading_delta:
            self._heading_reference += max_heading_delta * (1.0 if delta > 0 else -1.0)
            while self._heading_reference > math.pi: self._heading_reference -= 2 * math.pi
            while self._heading_reference < -math.pi: self._heading_reference += 2 * math.pi
        else:
            self._heading_reference = new_ref

    def _current_yaw_for_turn(self) -> float:
        """Return current yaw in the same frame as target_yaw (matches local_position_frame)."""
        y = self.current_yaw if math.isfinite(self.current_yaw) else 0.0
        need_convert = (
            (self.local_position_frame == 'ned' and self.pose_yaw_enu) or
            (self.local_position_frame == 'enu' and not self.pose_yaw_enu)
        )
        if need_convert:
            y = math.pi / 2 - y
            while y > math.pi:
                y -= 2 * math.pi
            while y < -math.pi:
                y += 2 * math.pi
        return y

    def _forward_velocity_enu(self, speed: float) -> tuple:
        """Velocity (vx_East, vy_North) in world ENU for 'forward' in direction target_yaw."""
        yaw = self.target_yaw if math.isfinite(self.target_yaw) else 0.0
        spd = float(speed) if math.isfinite(speed) else 0.0
        if self.local_position_frame == 'ned':
            # NED yaw: 0=N, pi/2=E -> ENU unit: N=(0,1), E=(1,0) so vx=speed*sin(yaw), vy=speed*cos(yaw)
            vx = spd * math.sin(yaw)
            vy = spd * math.cos(yaw)
        else:
            # ENU yaw: 0=E, pi/2=N -> vx=speed*cos(yaw), vy=speed*sin(yaw)
            vx = spd * math.cos(yaw)
            vy = spd * math.sin(yaw)
        return (vx, vy)

    def _world_velocity_to_cmd_vel(self, vx_east: float, vy_north: float) -> tuple:
        """Map (East, North) to Twist linear.x, linear.y.
        MAVROS cmd_vel_unstamped Twist is LOCAL ENU: linear.x=East, linear.y=North.
        When cmd_vel_ned_axes=True (legacy), swaps to NED ordering (x=North, y=East)."""
        if self.cmd_vel_ned_axes:
            return (float(vy_north), float(vx_east))  # (North, East) - WRONG for MAVROS ENU
        return (float(vx_east), float(vy_north))     # (East, North) - correct for MAVROS ENU

    def _sanitize_offset(self, v) -> float:
        """Keep offset finite and in [-1, 1] to avoid NaN/Inf in velocity commands."""
        if v is None or not math.isfinite(v):
            return 0.0
        return max(-1.0, min(1.0, float(v)))

    def _body_to_world_twist(self, t: Twist) -> Twist:
        """Rotate body-frame Twist (forward,left,up) to world ENU (east,north,up) using current_yaw.
        angular.z (yaw_rate) and linear.z (climb) are the same in both frames."""
        yaw = self._current_yaw_for_turn()
        cos_y = math.cos(yaw)
        sin_y = math.sin(yaw)
        out = Twist()
        out.linear.x = t.linear.x * cos_y - t.linear.y * sin_y   # East
        out.linear.y = t.linear.x * sin_y + t.linear.y * cos_y   # North
        out.linear.z = t.linear.z
        out.angular.z = t.angular.z
        return out

    def _effective_nav_state_name(self) -> str:
        """Map RETURNING_TO_BASE sub-phases to their equivalent normal states so
        the mission_manager applies correct position anchoring during return turns."""
        if self.nav_state == NavigationState.RETURNING_TO_BASE:
            if self.return_phase == 'turning':
                return 'TURNING_AT_CROSSROAD'
            if self.return_phase == 'forward_after_turn':
                return 'MOVING_FORWARD'
        return self.nav_state.name

    def publish_velocity(self):
        """Constant rate publisher for OFFBOARD stability."""
        self.nav_state_pub.publish(String(data=self._effective_nav_state_name()))
        self.nav_direction_pub.publish(String(data=self.last_direction_from_qr))
        self.nav_mission_pub.publish(String(data=f"M{self.current_target_index + 1}"))
        if not self.mission_started:
            return
        if not self.is_navigating:
            return
        t = self._sanitize_twist(self.current_twist)
        t = self._apply_depth_avoidance(t)
        if self._use_body_frame:
            t = self._body_to_world_twist(t)
        self.cmd_vel_pub.publish(t)

    def _apply_depth_avoidance(self, t: Twist) -> Twist:
        """Modulate velocity with depth-based obstacle avoidance when active."""
        if not self.depth_avoidance_enabled:
            return t
        if self.gate_active:
            return t
        age = time.time() - self._depth_last_update
        if age > self._depth_timeout or self._depth_last_update == 0.0:
            return t

        gate_approaching = self.gate_phase == 'approaching'

        if self._depth_forward_scale < 1.0:
            t.linear.x *= self._depth_forward_scale
        if abs(self._depth_lateral_cmd) > 0.01:
            t.linear.y += self._depth_lateral_cmd
        if abs(self._depth_climb_cmd) > 0.01 and not gate_approaching:
            t.linear.z += self._depth_climb_cmd
            log_info(
                f'DEPTH_AVOID: scale={self._depth_forward_scale:.2f} '
                f'lat={self._depth_lateral_cmd:.2f} climb={self._depth_climb_cmd:.2f}',
                throttle=2.0
            )
        return t




    def _transition_to_moving_forward(self):
        """Transition from centering to MOVING_FORWARD, then after forward_after_turn_seconds to LINE_FOLLOWING."""
        self.nav_state = NavigationState.MOVING_FORWARD
        self.forward_after_turn_phase = True
        self._use_body_frame = True
        # Reset off-path timers so post-turn forward phase starts clean
        self.off_path_start_time = None
        self.off_path_offset_start_time = None
        self._consecutive_det_true = 0
        self._last_line_yaw_cmd = 0.0
        t = Twist()
        t.linear.x = float(self.line_speed * 0.15)
        self.current_twist = t
        if self.forward_after_turn_timer is not None:
            self.forward_after_turn_timer.cancel()
        self.forward_after_turn_timer = self.create_timer(
            self.forward_after_turn_seconds,
            self._on_forward_after_turn_done
        )
        log_info(
            f'Moving forward {self.forward_after_turn_seconds}s with heading hold (direction {self.last_direction_from_qr}), then LINE_FOLLOWING'
        )
        self._nav_log('CENTERING_DONE', direction=self.last_direction_from_qr, state_after='MOVING_FORWARD')

    def _on_forward_after_turn_done(self):
        """After going straight post-turn: switch to line follower or start searching."""
        if self.forward_after_turn_timer is not None:
            self.forward_after_turn_timer.cancel()
            self.forward_after_turn_timer = None
        self.forward_after_turn_phase = False
        self._penalty_grace_until = time.time() + 3.0
        # Keep line_offset/raw_line_offset as-is (continuously updated by callbacks
        # during the forward phase). Only equalize prev to avoid a D-term spike on
        # the first LINE_FOLLOWING frame.
        self.prev_line_offset = self.line_offset
        self._filtered_d_term = 0.0
        self._integral_offset = 0.0
        self._smoothed_line_angle = 0.0
        self._last_line_yaw_cmd = 0.0
        
        if not self.line_detected:
            log_info('Line not found after turn - starting search')
            self.nav_state = NavigationState.SEARCHING_FOR_LINE
            self._start_line_search()
        else:
            self.nav_state = NavigationState.LINE_FOLLOWING
            log_info(
                f'Resuming LINE_FOLLOWING (direction from QR: {self.last_direction_from_qr}), advancing at {self.line_speed} m/s'
            )
        self._nav_log('FORWARD_AFTER_TURN_DONE', direction=self.last_direction_from_qr, state_after=self.nav_state.name)

    def _save_waypoint(self, x: float, y: float, z: float, label: str = ''):
        """Save a waypoint (x, y, z in NED frame) with optional label."""
        self.waypoints.append((x, y, z))
        log_info(f'Waypoint saved: ({x:.2f}, {y:.2f}, {z:.2f}) [{label}] - Total: {len(self.waypoints)}')
        self._nav_log('WAYPOINT_SAVED', wp_x=round(x, 2), wp_y=round(y, 2), wp_z=round(z, 2), label=label, total=len(self.waypoints))
    
    def _start_return_to_base(self, reason: str):
        """Start autonomous return to base following crossroads in reverse order."""
        if self.return_to_h_sent:
            return
        
        self.return_to_h_sent = True
        self.is_navigating = True
        self.nav_state = NavigationState.RETURNING_TO_BASE
        self.current_return_waypoint_index = -1
        self.return_to_base_waypoint_reached = False
        self.centering_on_landing_pad = False
        self.centering_on_landing_pad_ok_time = None

        self.gate_cooldown_until = None
        self.gate_active = False
        self.gate_phase = 'none'
        
        # Build crossroad-based return route (reverse of outbound)
        self.return_crossroads = list(reversed(self.route_crossroads))
        self.return_crossroad_idx = 0
        self.return_phase = 'fly_to_crossroad'
        if self.return_crossroads and self.current_pose is not None:
            first = self.return_crossroads[0]
            dx = first[0] - self.current_pose.pose.position.x
            dy = first[1] - self.current_pose.pose.position.y
            self.return_heading_ref = math.atan2(dy, dx)
        else:
            self.return_heading_ref = self._current_yaw_for_turn()
        self.return_forward_start = None
        self.return_turn_start_time = None
        self.return_min_dist = float('inf')
        
        if self.current_pose is not None:
            px = self.current_pose.pose.position.x
            py = self.current_pose.pose.position.y
            dist_to_base = math.hypot(self.landing_pad_x - px, self.landing_pad_y - py)
            log_warn(
                f'Return to base (reason: {reason}) - pos=({px:.2f},{py:.2f}) '
                f'base=({self.landing_pad_x:.2f},{self.landing_pad_y:.2f}) dist={dist_to_base:.2f}m'
            )
        
        if self.return_crossroads:
            for i, cx in enumerate(self.return_crossroads):
                ret_yaw = cx[3] + math.pi
                while ret_yaw > math.pi: ret_yaw -= 2 * math.pi
                while ret_yaw < -math.pi: ret_yaw += 2 * math.pi
                log_warn(f'  Return crossroad [{i}]: ({cx[0]:.2f},{cx[1]:.2f}) turn→{math.degrees(ret_yaw):.0f}°')
            log_warn(f'Following {len(self.return_crossroads)} crossroads in reverse with line following')
            self._nav_log('RETURN_TO_BASE_START', reason=reason,
                          crossroad_count=len(self.return_crossroads),
                          waypoint_count=len(self.waypoints))
        else:
            log_warn(f'No crossroads saved - flying directly to base ({self.landing_pad_x:.2f},{self.landing_pad_y:.2f})')
            self._nav_log('RETURN_TO_BASE_START', reason=reason, crossroad_count=0, waypoint_count=0)

    # ─── QR Fallback: position-based navigation ─────────────────────────

    def _get_current_target_position(self):
        """Return (x, y) of the current target, or None if not configured (both 0.0)."""
        idx = self.current_target_index
        if idx == 0:
            tx, ty = self.delivery_t1_x, self.delivery_t1_y
        elif idx == 1:
            tx, ty = self.tower_t2_x, self.tower_t2_y
        elif idx == 2:
            tx, ty = self.building_t3_x, self.building_t3_y
        elif idx == 3:
            tx, ty = self.landing_pad_x, self.landing_pad_y
        else:
            return None
        if tx == 0.0 and ty == 0.0:
            return None
        return (tx, ty)

    def _check_fallback_proximity(self):
        """If drone is within fallback radius of expected target, return target_id (1-4), else 0."""
        if not self.qr_fallback_enabled or self.current_pose is None:
            return 0
        target = self._get_current_target_position()
        if target is None:
            return 0
        px = self.current_pose.pose.position.x
        py = self.current_pose.pose.position.y
        dist = math.hypot(target[0] - px, target[1] - py)
        tid = self.current_target_index + 1
        if dist < self.qr_fallback_target_radius and tid not in self._fb_target_reached_set:
            return tid
        return 0

    def process_qr_navigation(self, raw_qr_text):
        """Parse QR directions with support for VLM metadata (e.g. 'text|lat:2.5|pos:1.2,3.4')."""
        if self.nav_state == NavigationState.RETURNING_TO_BASE:
            return
            
        # Parse VLM metadata if present
        qr_text = raw_qr_text
        vlm_snap_pos = None
        self.backtrack_pos_name = "none"
        
        if '|' in raw_qr_text:
            parts_meta = raw_qr_text.split('|')
            qr_text = parts_meta[0].strip()
            for p in parts_meta[1:]:
                if p.startswith('pos:'):
                    try:
                        coords = p[4:].split(',')
                        vlm_snap_pos = (float(coords[0]), float(coords[1]))
                    except (ValueError, IndexError):
                        pass
                elif p.startswith('pos_name:'):
                    self.backtrack_pos_name = p[9:].lower()

        try:
            parts = qr_text.split(',')
            if len(parts) < 5:
                log_warn(f'Invalid QR format: {qr_text}')
                return
                
            # Check if this is a target location
            target_id = int(parts[4])
            expected_target = self.current_target_index + 1  # 1..4
            if target_id != 0 and target_id == expected_target:
                if target_id in self.targets_reached:
                    log_info(f'Target {target_id} already reached, skipping (return path)')
                    return
                self.targets_reached.add(target_id)

                if target_id == 1:
                    self._approaching_delivery = True
                    self._approaching_delivery_target_id = target_id
                    log_info(f'★ TARGET {target_id} QR read — continuing to delivery marker (red cross) ★')
                    self._nav_log('TARGET_QR_READ', target_id=target_id, qr_data=raw_qr_text)
                else:
                    log_info(f'★ TARGET {target_id} REACHED ★')
                    self._nav_log('TARGET_REACHED', target_id=target_id, qr_data=raw_qr_text)
                    self.nav_state = NavigationState.IDLE
                    msg_reached = Int32()
                    msg_reached.data = target_id
                    self.target_reached_pub.publish(msg_reached)
                    self.current_target_index = min(3, target_id)
                    return
            elif target_id != 0 and target_id != expected_target:
                log_info(f'QR target={target_id} but looking for target={expected_target}, ignoring')
                return

            # --- VLM Compensations (Paper Development) ---
            overshot = False
            dist = 0.0
            if self.enable_vlm_compensations and not self.is_baseline and self.current_pose is not None:
                px_now = self.current_pose.pose.position.x
                py_now = self.current_pose.pose.position.y
                
                # Intersection identification (Using precise VLM capture pose)
                # We no longer snap to 3.0m grid because VLM capture pose is ground truth.
                ix = vlm_snap_pos[0] if vlm_snap_pos else px_now
                iy = vlm_snap_pos[1] if vlm_snap_pos else py_now
                
                dist = math.hypot(px_now - ix, py_now - iy)
                
                if dist > self.backtrack_turn_threshold:
                    overshot = True
                    self.backtrack_target = (ix, iy)
                    log_info(f"★ VLM LATENCY-AWARE BACKTRACKING ★")
                    log_info(f"   Detected QR late (Latency: {dist/self.line_speed:.1f}s equivalent).")
                    log_info(f"   Returning {dist:.2f}m to capture point ({ix:.2f}, {iy:.2f})")
                    self.nav_state = NavigationState.BACKTRACKING_TO_CROSSROAD
                    self.nav_state_pub.publish(String(data=self.nav_state.name))

            # Use direction for current target from this QR
            dir_char = parts[min(self.current_target_index, 3)].strip().upper()
            cardinal_map = {'N': 1.57, 'S': -1.57, 'E': 0.0, 'W': 3.14}
            
            if dir_char in cardinal_map:
                new_yaw = cardinal_map[dir_char]
                self.last_direction_from_qr = dir_char
                self.target_yaw = new_yaw if math.isfinite(new_yaw) else 0.0
                
                if not overshot:
                    log_info(f'Crossroad: Turning to {dir_char} (Yaw: {new_yaw:.2f}) for Target {self.current_target_index + 1}')
                    self.line_offset = 0.0
                    self.prev_line_offset = 0.0
                    self.line_angle = 0.0
                    self._smoothed_line_angle = 0.0
                    self._integral_offset = 0.0
                    self.nav_state = NavigationState.TURNING_AT_CROSSROAD
                    self.nav_state_pub.publish(String(data=self.nav_state.name))

                # Log the logic correction (Backtracking vs Normal)
                log_tag = 'VLM_BACKTRACK_START' if overshot else 'QR_TURN'
                self._nav_log(log_tag, qr_data=raw_qr_text, dir=dir_char, 
                              target_index=self.current_target_index,
                              overshoot_dist=round(dist, 3))
            else:
                log_warn(f'Unknown direction char in QR: {dir_char}')
        except Exception as e:
            log_error(f'Error processing QR navigation: {e}')
            if self.local_position_frame == 'ned':
                cardinal_map = {
                    'N': 0.0,
                    'E': math.pi / 2,
                    'S': math.pi,
                    'W': -math.pi / 2
                }
            else:
                cardinal_map = {
                    'E': 0.0,
                    'N': math.pi / 2,
                    'W': math.pi,
                    'S': -math.pi / 2
                }

            if dir_char in cardinal_map:
                # Save waypoint + crossroad route data (position + heading before turn)
                if self.current_pose is not None:
                    px = self.current_pose.pose.position.x
                    py = self.current_pose.pose.position.y
                    pz = self.current_pose.pose.position.z
                    if math.isfinite(px) and math.isfinite(py) and math.isfinite(pz):
                        self._save_waypoint(px, py, pz, f'CROSSROAD_{dir_char}')
                        entry_yaw = self._current_yaw_for_turn()
                        already_saved = any(
                            math.hypot(px - cx[0], py - cx[1]) < 1.5
                            for cx in self.route_crossroads
                        )
                        if not already_saved:
                            self.route_crossroads.append((px, py, pz, entry_yaw))
                            log_info(f'Route crossroad saved: ({px:.2f},{py:.2f}) entry_yaw={math.degrees(entry_yaw):.0f}° exit={dir_char} [{len(self.route_crossroads)}]')
                        else:
                            log_info(f'Route crossroad skipped (revisit near ({px:.2f},{py:.2f}), exit={dir_char})')
                
                # Cancel any stale timers from a previous turn sequence
                if self.forward_after_turn_timer is not None:
                    self.forward_after_turn_timer.cancel()
                    self.forward_after_turn_timer = None
                self.forward_after_turn_phase = False

                # Reset off-path timers so turn sequence doesn't trigger return-to-H
                self.off_path_start_time = None
                self.off_path_offset_start_time = None

                # Save position for centering fallback
                if self.current_pose is not None:
                    self.crossroad_saved_pos = (
                        self.current_pose.pose.position.x,
                        self.current_pose.pose.position.y
                    )

                new_yaw = cardinal_map[dir_char]
                self.last_direction_from_qr = dir_char
                log_info(
                    f'Crossroad: Turning to {dir_char} (Yaw: {new_yaw:.2f}) for Target {self.current_target_index + 1}; '
                    'after turn will resume line_follower in this direction.'
                )
                self.target_yaw = new_yaw if math.isfinite(new_yaw) else 0.0
                self.line_offset = 0.0
                self.prev_line_offset = 0.0
                self.raw_line_offset = 0.0
                self.line_angle = 0.0
                self._smoothed_line_angle = 0.0
                self._filtered_d_term = 0.0
                self._integral_offset = 0.0
                self._last_line_yaw_cmd = 0.0
                self.nav_state = NavigationState.TURNING_AT_CROSSROAD
                self.nav_state_pub.publish(String(data=self.nav_state.name))
                self._nav_log('QR_TURN', qr_data=qr_text, dir=dir_char, target_index=self.current_target_index,
                              target_yaw_rad=round(new_yaw, 4), state_after='TURNING_AT_CROSSROAD')
            else:
                log_warn(f'Unknown direction char: {dir_char}')
                
        except Exception as e:
            log_error(f'QR Parse failed: {e}')

def main(args=None):
    rclpy.init(args=args)
    node = NavigationNode()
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
