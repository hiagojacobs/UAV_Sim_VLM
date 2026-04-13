#!/usr/bin/python3
"""
VLM Air Autonomous Race - Race Manager Node

Main state machine for the autonomous drone race.
Handles MAVROS integration, line following, gate tracking, race timing,
and precision landing.

Reuses MAVROS patterns and the lateral-dominant line-following controller
from vlm_mission (mission_manager_node + navigation_node).

State flow:
  IDLE -> WAITING_FOR_FCU -> EKF_STABILIZING -> ARMING -> TAKEOFF
       -> RACING -> RETURNING_TO_PAD -> LANDING -> LANDED
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from std_msgs.msg import String, Bool, Float64
from geometry_msgs.msg import PoseStamped, Quaternion, Point, Twist
from sensor_msgs.msg import BatteryState
from enum import Enum, auto
import math
import time
import json
from node_logger import NodeLogger

try:
    from mavros_msgs.srv import CommandBool, SetMode
    from mavros_msgs.msg import State
    MAVROS_AVAILABLE = True
except ImportError:
    MAVROS_AVAILABLE = False

try:
    from mavros_msgs.msg import RCIn
    RCIN_AVAILABLE = True
except ImportError:
    RCIN_AVAILABLE = False

_log = NodeLogger("RaceManager", "cyan")

IDENTITY_QUATERNION = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)


class RaceState(Enum):
    IDLE = auto()
    WAITING_FOR_FCU = auto()
    EKF_STABILIZING = auto()
    ARMING = auto()
    TAKEOFF = auto()
    RACING = auto()
    RETURNING_TO_PAD = auto()
    LANDING = auto()
    LANDED = auto()
    ABORTED = auto()


class RaceManagerNode(Node):

    def __init__(self):
        super().__init__('race_manager_node')

        # ── Parameters ────────────────────────────────────────────────
        self.declare_parameter('use_mavros', True)
        self.declare_parameter('mavros_namespace', '/mavros')
        self.declare_parameter('target_altitude', 1.0)
        self.declare_parameter('race_speed', 0.5)
        self.declare_parameter('setpoint_frame_id', 'map')
        self.declare_parameter('auto_start', True)
        self.declare_parameter('ekf_stabilization_seconds', 10.0)
        self.declare_parameter('pose_timeout_seconds', 5.0)
        self.declare_parameter('takeoff_reached_threshold', 0.15)
        self.declare_parameter('landed_altitude_threshold', 0.15)

        self.declare_parameter('line_lateral_gain', 1.2)
        self.declare_parameter('line_derivative_gain', 0.3)
        self.declare_parameter('line_centering_gain', 0.25)
        self.declare_parameter('line_angle_gain', 0.8)
        self.declare_parameter('max_line_yaw_rate', 0.50)
        self.declare_parameter('line_offset_smoothing', 0.62)
        self.declare_parameter('line_dead_zone', 0.012)
        self.declare_parameter('line_slow_when_off', 0.5)
        self.declare_parameter('line_offset_sign', -1)
        self.declare_parameter('line_lost_hover_timeout', 5.0)

        self.declare_parameter('total_gates', 5)
        self.declare_parameter('total_laps', 1)
        self.declare_parameter('hgate_under_altitude', 0.75)
        self.declare_parameter('hgate_over_altitude', 1.5)
        self.declare_parameter('hgate_clearing_time', 3.0)
        self.declare_parameter('hgate_clearing_speed', 0.3)
        self.declare_parameter('horizontal_gate_mode', 'bottom_entry')

        # Gate centering: steer toward gate centre when approaching
        self.declare_parameter('gate_centering_gain', 0.6)
        self.declare_parameter('gate_centering_min_area', 3000)
        self.declare_parameter('gate_centering_yaw_gain', 0.3)

        self.declare_parameter('landing_descent_step', 0.05)
        self.declare_parameter('landing_pad_centering_gain', 0.008)
        self.declare_parameter('landing_pad_pixel_tolerance', 15)
        self.declare_parameter('min_landing_altitude', 0.15)
        self.declare_parameter('landing_center_threshold', 0.12)

        # Return-to-pad: waypoint fallback when line lost too long
        self.declare_parameter('return_waypoint_timeout', 8.0)
        self.declare_parameter('path_record_interval', 1.0)
        self.declare_parameter('line_lost_return_timeout', 15.0)

        self.declare_parameter('autonomy_mode', 'onboard')

        # Safety
        self.declare_parameter('min_battery_voltage', 0.0)
        self.declare_parameter('rc_safety_enabled', False)
        self.declare_parameter('rc_land_channel', 7)
        self.declare_parameter('rc_rtl_channel', 8)
        self.declare_parameter('rc_switch_pwm_threshold', 1500)
        self.declare_parameter('twist_linear_max', 2.0)
        self.declare_parameter('twist_angular_max', 2.0)

        # ── Load parameters ───────────────────────────────────────────
        ns = self.get_parameter('mavros_namespace').value
        self.target_altitude = self.get_parameter('target_altitude').value
        self.race_speed = self.get_parameter('race_speed').value
        self.frame_id = self.get_parameter('setpoint_frame_id').value
        self.auto_start = self.get_parameter('auto_start').value
        self.ekf_stab_seconds = self.get_parameter('ekf_stabilization_seconds').value
        self.pose_timeout = self.get_parameter('pose_timeout_seconds').value
        self.takeoff_threshold = self.get_parameter('takeoff_reached_threshold').value
        self.landed_threshold = self.get_parameter('landed_altitude_threshold').value

        self.line_lateral_gain = self.get_parameter('line_lateral_gain').value
        self.line_derivative_gain = self.get_parameter('line_derivative_gain').value
        self.line_centering_gain = self.get_parameter('line_centering_gain').value
        self.line_angle_gain = self.get_parameter('line_angle_gain').value
        self.max_line_yaw_rate = self.get_parameter('max_line_yaw_rate').value
        self.line_offset_smoothing = self.get_parameter('line_offset_smoothing').value
        self.line_dead_zone = self.get_parameter('line_dead_zone').value
        self.line_slow_when_off = self.get_parameter('line_slow_when_off').value
        self.line_offset_sign = self.get_parameter('line_offset_sign').value
        self.line_lost_hover_timeout = self.get_parameter('line_lost_hover_timeout').value

        self.total_gates = self.get_parameter('total_gates').value
        self.total_laps = self.get_parameter('total_laps').value
        self.total_gates_all_laps = self.total_gates * self.total_laps
        self.hgate_under_alt = self.get_parameter('hgate_under_altitude').value
        self.hgate_over_alt = self.get_parameter('hgate_over_altitude').value
        self.hgate_clearing_time = self.get_parameter('hgate_clearing_time').value
        self.hgate_clearing_speed = self.get_parameter('hgate_clearing_speed').value
        self.hgate_mode_fallback = self.get_parameter('horizontal_gate_mode').value

        self.gate_centering_gain = self.get_parameter('gate_centering_gain').value
        self.gate_centering_min_area = self.get_parameter('gate_centering_min_area').value
        self.gate_centering_yaw_gain = self.get_parameter('gate_centering_yaw_gain').value

        self.landing_descent_step = self.get_parameter('landing_descent_step').value
        self.landing_pad_cg = self.get_parameter('landing_pad_centering_gain').value
        self.landing_pad_tol = self.get_parameter('landing_pad_pixel_tolerance').value
        self.min_landing_alt = self.get_parameter('min_landing_altitude').value
        self.landing_center_threshold = self.get_parameter('landing_center_threshold').value
        self.return_waypoint_timeout = self.get_parameter('return_waypoint_timeout').value
        self.path_record_interval = self.get_parameter('path_record_interval').value
        self.line_lost_return_timeout = self.get_parameter('line_lost_return_timeout').value

        autonomy_str = self.get_parameter('autonomy_mode').value
        self.ka = 1.5 if autonomy_str == 'onboard' else 1.0

        self.min_battery_voltage = self.get_parameter('min_battery_voltage').value
        self.rc_safety_enabled = self.get_parameter('rc_safety_enabled').value
        self.rc_land_channel = self.get_parameter('rc_land_channel').value
        self.rc_rtl_channel = self.get_parameter('rc_rtl_channel').value
        self.rc_switch_pwm = self.get_parameter('rc_switch_pwm_threshold').value
        self.twist_linear_max = self.get_parameter('twist_linear_max').value
        self.twist_angular_max = self.get_parameter('twist_angular_max').value

        # ── Internal state ────────────────────────────────────────────
        self.state = RaceState.IDLE
        self.mavros_connected = False
        self.mavros_armed = False
        self.mavros_mode = ''
        self.current_pose = PoseStamped()
        self.current_yaw = 0.0
        self.pose_received = False
        self.last_pose_time = 0.0
        self.ekf_start_time = None
        self.takeoff_x = 0.0
        self.takeoff_y = 0.0

        self.race_start_time = None
        self.race_end_time = None
        self.gates_passed = 0
        self.race_finished = False

        self.line_detected = False
        self.line_offset = 0.0
        self.prev_line_offset = 0.0
        self.line_angle = 0.0
        self.line_lost_time = None
        self._line_ever_detected = False
        self._recovery_logged = False
        self._filtered_d_term = 0.0
        self._last_line_yaw_cmd = 0.0
        self._heading_reference = None

        self.pad_detected = False
        self.pad_center = Point()

        self.gate_detected = False
        self.gate_center = Point()
        self.gate_area = 0.0

        self._flight_path = []
        self._last_path_record_time = 0.0
        self._return_path = []
        self._return_waypoint_idx = 0
        self._return_decel_start = None
        self._return_decel_done = False

        self._hgate_phase = 'none'
        self._hgate_done = False
        self._hgate_mode = 'bottom_entry'
        self._hgate_heading = 0.0
        self._hgate_clearing_start = None
        self._hgate_phase_start = 0.0
        self._hgate_cooldown_until = 0.0
        self._dir_marker_detected = False
        self._dir_marker_angle_val = 0.0

        self._return_nav_to_waypoint = False
        self._return_line_lost_start = None
        self._landing_centered = False

        self.battery_voltage = 0.0
        self._rc_land_active = False
        self._rc_rtl_active = False

        self.target_setpoint = PoseStamped()
        self.target_setpoint.header.frame_id = self.frame_id
        self.current_twist = Twist()
        self._use_velocity = False

        # ── MAVROS setup ──────────────────────────────────────────────
        qos_mavros = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
        )

        if MAVROS_AVAILABLE and self.get_parameter('use_mavros').value:
            self.create_subscription(State, f'{ns}/state',
                                     self._state_cb, qos_mavros)
            self.create_subscription(PoseStamped, f'{ns}/local_position/pose',
                                     self._pose_cb, qos_mavros)
            self.create_subscription(BatteryState, f'{ns}/battery',
                                     self._battery_cb, qos_mavros)

            self.setpoint_pub = self.create_publisher(
                PoseStamped, f'{ns}/setpoint_position/local', 10)
            self.cmd_vel_pub = self.create_publisher(
                Twist, f'{ns}/setpoint_velocity/cmd_vel_unstamped', 10)

            self.arm_client = self.create_client(
                CommandBool, f'{ns}/cmd/arming')
            self.mode_client = self.create_client(
                SetMode, f'{ns}/set_mode')

            if self.rc_safety_enabled and RCIN_AVAILABLE:
                self.create_subscription(
                    RCIn, f'{ns}/rc/in', self._rc_cb, qos_mavros)

        # ── Vision subscribers ────────────────────────────────────────
        self.create_subscription(
            Bool, '/vlm/vision/line_detected', self._line_detected_cb, 10)
        self.create_subscription(
            Float64, '/vlm/vision/line_offset', self._line_offset_cb, 10)
        self.create_subscription(
            Float64, '/vlm/vision/line_angle', self._line_angle_cb, 10)
        self.create_subscription(
            Bool, '/vlm/vision/landing_pad_h_detected', self._pad_detected_cb, 10)
        self.create_subscription(
            Point, '/vlm/vision/landing_pad_h_center', self._pad_center_cb, 10)
        self.create_subscription(
            Bool, '/vlm/vision/direction_marker_detected',
            self._dir_marker_detected_cb, 10)
        self.create_subscription(
            Float64, '/vlm/vision/direction_marker_angle',
            self._dir_marker_angle_cb, 10)

        # ── Gate detector subscribers ─────────────────────────────────
        self.create_subscription(
            Bool, '/vlm/race/gate_detected', self._gate_detected_cb, 10)
        self.create_subscription(
            Point, '/vlm/race/gate_center', self._gate_center_cb, 10)
        self.create_subscription(
            Float64, '/vlm/race/gate_area', self._gate_area_cb, 10)
        self.create_subscription(
            Bool, '/vlm/race/gate_passed', self._gate_passed_cb, 10)

        # ── Race control ──────────────────────────────────────────────
        self.create_subscription(
            Bool, '/vlm/race/start', self._start_cb, 10)

        self.race_status_pub = self.create_publisher(
            String, '/vlm/race/status', 10)
        self.race_score_pub = self.create_publisher(
            String, '/vlm/race/score', 10)

        # Publishers for vision_detector_node debug overlay (same topics as vlm_mission)
        self.mission_status_pub = self.create_publisher(
            String, '/vlm/mission_status', 10)
        self.nav_state_pub = self.create_publisher(
            String, '/vlm/navigation/state', 10)
        self.nav_mission_pub = self.create_publisher(
            String, '/vlm/navigation/mission', 10)
        self.nav_direction_pub = self.create_publisher(
            String, '/vlm/navigation/direction', 10)
        self.score_pub = self.create_publisher(
            String, '/vlm/score', 10)
        self.line_debug_pub = self.create_publisher(
            String, '/vlm/navigation/line_debug', 10)
        self.gate_state_pub = self.create_publisher(
            String, '/vlm/gate_state', 10)

        # ── Timers ────────────────────────────────────────────────────
        self.create_timer(0.05, self._stream_setpoint)
        self.create_timer(1.0, self._state_loop)
        self.create_timer(0.033, self._compute_velocity)
        self.create_timer(2.0, self._publish_status)
        self.create_timer(0.1, self._publish_debug_overlay)

        _log.info('VLM Autonomous Race Manager ready')

        if self.auto_start:
            self.state = RaceState.WAITING_FOR_FCU
            _log.info('Auto-start enabled, waiting for FCU…')

    # ==================================================================
    #  MAVROS callbacks
    # ==================================================================

    def _state_cb(self, msg):
        self.mavros_connected = msg.connected
        self.mavros_armed = msg.armed
        self.mavros_mode = msg.mode

    def _pose_cb(self, msg):
        self.current_pose = msg
        self.pose_received = True
        self.last_pose_time = time.time()
        q = msg.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.current_yaw = math.atan2(siny, cosy)

    def _battery_cb(self, msg):
        self.battery_voltage = msg.voltage

    def _rc_cb(self, msg):
        """RC safety override: channel switches trigger LAND or RTL."""
        if not self.rc_safety_enabled:
            return
        ch = msg.channels
        land_ch = self.rc_land_channel - 1
        rtl_ch = self.rc_rtl_channel - 1
        if land_ch < len(ch) and ch[land_ch] > self.rc_switch_pwm:
            if not self._rc_land_active:
                _log.warn('RC LAND switch activated')
                self._rc_land_active = True
                self.request_mode('AUTO.LAND')
                self._transition_to(RaceState.ABORTED)
        else:
            self._rc_land_active = False
        if rtl_ch < len(ch) and ch[rtl_ch] > self.rc_switch_pwm:
            if not self._rc_rtl_active:
                _log.warn('RC RTL switch activated')
                self._rc_rtl_active = True
                self.request_mode('AUTO.RTL')
                self._transition_to(RaceState.ABORTED)
        else:
            self._rc_rtl_active = False

    # ==================================================================
    #  Vision callbacks
    # ==================================================================

    def _line_detected_cb(self, msg):
        self.line_detected = msg.data
        if msg.data:
            self.line_lost_time = None
            self._line_ever_detected = True
            self._recovery_logged = False
        elif self.state == RaceState.RACING and self.line_lost_time is None:
            self.line_lost_time = time.time()

    def _line_offset_cb(self, msg):
        self.prev_line_offset = self.line_offset
        alpha = self.line_offset_smoothing
        self.line_offset = alpha * msg.data + (1.0 - alpha) * self.line_offset

    def _line_angle_cb(self, msg):
        self.line_angle = msg.data

    def _pad_detected_cb(self, msg):
        self.pad_detected = msg.data

    def _pad_center_cb(self, msg):
        self.pad_center = msg

    def _dir_marker_detected_cb(self, msg):
        if (msg.data and self.state == RaceState.RACING
                and self._hgate_phase == 'none' and not self._hgate_done
                and time.time() > self._hgate_cooldown_until):
            self._dir_marker_detected = True

    def _dir_marker_angle_cb(self, msg):
        self._dir_marker_angle_val = msg.data

    # ==================================================================
    #  Gate callbacks
    # ==================================================================

    def _gate_detected_cb(self, msg):
        self.gate_detected = msg.data

    def _gate_center_cb(self, msg):
        self.gate_center = msg

    def _gate_area_cb(self, msg):
        self.gate_area = msg.data

    def _gate_passed_cb(self, msg):
        if msg.data and self.state == RaceState.RACING:
            self.gates_passed += 1
            was_hgate = self._hgate_phase != 'none' or self._hgate_done
            active_traversal = self._hgate_phase in (
                'traversing', 'clearing', 'normalizing')
            if active_traversal:
                _log.info(
                    f'Gate {self.gates_passed}/{self.total_gates_all_laps} '
                    f'passed mid-traversal ({self._hgate_phase}) '
                    f'— completing sequence')
            else:
                self._hgate_done = False
                self._hgate_phase = 'none'
                self._dir_marker_detected = False
                self._hgate_cooldown_until = time.time() + 5.0
                if was_hgate:
                    _log.info(
                        f'Gate {self.gates_passed}/{self.total_gates_all_laps} '
                        f'passed! (horizontal — returning to '
                        f'{self.target_altitude:.2f}m)')
                else:
                    _log.info(
                        f'Gate {self.gates_passed}/{self.total_gates_all_laps} '
                        f'passed!')
            if self.gates_passed >= self.total_gates_all_laps:
                _log.info('All gates passed — track complete!')
                self.race_finished = True
                self._start_return_to_base()

    def _reset_race_state(self):
        """Reset all accumulated state so a new race starts clean."""
        _log.info('Resetting race state for new run')
        self.pose_received = False
        self.last_pose_time = 0.0
        self.ekf_start_time = None
        self.takeoff_x = 0.0
        self.takeoff_y = 0.0
        self.race_start_time = None
        self.race_end_time = None
        self.gates_passed = 0
        self.race_finished = False
        self.line_detected = False
        self.line_offset = 0.0
        self.prev_line_offset = 0.0
        self.line_angle = 0.0
        self.line_lost_time = None
        self._line_ever_detected = False
        self._recovery_logged = False
        self._filtered_d_term = 0.0
        self._last_line_yaw_cmd = 0.0
        self._heading_reference = None
        self.pad_detected = False
        self.pad_center = Point()
        self.gate_detected = False
        self.gate_center = Point()
        self.gate_area = 0.0
        self._flight_path = []
        self._last_path_record_time = 0.0
        self._return_path = []
        self._return_waypoint_idx = 0
        self._return_decel_start = None
        self._return_decel_done = False
        self._hgate_phase = 'none'
        self._hgate_done = False
        self._hgate_mode = 'bottom_entry'
        self._hgate_heading = 0.0
        self._hgate_clearing_start = None
        self._hgate_phase_start = 0.0
        self._hgate_cooldown_until = 0.0
        self._dir_marker_detected = False
        self._dir_marker_angle_val = 0.0
        self._return_nav_to_waypoint = False
        self._return_line_lost_start = None
        self._landing_centered = False
        self.battery_voltage = 0.0
        self._rc_land_active = False
        self._rc_rtl_active = False
        self.current_twist = Twist()
        self._use_velocity = False
        self.target_setpoint = PoseStamped()
        self.target_setpoint.header.frame_id = self.frame_id
        if hasattr(self, '_setpoint_timer'):
            self.destroy_timer(self._setpoint_timer)
            delattr(self, '_setpoint_timer')

    def _start_cb(self, msg):
        if msg.data and self.state == RaceState.IDLE:
            self._reset_race_state()
            self.state = RaceState.WAITING_FOR_FCU
            _log.info('Race start requested')

    # ==================================================================
    #  MAVROS helpers  (from vlm_mission/mission_manager_node)
    # ==================================================================

    def _yaw_quaternion(self, yaw_rad):
        return Quaternion(
            x=0.0, y=0.0,
            z=float(math.sin(yaw_rad / 2.0)),
            w=float(math.cos(yaw_rad / 2.0)),
        )

    def _valid_orientation(self):
        if self.pose_received:
            return self._yaw_quaternion(self.current_yaw)
        return IDENTITY_QUATERNION

    def request_arm(self):
        if MAVROS_AVAILABLE and hasattr(self, 'arm_client'):
            if self.arm_client.service_is_ready():
                self.arm_client.call_async(CommandBool.Request(value=True))

    def request_mode(self, mode_name):
        if MAVROS_AVAILABLE and hasattr(self, 'mode_client'):
            if self.mode_client.service_is_ready():
                self.mode_client.call_async(
                    SetMode.Request(custom_mode=mode_name))

    def _set_position_target(self, x, y, z, yaw=None):
        self._use_velocity = False
        self.target_setpoint.pose.position.x = float(x)
        self.target_setpoint.pose.position.y = float(y)
        self.target_setpoint.pose.position.z = float(z)
        self.target_setpoint.pose.orientation = (
            self._yaw_quaternion(yaw) if yaw is not None
            else self._valid_orientation()
        )

    def _stream_setpoint(self):
        """20 Hz setpoint streaming — required for PX4 OFFBOARD."""
        if self._use_velocity:
            t = self._sanitize_twist(self.current_twist)
            t = self._body_to_world_twist(t)
            self.cmd_vel_pub.publish(t)
        else:
            if not self.target_setpoint.header.frame_id:
                return
            p = self.target_setpoint.pose.position
            if not all(math.isfinite(v) for v in (p.x, p.y, p.z)):
                return
            q = self.target_setpoint.pose.orientation
            if q.x == 0.0 and q.y == 0.0 and q.z == 0.0 and q.w == 0.0:
                self.target_setpoint.pose.orientation = self._valid_orientation()
            self.target_setpoint.header.stamp = (
                self.get_clock().now().to_msg())
            self.setpoint_pub.publish(self.target_setpoint)

    def _sanitize_twist(self, t):
        lim_l = self.twist_linear_max
        lim_a = self.twist_angular_max
        out = Twist()
        for attr in ('x', 'y', 'z'):
            v = getattr(t.linear, attr)
            v = 0.0 if not math.isfinite(v) else v
            setattr(out.linear, attr, max(-lim_l, min(lim_l, float(v))))
        for attr in ('x', 'y', 'z'):
            v = getattr(t.angular, attr)
            v = 0.0 if not math.isfinite(v) else v
            setattr(out.angular, attr, max(-lim_a, min(lim_a, float(v))))
        return out

    def _body_to_world_twist(self, t):
        """Rotate body-frame Twist to world ENU using current yaw."""
        cos_y = math.cos(self.current_yaw)
        sin_y = math.sin(self.current_yaw)
        out = Twist()
        out.linear.x = t.linear.x * cos_y - t.linear.y * sin_y
        out.linear.y = t.linear.x * sin_y + t.linear.y * cos_y
        out.linear.z = t.linear.z
        out.angular.z = t.angular.z
        return out

    # ==================================================================
    #  State machine  (1 Hz)
    # ==================================================================

    def _transition_to(self, new_state):
        old = self.state
        self.state = new_state
        _log.info(f'{old.name} -> {new_state.name}')

    def _state_loop(self):
        if self.state in (RaceState.IDLE, RaceState.LANDED, RaceState.ABORTED):
            return

        # ── Safety checks ─────────────────────────────────────────────
        if (self.min_battery_voltage > 0
                and self.battery_voltage > 1.0
                and self.battery_voltage < self.min_battery_voltage
                and self.state not in (RaceState.LANDING,
                                       RaceState.WAITING_FOR_FCU,
                                       RaceState.EKF_STABILIZING)):
            _log.error(
                f'LOW BATTERY {self.battery_voltage:.1f}V '
                f'< {self.min_battery_voltage:.1f}V — LANDING')
            self.request_mode('AUTO.LAND')
            self._transition_to(RaceState.ABORTED)
            return

        if (self.pose_received
                and self.state not in (RaceState.WAITING_FOR_FCU,)
                and time.time() - self.last_pose_time > self.pose_timeout):
            _log.error(
                f'Pose timeout ({self.pose_timeout:.0f}s) — LANDING')
            self.request_mode('AUTO.LAND')
            self._transition_to(RaceState.ABORTED)
            return

        # ── Wait for FCU ──────────────────────────────────────────────
        if self.state == RaceState.WAITING_FOR_FCU:
            if self.mavros_connected and self.pose_received:
                self.ekf_start_time = time.time()
                self._set_position_target(
                    self.current_pose.pose.position.x,
                    self.current_pose.pose.position.y,
                    self.current_pose.pose.position.z + 0.1,
                )
                self._transition_to(RaceState.EKF_STABILIZING)
            else:
                _log.info('Waiting for FCU & pose…', throttle=3.0)

        # ── EKF stabilization ─────────────────────────────────────────
        elif self.state == RaceState.EKF_STABILIZING:
            elapsed = time.time() - self.ekf_start_time
            if elapsed >= self.ekf_stab_seconds:
                self._transition_to(RaceState.ARMING)
            else:
                _log.info(
                    f'EKF stabilizing {elapsed:.0f}/{self.ekf_stab_seconds:.0f}s',
                    throttle=2.0)

        # ── Arming ────────────────────────────────────────────────────
        elif self.state == RaceState.ARMING:
            if self.mavros_armed and self.mavros_mode == 'OFFBOARD':
                _log.info('Armed + OFFBOARD — takeoff')
                self.takeoff_x = self.current_pose.pose.position.x
                self.takeoff_y = self.current_pose.pose.position.y
                self._set_position_target(
                    self.takeoff_x, self.takeoff_y, self.target_altitude)
                self._transition_to(RaceState.TAKEOFF)
            else:
                self.request_mode('OFFBOARD')
                self.request_arm()
                _log.info(
                    f'Arming… armed={self.mavros_armed} mode={self.mavros_mode}',
                    throttle=2.0)

        # ── Takeoff ───────────────────────────────────────────────────
        elif self.state == RaceState.TAKEOFF:
            alt = self.current_pose.pose.position.z
            if abs(alt - self.target_altitude) < self.takeoff_threshold:
                _log.info(f'Takeoff done at {alt:.2f} m')
                self.race_start_time = time.time()
                self._use_velocity = True
                self._heading_reference = self.current_yaw
                self._transition_to(RaceState.RACING)
            else:
                _log.info(
                    f'Climbing {alt:.2f}/{self.target_altitude:.1f} m',
                    throttle=1.0)

        # ── Racing ────────────────────────────────────────────────────
        elif self.state == RaceState.RACING:
            if self.line_lost_time is not None:
                lost_sec = time.time() - self.line_lost_time
                remaining = max(0.0,
                                self.line_lost_return_timeout - lost_sec)
                if lost_sec > self.line_lost_hover_timeout:
                    _log.warn(
                        f'Line lost {lost_sec:.1f}s — RTB in '
                        f'{remaining:.0f}s', throttle=3.0)
            g3 = ''
            if self._hgate_phase != 'none':
                g3 = f' HG={self._hgate_phase}({self._hgate_mode})'
            race_t = time.time() - self.race_start_time
            _log.info(
                f'Racing {race_t:.1f}s | G {self.gates_passed}/'
                f'{self.total_gates_all_laps} | '
                f'line={"Y" if self.line_detected else "N"} '
                f'off={self.line_offset:.3f} '
                f'ang={self.line_angle:+.2f}'
                f'{g3} path={len(self._flight_path)}wp',
                throttle=3.0)

        # ── Return to pad via reverse path replay ─────────────────────
        elif self.state == RaceState.RETURNING_TO_PAD:
            if self.pad_detected:
                _log.info('Pad detected — centering for landing')
                self._use_velocity = False
                self._landing_centered = False
                self._transition_to(RaceState.LANDING)
            elif not self._return_decel_done:
                _log.info('Return: decelerating…', throttle=1.0)
            else:
                total = len(self._return_path)
                idx = self._return_waypoint_idx
                if idx < total:
                    wp = self._return_path[idx]
                    dx = wp[0] - self.current_pose.pose.position.x
                    dy = wp[1] - self.current_pose.pose.position.y
                    dist = math.sqrt(dx * dx + dy * dy)
                    _log.info(
                        f'Return path: wp {idx + 1}/{total} '
                        f'dist={dist:.1f}m alt={wp[2]:.2f}m',
                        throttle=2.0)
                else:
                    dx = self.takeoff_x - self.current_pose.pose.position.x
                    dy = self.takeoff_y - self.current_pose.pose.position.y
                    dist = math.sqrt(dx * dx + dy * dy)
                    _log.info(
                        f'At pad area ({dist:.1f}m from takeoff) '
                        f'— waiting for pad detection',
                        throttle=2.0)

        # ── Landing ───────────────────────────────────────────────────
        # Two-phase landing:
        #   Phase 1 (centering): hold altitude, steer to centre over pad
        #   Phase 2 (descent):   once centred, descend while maintaining
        #                        pad alignment
        elif self.state == RaceState.LANDING:
            alt = self.current_pose.pose.position.z
            if alt < self.landed_threshold:
                self.race_end_time = time.time()
                self.request_mode('AUTO.LAND')
                self._compute_score()
                self._transition_to(RaceState.LANDED)
            else:
                cx = self.current_pose.pose.position.x
                cy = self.current_pose.pose.position.y
                cz = self.current_pose.pose.position.z

                pad_off = 1.0
                if self.pad_detected:
                    dx = -self.pad_center.x * self.landing_pad_cg * 100
                    dy = -self.pad_center.y * self.landing_pad_cg * 100
                    cx += dx
                    cy += dy
                    pad_off = math.sqrt(
                        self.pad_center.x ** 2 + self.pad_center.y ** 2)

                if not self._landing_centered:
                    if self.pad_detected and pad_off < self.landing_center_threshold:
                        self._landing_centered = True
                        _log.info('Pad centred — beginning descent')
                    else:
                        self._set_position_target(cx, cy, self.target_altitude)
                        _log.info(
                            f'Centering on pad off={pad_off:.3f} '
                            f'pad={"Y" if self.pad_detected else "N"}',
                            throttle=1.0)
                        return

                descend = True
                if self.pad_detected and pad_off > self.landing_center_threshold * 2:
                    descend = False
                    _log.info(
                        f'Pad drift — holding alt {alt:.2f} m off={pad_off:.3f}',
                        throttle=1.0)

                if descend:
                    new_z = max(self.min_landing_alt,
                                cz - self.landing_descent_step)
                else:
                    new_z = cz

                self._set_position_target(cx, cy, new_z)
                _log.info(
                    f'Landing {alt:.2f} m pad={"Y" if self.pad_detected else "N"} '
                    f'off={pad_off:.3f}',
                    throttle=1.0)

        # ── Landed ────────────────────────────────────────────────────
        elif self.state == RaceState.LANDED:
            _log.info('Race complete.', throttle=10.0)

    # ==================================================================
    #  Return-to-base via reverse path replay
    # ==================================================================

    def _start_return_to_base(self):
        """Reverse the recorded flight path and transition to RETURNING_TO_PAD."""
        self._return_path = list(reversed(self._flight_path))
        self._return_waypoint_idx = 0
        self._use_velocity = False
        self._hgate_phase = 'none'
        self._return_decel_start = time.time()
        self._return_decel_done = False

        # Skip waypoints that the drone has already passed
        cx = self.current_pose.pose.position.x
        cy = self.current_pose.pose.position.y
        best_idx = 0
        best_dist = float('inf')
        for i, wp in enumerate(self._return_path):
            d = math.sqrt((wp[0] - cx) ** 2 + (wp[1] - cy) ** 2)
            if d < best_dist:
                best_dist = d
                best_idx = i
        self._return_waypoint_idx = best_idx

        _log.info(
            f'Return to base: {len(self._return_path)} waypoints, '
            f'starting at wp {best_idx + 1} (nearest {best_dist:.1f}m)')
        self._transition_to(RaceState.RETURNING_TO_PAD)

    def _navigate_return_path(self):
        """Navigate the reverse flight path using position control (30 Hz)."""
        self._use_velocity = False

        # Deceleration phase: hover at current position for 2s to bleed speed
        if not self._return_decel_done:
            elapsed = time.time() - self._return_decel_start
            pos = self.current_pose.pose.position
            self._set_position_target(pos.x, pos.y, pos.z)
            if elapsed > 2.0:
                self._return_decel_done = True
                _log.info('Return decel complete — navigating reverse path')
            return

        if self._return_waypoint_idx >= len(self._return_path):
            self._set_position_target(
                self.takeoff_x, self.takeoff_y, self.target_altitude)
            return

        wp = self._return_path[self._return_waypoint_idx]
        wx, wy, wz, _ = wp

        dx = wx - self.current_pose.pose.position.x
        dy = wy - self.current_pose.pose.position.y
        dist = math.sqrt(dx * dx + dy * dy)

        if self._return_waypoint_idx + 1 < len(self._return_path):
            nwp = self._return_path[self._return_waypoint_idx + 1]
            yaw = math.atan2(
                nwp[1] - self.current_pose.pose.position.y,
                nwp[0] - self.current_pose.pose.position.x)
        else:
            yaw = math.atan2(
                self.takeoff_y - self.current_pose.pose.position.y,
                self.takeoff_x - self.current_pose.pose.position.x)

        self._set_position_target(wx, wy, wz, yaw)

        if dist < 0.5:
            self._return_waypoint_idx += 1

    # ==================================================================
    #  Line-following velocity controller  (30 Hz)
    #  Reuses the lateral-dominant PD controller from
    #  vlm_mission/navigation_node._compute_line_centering
    #
    #  Gate centering: when the forward camera sees a gate approaching
    #  (area > gate_centering_min_area), a lateral + yaw correction is
    #  blended in so the drone steers toward the gate opening centre.
    #  This prevents collisions when line detection is imperfect.
    # ==================================================================

    def _compute_velocity(self):
        if self.state == RaceState.RETURNING_TO_PAD:
            self._navigate_return_path()
            return
        if self.state != RaceState.RACING:
            return

        t = Twist()
        now = time.time()

        # ── Path recording ──
        if now - self._last_path_record_time >= self.path_record_interval:
            pos = self.current_pose.pose.position
            self._flight_path.append((pos.x, pos.y, pos.z, self.current_yaw))
            self._last_path_record_time = now

        # ── Horizontal gate phase machine (marker-triggered) ──
        # Direction marker on the ground signals a horizontal gate ahead.
        # Marker angle determines bottom_entry vs top_entry.
        if self._dir_marker_detected and self._hgate_phase == 'none':
            self._dir_marker_detected = False
            angle = self._dir_marker_angle_val
            if abs(math.sin(angle)) > 0.5:
                self._hgate_mode = 'bottom_entry'
            else:
                self._hgate_mode = 'top_entry'
            entry_alt = (self.hgate_under_alt if self._hgate_mode == 'bottom_entry'
                         else self.hgate_over_alt)
            self._hgate_phase = 'approaching'
            self._hgate_phase_start = now
            _log.info(
                f'HGate: APPROACHING ({self._hgate_mode}) '
                f'— altitude {entry_alt:.2f}m')

        # Compute entry / exit altitudes for current mode
        if self._hgate_mode == 'bottom_entry':
            entry_alt = self.hgate_under_alt
            exit_alt = self.hgate_over_alt
        else:
            entry_alt = self.hgate_over_alt
            exit_alt = self.hgate_under_alt

        cur_z = self.current_pose.pose.position.z

        if self._hgate_phase == 'approaching':
            effective_alt = entry_alt
            alt_ready = abs(cur_z - entry_alt) < 0.20
            min_time = (now - self._hgate_phase_start) > 1.5
            if (alt_ready and min_time and self.gate_detected
                    and self.gate_area > self.gate_centering_min_area * 3):
                self._hgate_phase = 'centering'
                self._hgate_phase_start = now
                _log.info('HGate: CENTERING — aligning with gate center')
        elif self._hgate_phase == 'centering':
            effective_alt = entry_alt
            min_time = (now - self._hgate_phase_start) > 1.0
            if (min_time and self.gate_area > self.gate_centering_min_area * 8):
                self._hgate_phase = 'traversing'
                self._hgate_heading = self.current_yaw
                _log.info(
                    f'HGate: TRAVERSING — moving to {exit_alt:.2f}m '
                    f'through gate center')
        elif self._hgate_phase == 'traversing':
            effective_alt = exit_alt
            reached = (cur_z > exit_alt - 0.15 if exit_alt > entry_alt
                       else cur_z < exit_alt + 0.15)
            if reached:
                self._hgate_phase = 'clearing'
                self._hgate_clearing_start = now
                _log.info(
                    f'HGate: CLEARING — flying straight '
                    f'{self.hgate_clearing_time:.1f}s')
        elif self._hgate_phase == 'clearing':
            effective_alt = exit_alt
            if now - self._hgate_clearing_start > self.hgate_clearing_time:
                self._hgate_phase = 'normalizing'
                _log.info(
                    f'HGate: NORMALIZING — returning to '
                    f'{self.target_altitude:.2f}m')
        elif self._hgate_phase == 'normalizing':
            effective_alt = self.target_altitude
            if abs(cur_z - self.target_altitude) < 0.15:
                self._hgate_phase = 'none'
                self._hgate_done = True
                self._hgate_cooldown_until = time.time() + 5.0
                _log.info('HGate: traversal complete')
        else:
            effective_alt = self.target_altitude

        alt_err = effective_alt - cur_z
        t.linear.z = max(-0.5, min(0.5, alt_err * 1.0))

        # During traversing/clearing: heading hold + slow forward
        if self._hgate_phase in ('traversing', 'clearing'):
            if self._hgate_phase == 'traversing':
                fwd = self.hgate_clearing_speed * 0.5
            else:
                fwd = self.hgate_clearing_speed
            yaw_err = self._hgate_heading - self.current_yaw
            while yaw_err > math.pi:
                yaw_err -= 2 * math.pi
            while yaw_err < -math.pi:
                yaw_err += 2 * math.pi
            t.angular.z = max(-0.3, min(0.3, yaw_err * 0.8))
            t.linear.x = fwd
            self.current_twist = t
            return

        fwd_speed = self.race_speed
        if self._hgate_phase == 'centering':
            fwd_speed *= 0.5
        abs_off = abs(self.line_offset)

        # Gate centering: compute lateral/yaw adjustments from forward
        # camera gate detection.  gate_center.x is normalised (-0.5..+0.5)
        # where negative = gate is to the left of the frame.
        gate_approaching = (
            self.gate_detected
            and self.gate_area > self.gate_centering_min_area
        )
        gate_lat_cmd = 0.0
        gate_yaw_cmd = 0.0
        if gate_approaching:
            gate_off = abs(self.gate_center.x)
            gain_boost = 1.0 + max(0.0, gate_off - 0.1) * 2.0
            gate_lat_cmd = (-self.gate_center.x
                            * self.gate_centering_gain * gain_boost)
            gate_yaw_cmd = (-self.gate_center.x
                            * self.gate_centering_yaw_gain * gain_boost)
            if self.gate_area > self.gate_centering_min_area * 4:
                fwd_speed *= 0.6

        if self.line_detected and abs_off >= self.line_dead_zone:
            signed = self.line_offset_sign * self.line_offset

            # Lateral velocity for cross-track correction
            lat_p = signed * self.line_lateral_gain

            # D-term with low-pass filter
            raw_d = (self.line_offset_sign
                     * (self.line_offset - self.prev_line_offset)
                     * self.line_derivative_gain)
            self._filtered_d_term = (
                0.3 * raw_d + 0.7 * self._filtered_d_term)

            lat_cmd = lat_p + self._filtered_d_term * 0.5

            if gate_approaching:
                lat_cmd = 0.5 * lat_cmd + 0.5 * gate_lat_cmd

            t.linear.y = max(-0.6, min(0.6, lat_cmd))

            # Yaw: PRIMARY = line angle (align heading with track),
            #       SECONDARY = offset-based centering nudge
            angle_yaw = self.line_offset_sign * self.line_angle * self.line_angle_gain
            offset_yaw = signed * self.line_centering_gain
            yaw_cmd = angle_yaw + offset_yaw

            if gate_approaching:
                yaw_cmd = 0.6 * yaw_cmd + 0.4 * gate_yaw_cmd
            yaw_cmd = max(-self.max_line_yaw_rate,
                          min(self.max_line_yaw_rate, yaw_cmd))
            max_delta = 0.10
            if abs(yaw_cmd - self._last_line_yaw_cmd) > max_delta:
                yaw_cmd = self._last_line_yaw_cmd + max_delta * (
                    1.0 if yaw_cmd > self._last_line_yaw_cmd else -1.0)

            t.angular.z = yaw_cmd
            self._last_line_yaw_cmd = yaw_cmd
            self._heading_reference = self.current_yaw

            if abs_off > 0.15:
                fwd_speed *= self.line_slow_when_off

        elif self.line_detected:
            # Within dead zone — use angle for heading alignment
            angle_yaw = (self.line_offset_sign * self.line_angle
                         * self.line_angle_gain * 0.5)
            self._last_line_yaw_cmd = (
                0.5 * angle_yaw + 0.5 * self._last_line_yaw_cmd)
            t.angular.z = self._last_line_yaw_cmd
            self._filtered_d_term *= 0.8
            self._heading_reference = self.current_yaw

            if gate_approaching:
                t.linear.y = max(-0.5, min(0.5, gate_lat_cmd))
                t.angular.z += max(-0.2, min(0.2, gate_yaw_cmd))

        else:
            # Line lost — use gate centering if available, else hold heading
            self._last_line_yaw_cmd *= 0.85
            self._filtered_d_term *= 0.8

            lost_dur = 0.0
            if self.line_lost_time is not None:
                lost_dur = time.time() - self.line_lost_time

            if gate_approaching:
                t.linear.y = max(-0.5, min(0.5, gate_lat_cmd))
                t.angular.z = max(-0.3, min(0.3, gate_yaw_cmd))
                fwd_speed *= 0.5
            elif not self._line_ever_detected:
                fwd_speed *= 0.3
            elif lost_dur < 1.5:
                fwd_speed *= 0.3
                if self._heading_reference is not None:
                    yaw_err = self._heading_reference - self.current_yaw
                    while yaw_err > math.pi:
                        yaw_err -= 2 * math.pi
                    while yaw_err < -math.pi:
                        yaw_err += 2 * math.pi
                    t.angular.z = max(-0.3, min(0.3, yaw_err * 0.8))
            elif lost_dur < 5.0:
                fwd_speed = 0.0
                if self._heading_reference is not None:
                    yaw_err = self._heading_reference - self.current_yaw
                    while yaw_err > math.pi:
                        yaw_err -= 2 * math.pi
                    while yaw_err < -math.pi:
                        yaw_err += 2 * math.pi
                    t.angular.z = max(-0.2, min(0.2, yaw_err * 0.5))
            else:
                if (self._line_ever_detected
                        and lost_dur > self.line_lost_return_timeout):
                    _log.warn(
                        f'Line lost {lost_dur:.1f}s > '
                        f'{self.line_lost_return_timeout:.0f}s '
                        f'— returning to base')
                    self._start_return_to_base()
                    return
                if not self._recovery_logged:
                    _log.warn(
                        f'Line lost {lost_dur:.1f}s — recovery: '
                        f'creeping forward at 0.15x speed')
                    self._recovery_logged = True
                fwd_speed *= 0.15
                if self._heading_reference is not None:
                    yaw_err = self._heading_reference - self.current_yaw
                    while yaw_err > math.pi:
                        yaw_err -= 2 * math.pi
                    while yaw_err < -math.pi:
                        yaw_err += 2 * math.pi
                    t.angular.z = max(-0.2, min(0.2, yaw_err * 0.5))

        t.linear.x = fwd_speed
        self.current_twist = t

    # ==================================================================
    #  Score calculation  (VLM Autonomous Race rules)
    # ==================================================================

    def _compute_score(self):
        if self.race_start_time is None:
            return

        race_time = (self.race_end_time or time.time()) - self.race_start_time
        remaining = self.total_gates_all_laps - self.gates_passed

        landed_on_pad = self.pad_detected and self.race_finished
        bonus = 0.8 if landed_on_pad else 1.0

        trial_record = (race_time + remaining * 40) * bonus / self.ka

        score = {
            'race_time_s': round(race_time, 2),
            'gates_passed': self.gates_passed,
            'total_gates': self.total_gates_all_laps,
            'remaining_gates': remaining,
            'race_finished': self.race_finished,
            'landed_on_pad': landed_on_pad,
            'bonus': bonus,
            'ka': self.ka,
            'trial_record_s': round(trial_record, 2),
        }

        _log.info('═══ RACE SCORE ═══')
        _log.info(f'  Time        : {race_time:.2f} s')
        _log.info(f'  Gates       : {self.gates_passed}/{self.total_gates_all_laps}')
        _log.info(f'  Remaining   : {remaining}')
        _log.info(f'  Pad landing : {landed_on_pad}')
        _log.info(f'  Bonus       : {bonus}')
        _log.info(f'  Ka          : {self.ka}')
        _log.info(f'  Record      : {trial_record:.2f} s')
        _log.info('══════════════════')

        self.race_score_pub.publish(String(data=json.dumps(score)))

    # ------------------------------------------------------------------
    def _publish_status(self):
        race_t = 0.0
        if self.race_start_time:
            race_t = (self.race_end_time or time.time()) - self.race_start_time

        status = {
            'state': self.state.name,
            'race_time_s': round(race_t, 2),
            'gates_passed': self.gates_passed,
            'total_gates': self.total_gates_all_laps,
            'line_detected': self.line_detected,
            'gate_detected': self.gate_detected,
            'pad_detected': self.pad_detected,
            'altitude': round(self.current_pose.pose.position.z, 2),
            'armed': self.mavros_armed,
            'mode': self.mavros_mode,
        }
        self.race_status_pub.publish(String(data=json.dumps(status)))

        # Publish score for debug overlay
        race_score = {
            'race_time': round(race_t, 1),
            'gates': self.gates_passed,
            'total_gates': self.total_gates_all_laps,
            'total': f'{race_t:.1f}s',
        }
        self.score_pub.publish(String(data=json.dumps(race_score)))

    def _publish_debug_overlay(self):
        """Publish state on the same topics vision_detector_node uses for its HUD (10 Hz)."""
        alt = self.current_pose.pose.position.z
        if not math.isfinite(alt):
            alt = 0.0
        self.mission_status_pub.publish(
            String(data=f"STATE:{self.state.name}|MODE:{self.mavros_mode}|ALT:{alt:.2f}"))

        nav_state_map = {
            RaceState.IDLE: 'IDLE',
            RaceState.WAITING_FOR_FCU: 'WAITING_FCU',
            RaceState.EKF_STABILIZING: 'EKF_STAB',
            RaceState.ARMING: 'ARMING',
            RaceState.TAKEOFF: 'TAKEOFF',
            RaceState.RACING: 'LINE_FOLLOWING',
            RaceState.RETURNING_TO_PAD: 'RETURNING_TO_BASE',
            RaceState.LANDING: 'LANDING',
            RaceState.LANDED: 'IDLE',
            RaceState.ABORTED: 'IDLE',
        }
        self.nav_state_pub.publish(
            String(data=nav_state_map.get(self.state, 'IDLE')))

        race_t = 0.0
        if self.race_start_time:
            race_t = (self.race_end_time or time.time()) - self.race_start_time
        lap = min(self.total_laps, (self.gates_passed // max(1, self.total_gates)) + 1)
        self.nav_mission_pub.publish(
            String(data=f"G{self.gates_passed}/{self.total_gates_all_laps} L{lap} {race_t:.0f}s"))

        yaw_deg = math.degrees(self.current_yaw) if self.current_yaw else 0
        cardinal = ''
        if -45 <= yaw_deg < 45:
            cardinal = 'E'
        elif 45 <= yaw_deg < 135:
            cardinal = 'N'
        elif -135 <= yaw_deg < -45:
            cardinal = 'S'
        else:
            cardinal = 'W'
        self.nav_direction_pub.publish(String(data=cardinal))

        # Line debug (same key=val format as navigation_node)
        det = 1 if self.line_detected else 0
        off = self.line_offset
        d_term = self._filtered_d_term
        yaw_cmd = self._last_line_yaw_cmd
        lat_cmd = off * self.line_lateral_gain * self.line_offset_sign
        debug_str = (
            f'P={off * self.line_lateral_gain * self.line_offset_sign:+.4f}|'
            f'D={d_term:+.4f}|'
            f'yaw={yaw_cmd:+.4f}|'
            f'lat={lat_cmd:+.4f}|'
            f'fwd={self.race_speed:.3f}|'
            f'det={det}|'
            f'gate={1 if self.gate_detected else 0}'
        )
        self.line_debug_pub.publish(String(data=debug_str))

        gate_str = 'none:'
        if self._hgate_phase != 'none':
            gate_str = f'hgate_{self._hgate_phase}:magenta'
        elif self.gate_detected:
            gate_str = f'approaching:magenta'
        self.gate_state_pub.publish(String(data=gate_str))


def main(args=None):
    rclpy.init(args=args)
    node = RaceManagerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
