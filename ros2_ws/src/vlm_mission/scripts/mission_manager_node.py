#!/usr/bin/python3
"""
VLM Air - Mission Manager Node (MAVSDK-Stable Edition)
Replicating the reliable sequence from test_takeoff_land.py in ROS2.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from rclpy.duration import Duration
from std_msgs.msg import String, Bool, Int32, Empty
from sensor_msgs.msg import BatteryState
from geometry_msgs.msg import PoseStamped, Quaternion
from geographic_msgs.msg import GeoPointStamped
from enum import Enum, auto
import json
import math
import os
import subprocess
import time
from datetime import datetime
from node_logger import NodeLogger

try:
    from mavros_msgs.msg import RCIn
    RCIN_AVAILABLE = True
except ImportError:
    RCIN_AVAILABLE = False

# Identity quaternion (no rotation) - valid for MAVROS/PX4 setpoints
IDENTITY_QUATERNION = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)

try:
    from mavros_msgs.srv import CommandBool, SetMode, CommandTOL, CommandLong
    from mavros_msgs.msg import State
    MAVROS_AVAILABLE = True
except ImportError:
    MAVROS_AVAILABLE = False

_log = NodeLogger("MissionManager", "blue")
log_info = _log.info
log_warn = _log.warn
log_error = _log.error


class MissionState(Enum):
    IDLE = auto()
    WAITING_FOR_FCU = auto()
    WAITING_FOR_POSITION_OK = auto()
    EKF_STABILIZATION = auto()
    ARMING = auto()
    WAITING_FOR_ARM_STABILITY = auto()
    TAKEOFF = auto()
    WAITING_FOR_ALTITUDE = auto()
    STREAMING_FOR_OFFBOARD = auto()
    SWITCHING_TO_OFFBOARD = auto()
    FLYING_TO_CROSSROAD = auto()
    DECIDING_DIRECTION = auto()
    PASSING_CHALLENGE = auto()
    RETURN_TO_H = auto()
    CENTERING_ON_H = auto()
    ALIGNING_FOR_TAKEOFF = auto()
    LANDING = auto()
    CENTERING_ON_T1 = auto()
    HOVERING_OVER_T1 = auto()
    LANDING_T1 = auto()
    RELEASING_PACKAGE = auto()
    RESUMING_AFTER_DELIVERY = auto()
    RETURNING_FROM_DELIVERY = auto()
    APPROACHING_TOWER = auto()
    INSPECTING_TOWER = auto()
    RETURNING_FROM_TOWER = auto()
    APPROACHING_BUILDING = auto()
    SCANNING_BUILDING = auto()
    RETURNING_FROM_BUILDING = auto()
    # Safety states (highest priority, triggered by RC switch)
    SAFETY_LAND = auto()
    SAFETY_RTL = auto()


class MissionManagerNode(Node):
    def __init__(self):
        super().__init__('mission_manager_node')
        
        # Parameters
        self.declare_parameter('use_mavros', True)
        self.declare_parameter('target_altitude', 2.0)
        self.declare_parameter('mavros_namespace', '/mavros')
        self.declare_parameter('vlm_model', 'baseline_cv')  # Used for benchmarking to name the CSV
        # Landing pad (H) = takeoff origin in local frame; YAML overrides for SITL
        self.declare_parameter('landing_pad_x', 0.0)
        self.declare_parameter('landing_pad_y', 0.0)
        self.declare_parameter('landing_pad_z', 0.0)
        self.declare_parameter('return_to_h_xy_tolerance', 0.5)
        self.declare_parameter('land_xy_tolerance', 0.2)       # must be within this over H before descending
        self.declare_parameter('center_hold_seconds', 2.0)     # hold over H center this long before landing
        self.declare_parameter('landed_altitude_threshold', 0.15)
        self.declare_parameter('pre_landing_yaw_deg', 0.0)       # fallback heading if no takeoff yaw saved (ENU deg, 0=East=toward street)
        self.declare_parameter('pre_landing_yaw_tolerance', 0.15) # rad tolerance to consider aligned
        # Delivery marker T1: overridden at runtime with drone's position when it arrives
        self.declare_parameter('delivery_marker_t1_x', 0.0)
        self.declare_parameter('delivery_marker_t1_y', 0.0)
        self.declare_parameter('delivery_marker_t1_z', 0.0)
        # Tower T2 inspection parameters
        self.declare_parameter('tower_t2_x', 9.0)
        self.declare_parameter('tower_t2_y', 6.0)
        self.declare_parameter('tower_inspect_altitude', 1.7)
        self.declare_parameter('tower_inspect_radius', 2.0)
        self.declare_parameter('tower_inspect_duration', 30.0)
        self.declare_parameter('tower_approach_distance', 3.0)
        self.declare_parameter('tower_approach_timeout', 12.0)
        self.declare_parameter('tower_inspect_arc_degrees', 360.0)
        # Building T3 inspection parameters
        self.declare_parameter('building_t3_x', 6.0)
        self.declare_parameter('building_t3_y', -6.0)
        self.declare_parameter('building_inspect_altitude', 1.5)
        self.declare_parameter('building_inspect_radius', 2.0)
        self.declare_parameter('building_inspect_duration', 30.0)
        self.declare_parameter('building_approach_distance', 3.0)
        self.declare_parameter('building_approach_timeout', 12.0)
        self.declare_parameter('building_inspect_arc_degrees', 360.0)
        # Orbit safety
        self.declare_parameter('setpoint_frame_id', 'map')
        self.declare_parameter('orbit_max_position_error', 1.5)
        # Delivery mode: hover-release at altitude vs full landing
        self.declare_parameter('delivery_hover_release', False)
        self.declare_parameter('delivery_hover_altitude', 0.5)
        # Gripper / package release
        self.declare_parameter('gripper_enabled', False)
        self.declare_parameter('gripper_actuator_index', 1)
        self.declare_parameter('gripper_open_value', 1.0)
        self.declare_parameter('gripper_close_value', 0.0)
        self.declare_parameter('gripper_open_wait_seconds', 2.0)
        self.declare_parameter('gripper_confirm_seconds', 1.0)
        # Safety parameters
        self.declare_parameter('ekf_stabilization_seconds', 12.0)
        self.declare_parameter('set_ekf_origin', False)
        self.declare_parameter('ekf_origin_lat', 0.0)
        self.declare_parameter('ekf_origin_lon', 0.0)
        self.declare_parameter('ekf_origin_alt', 0.0)
        self.declare_parameter('pose_timeout_seconds', 5.0)
        self.declare_parameter('min_battery_voltage', 0.0)
        self.declare_parameter('mission_flying_timeout', 120.0)
        # RC safety switch: highest priority override
        self.declare_parameter('rc_safety_enabled', False)
        self.declare_parameter('rc_land_channel', 7)
        self.declare_parameter('rc_rtl_channel', 8)
        self.declare_parameter('rc_switch_pwm_threshold', 1500)
        
        ns = self.get_parameter('mavros_namespace').value
        if ns and not ns.startswith('/'): ns = '/' + ns
            
        # State
        self.state = MissionState.IDLE
        self._full_mission = False
        self._idle_tick = 0
        self.drone_state = State()
        self.current_pose = PoseStamped()
        self.target_setpoint = PoseStamped()
        # Copy of pose as primitives for use in timer callback (avoids segfault when reading msg in 20Hz callback)
        self._pose_x = 0.0
        self._pose_y = 0.0
        self._pose_z = 0.0
        self._pose_stamp_sec = 0
        self.state_entry_time = self.get_clock().now()
        self.center_ok_time = None
        self._fly_to_crossroad_after = None
        # Position where T1 centering confirmed (saved when centered_on_t1, used for scoring)
        self._t1_centered_x = 0.0
        self._t1_centered_y = 0.0
        # Pre-approach position (where the drone was when target_reached, i.e. crossroad)
        self._pre_approach_x = 0.0
        self._pre_approach_y = 0.0
        self._pre_approach_yaw = 0.0
        self._last_crossroad_x = None
        self._last_crossroad_y = None
        self._prev_crossroad_x = None
        self._prev_crossroad_y = None
        # Approach state (advance toward tower/building before orbiting)
        self.approach_target_x = 0.0
        self.approach_target_y = 0.0
        self.approach_fly_x = 0.0
        self.approach_fly_y = 0.0
        self.approach_start_time = None
        self.approach_timeout = 12.0
        self.approach_reached_dist = 0.5
        # Orbit inspection state
        self.orbit_start_time = None
        self.orbit_center = None
        self.orbit_radius = 0.0
        self.orbit_altitude = 0.0
        self.orbit_duration = 0.0
        self.orbit_theta_offset = 0.0
        self.orbit_arc_radians = 2.0 * math.pi
        self.orbit_max_pos_error = 1.5
        self.orbit_paused_seconds = 0.0
        self.inspection_qr_found = set()
        self.setpoint_frame_id = self.get_parameter('setpoint_frame_id').value
        # Safety state
        self._battery_voltage = 0.0
        self._battery_warned = False
        self._last_pose_time = time.time()
        self._pose_timeout_warned = False
        self.ekf_stab_seconds = self.get_parameter('ekf_stabilization_seconds').value
        self._set_ekf_origin = self.get_parameter('set_ekf_origin').value
        self._ekf_origin_sent = False
        self.pose_timeout_seconds = self.get_parameter('pose_timeout_seconds').value
        self.min_battery_voltage = self.get_parameter('min_battery_voltage').value
        self._ready_banner_shown = False
        # Resume after delivery sub-phase: 'waiting', 'arming', 'streaming', 'switching', 'climbing'
        self.resume_phase = 'waiting'
        self._resume_yaw = 0.0
        self._hover_released = False
        # Gripper state
        self.gripper_enabled = self.get_parameter('gripper_enabled').value
        self.gripper_phase = 'idle'
        self._gripper_phase_time = None
        # Attempt tracking (VLM rules: 3 attempts, choose individual or full each time)
        self.declare_parameter('attempts_enabled', False)
        self.declare_parameter('max_attempts', 3)
        self._attempts_enabled = self.get_parameter('attempts_enabled').value
        self._max_attempts = self.get_parameter('max_attempts').value
        self._attempt_number = 0
        self._attempt_history = []  # [{attempt, mode, scores, total, valid}]
        self._best_total = 0
        self._best_valid_total = 0

        # RC safety switch state
        self._rc_safety_enabled = self.get_parameter('rc_safety_enabled').value
        self._rc_land_channel = self.get_parameter('rc_land_channel').value
        self._rc_rtl_channel = self.get_parameter('rc_rtl_channel').value
        self._rc_switch_threshold = self.get_parameter('rc_switch_pwm_threshold').value
        self._rc_channels = []
        self._safety_triggered = False
        self._last_nav_progress_time = self.get_clock().now()
        self._current_nav_state = 'IDLE'
        self._turn_anchor_pos = None
        self._takeoff_x = 0.0
        self._takeoff_y = 0.0
        self._takeoff_yaw = math.radians(self.get_parameter('pre_landing_yaw_deg').value)
        self._takeoff_saved = False
        # Scoring (per VLM rules FA-3 / FA-7)
        # Each element has its own score and Ka coefficient
        self.scores = {
            'navigation': 0,       # +3 per destination, -1 per wrong dir / off path
            'gates': 0,            # +2 per gate passed, -0.5 per collision
            'delivery': 0,         # +5 (<20cm), +3 (<50cm)
            'tower_qr': 0,        # +2 per insulator QR read
            'building_qr': 0,     # +2 per victim QR read
            'landing': 0,         # +2 on pad, -0.5 if off pad
        }
        self.ka_per_element = {
            'navigation': 9, 'gates': 9, 'delivery': 9,
            'tower_qr': 9, 'building_qr': 9, 'landing': 9,
        }
        self._targets_visited = set()
        self._required_targets = set()
        self._landed_normally = False

        # Publishers
        self.command_pub = self.create_publisher(String, '/vlm/mission_command', 10)
        self.status_pub = self.create_publisher(String, '/vlm/mission_status', 10)
        self.requested_target_pub = self.create_publisher(Int32, '/vlm/requested_target', 10)
        self.mission_start_pub = self.create_publisher(Bool, '/vlm/mission_start', 10)
        self.centering_on_t1_pub = self.create_publisher(Bool, '/vlm/centering_on_t1', 10)
        self.use_front_camera_pub = self.create_publisher(Bool, '/vlm/use_front_camera', 10)
        self.score_pub = self.create_publisher(String, '/vlm/score', 10)
        self.gripper_state_pub = self.create_publisher(String, '/vlm/gripper_state', 10)
        self.package_detach_pub = self.create_publisher(Empty, '/vlm/package/detach', 10)  # kept for real-drone bridge compatibility
        self.setpoint_pub = self.create_publisher(PoseStamped, f'{ns}/setpoint_position/local', 10)
        self.gp_origin_pub = self.create_publisher(GeoPointStamped, f'{ns}/global_position/set_gp_origin', 10)
        
        # QoS Profile for MAVROS telemetry (Must be BEST_EFFORT to match MAVROS)
        qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10
        )
        
        # Subscribers
        self.qr_sub = self.create_subscription(String, '/vlm/qr_detected', self.qr_callback, 10)
        self.start_sub = self.create_subscription(Bool, '/vlm/mission_start', self.start_callback, 10)
        self.mission_1_start_sub = self.create_subscription(Bool, '/vlm/mission_1_start', lambda msg: self.mission_n_start_callback(msg, 1), 10)
        self.mission_2_start_sub = self.create_subscription(Bool, '/vlm/mission_2_start', lambda msg: self.mission_n_start_callback(msg, 2), 10)
        self.mission_3_start_sub = self.create_subscription(Bool, '/vlm/mission_3_start', lambda msg: self.mission_n_start_callback(msg, 3), 10)
        self.mission_4_start_sub = self.create_subscription(Bool, '/vlm/mission_4_start', lambda msg: self.mission_n_start_callback(msg, 4), 10)
        self.reset_attempts_sub = self.create_subscription(Bool, '/vlm/reset_attempts', self._reset_attempts_callback, 10)
        self.mavros_state_sub = self.create_subscription(State, f'{ns}/state', self.mavros_state_callback, qos_profile)
        self.pose_sub = self.create_subscription(PoseStamped, f'{ns}/local_position/pose', self.pose_callback, qos_profile)
        self.target_reached_sub = self.create_subscription(Int32, '/vlm/target_reached', self.target_reached_callback, 10)
        self.return_to_h_sub = self.create_subscription(Bool, '/vlm/return_to_h', self.return_to_h_callback, 10)
        self.centered_on_t1_sub = self.create_subscription(Bool, '/vlm/centered_on_t1', self.centered_on_t1_callback, 10)
        self.obstacle_detected_sub = self.create_subscription(String, '/vlm/obstacle_detected', self.obstacle_detected_callback, 10)
        self.nav_penalty_sub = self.create_subscription(String, '/vlm/navigation/penalty', self.nav_penalty_callback, 10)
        self.nav_state_sub = self.create_subscription(String, '/vlm/navigation/state', self._nav_state_callback, 10)
        self.battery_sub = self.create_subscription(BatteryState, f'{ns}/battery', self.battery_callback, qos_profile)
        if self._rc_safety_enabled and RCIN_AVAILABLE:
            self.rc_in_sub = self.create_subscription(RCIn, f'{ns}/rc/in', self._rc_in_callback, qos_profile)
            log_info(f'RC safety enabled: LAND=CH{self._rc_land_channel}, RTL=CH{self._rc_rtl_channel}, threshold={self._rc_switch_threshold}')
        
        # MAVROS Clients
        if MAVROS_AVAILABLE and self.get_parameter('use_mavros').value:
            self.arm_client = self.create_client(CommandBool, f'{ns}/cmd/arming')
            self.mode_client = self.create_client(SetMode, f'{ns}/set_mode')
            self.takeoff_client = self.create_client(CommandTOL, f'{ns}/cmd/takeoff')
            self.cmd_long_client = self.create_client(CommandLong, f'{ns}/cmd/command')
        
        self.create_timer(1.0, self.state_loop)
        try:
            sub_topics = [s.topic_name for s in self.subscriptions]
            log_info(f'Subscriptions: {sub_topics}')
        except Exception:
            log_info('(subscription list not available)')
        log_info('VLM Stable Mission Manager (MAVSDK Replica) Ready.')

    def mavros_state_callback(self, msg: State):
        self.drone_state = msg

    def battery_callback(self, msg: BatteryState):
        self._battery_voltage = msg.voltage if math.isfinite(msg.voltage) else 0.0

    def _rc_in_callback(self, msg):
        self._rc_channels = list(msg.channels)

    def pose_callback(self, msg: PoseStamped):
        self.current_pose = msg
        self._last_pose_time = time.time()
        self._pose_timeout_warned = False
        try:
            p = msg.pose.position
            self._pose_x = float(p.x) if math.isfinite(p.x) else self._pose_x
            self._pose_y = float(p.y) if math.isfinite(p.y) else self._pose_y
            self._pose_z = float(p.z) if math.isfinite(p.z) else self._pose_z
            self._pose_stamp_sec = getattr(msg.header.stamp, 'sec', 0) or 0
        except (AttributeError, TypeError):
            pass

    def _reset_attempts_callback(self, msg: Bool):
        """Reset attempt counter for practice / testing. Only when IDLE."""
        if msg.data and self.state == MissionState.IDLE:
            self._attempt_number = 0
            self._attempt_history = []
            self._best_total = 0
            log_info('Attempt counter reset to 0 (practice mode)')
            self._publish_attempt_status()

    def _is_score_valid(self):
        """Score is only valid if all required targets were visited AND the drone
        landed through the normal flow (not SAFETY_LAND/SAFETY_RTL/timeout)."""
        all_visited = self._required_targets.issubset(self._targets_visited)
        return all_visited and self._landed_normally

    def _finish_attempt(self):
        """Record the completed attempt and update best score.
        Score is only valid if all required targets completed + normal landing."""
        total = sum(
            self.scores[elem] * self.ka_per_element.get(elem, 9)
            for elem in self.scores
        )
        valid = self._is_score_valid()
        missing = self._required_targets - self._targets_visited
        mode = 'full' if self._full_mission else f'mission_{self.current_target_index + 1}' if hasattr(self, 'current_target_index') else 'individual'

        if not valid:
            reasons = []
            if missing:
                reasons.append(f'targets not reached: {sorted(missing)}')
            if not self._landed_normally:
                reasons.append('abnormal termination (safety/timeout)')
            log_warn(f'⚠ SCORE INVALID — {", ".join(reasons)}')
            log_warn(f'  Raw score={total} but does NOT count for competition')
        else:
            log_info(f'✓ SCORE VALID — all {len(self._required_targets)} targets completed, normal landing')

        if not self._attempts_enabled:
            self._publish_score()
            return

        entry = {
            'attempt': self._attempt_number,
            'mode': mode,
            'scores': dict(self.scores),
            'total': total,
            'valid': valid,
            'targets_visited': sorted(self._targets_visited),
            'targets_required': sorted(self._required_targets),
        }
        self._attempt_history.append(entry)
        if total > self._best_total:
            self._best_total = total
        if valid and total > self._best_valid_total:
            self._best_valid_total = total
        remaining = self._max_attempts - self._attempt_number
        validity_tag = '✓ VALID' if valid else '✗ INVALID'
        log_info(f'★ Attempt {self._attempt_number}/{self._max_attempts} finished — '
                 f'{validity_tag} | score: {total} | best valid: {self._best_valid_total} | remaining: {remaining}')
        self._publish_attempt_status()

    def _publish_attempt_status(self):
        """Publish attempt tracking on /vlm/score."""
        msg = String()
        msg.data = json.dumps({
            'attempt': self._attempt_number,
            'max_attempts': self._max_attempts,
            'remaining': self._max_attempts - self._attempt_number,
            'history': self._attempt_history,
            'best_total': self._best_total,
            'best_valid_total': self._best_valid_total,
        })
        self.score_pub.publish(msg)

    def _log_benchmark_event(self, event_name):
        """Logs competition milestones to a CSV file for VLM benchmarking."""
        import csv
        import os
        from datetime import datetime
        vlm_model = self.get_parameter('vlm_model').value.replace(':', '_')
        models_dir = os.path.expanduser('~/VLM_UAV_Sim/VLM')
        os.makedirs(models_dir, exist_ok=True)
        csv_path = os.path.join(models_dir, f"{vlm_model}_benchmark.csv")
        
        file_exists = os.path.isfile(csv_path)
        with open(csv_path, mode='a', newline='') as csv_file:
            writer = csv.writer(csv_file)
            if not file_exists:
                writer.writerow(['timestamp', 'attempt', 'event'])
            writer.writerow([datetime.now().strftime('%Y-%m-%d %H:%M:%S.%f')[:-3], self._attempt_number, event_name])

    def _reset_mission_state(self):
        """Reset all accumulated state so a new mission starts clean.
        Does NOT reset attempt counter or history."""
        if self._attempts_enabled:
            self._attempt_number += 1
            log_info(f'Resetting mission state — Attempt {self._attempt_number}/{self._max_attempts}')
        else:
            log_info('Resetting mission state for new run')
        self._fly_to_crossroad_after = None
        self._t1_centered_x = 0.0
        self._t1_centered_y = 0.0
        self._pre_approach_x = 0.0
        self._pre_approach_y = 0.0
        self._pre_approach_yaw = 0.0
        self._last_crossroad_x = None
        self._last_crossroad_y = None
        self._prev_crossroad_x = None
        self._prev_crossroad_y = None
        self.approach_target_x = 0.0
        self.approach_target_y = 0.0
        self.approach_fly_x = 0.0
        self.approach_fly_y = 0.0
        self.approach_start_time = None
        self.orbit_start_time = None
        self.orbit_center = None
        self.inspection_qr_found = set()
        self.center_ok_time = None
        self._battery_warned = False
        self._low_battery_count = 0
        self._pose_timeout_warned = False
        self._safety_triggered = False
        self._ekf_origin_sent = False
        self._takeoff_saved = False
        self._takeoff_x = 0.0
        self._takeoff_y = 0.0
        self._takeoff_yaw = math.radians(self.get_parameter('pre_landing_yaw_deg').value)
        self._hover_released = False
        self.resume_phase = 'waiting'
        self.gripper_phase = 'idle'
        self._gripper_phase_time = None
        self.orbit_paused_seconds = 0.0
        self._last_nav_progress_time = self.get_clock().now()
        self._current_nav_state = 'IDLE'
        self._turn_anchor_pos = None
        self.scores = {
            'navigation': 0, 'gates': 0, 'delivery': 0,
            'tower_qr': 0, 'building_qr': 0, 'landing': 0,
        }
        self._targets_visited = set()
        self._required_targets = set()
        self._landed_normally = False
        if hasattr(self, 'setpoint_timer'):
            self.destroy_timer(self.setpoint_timer)
            delattr(self, 'setpoint_timer')
        cmd = String()
        cmd.data = "RESET"
        self.command_pub.publish(cmd)

    def start_callback(self, msg: Bool):
        try:
            log_info(f'start_callback: msg.data={msg.data}, state={self.state.name}')
            if msg.data and self.state == MissionState.IDLE:
                if self._attempts_enabled and self._attempt_number >= self._max_attempts:
                    log_warn(f'No attempts remaining ({self._attempt_number}/{self._max_attempts}). Best score: {self._best_total}')
                    self._publish_attempt_status()
                    return
                self._reset_mission_state()
                self._full_mission = True
                self._required_targets = {1, 2, 3, 4}
                if self._attempts_enabled:
                    log_info(f'Full mission START — Attempt {self._attempt_number}/{self._max_attempts}')
                else:
                    log_info('Full mission START signal received (all targets)')
                self.transition_to(MissionState.WAITING_FOR_FCU)
        except Exception as e:
            import traceback
            tb = traceback.format_exc()
            log_error(f'start_callback CRASHED: {e}\n{tb}')
            print(f'\033[91m[MissionManager] start_callback exception:\n{tb}\033[0m', flush=True)

    def mission_n_start_callback(self, msg: Bool, mission_id: int):
        """When /vlm/mission_N_start receives true: set target index (N-1) and start mission."""
        if not msg.data or self.state != MissionState.IDLE:
            return
        if self._attempts_enabled and self._attempt_number >= self._max_attempts:
            log_warn(f'No attempts remaining ({self._attempt_number}/{self._max_attempts}). Best score: {self._best_total}')
            self._publish_attempt_status()
            return
        self._reset_mission_state()
        self._full_mission = False
        target_index = max(0, min(3, mission_id - 1))
        self._required_targets = {mission_id}
        if mission_id != 1:
            try:
                subprocess.Popen(
                    ['gz', 'service', '-s', '/world/vlm_arena/remove',
                     '--reqtype', 'gz.msgs.Entity',
                     '--reptype', 'gz.msgs.Boolean',
                     '--timeout', '2000',
                     '--req', 'name: "x500_vlm_0::package_link", type: LINK'],
                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            except Exception:
                pass
            log_info(f'Package removed from drone (not needed for individual mission {mission_id})')
        log_info(f'Mission {mission_id} START — individual (target index {target_index})')
        req = Int32()
        req.data = target_index
        self.requested_target_pub.publish(req)
        start_msg = Bool()
        start_msg.data = True
        self.mission_start_pub.publish(start_msg)
        self.transition_to(MissionState.WAITING_FOR_FCU)

    def qr_callback(self, msg: String):
        if self.state not in (MissionState.APPROACHING_TOWER, MissionState.INSPECTING_TOWER,
                              MissionState.APPROACHING_BUILDING, MissionState.SCANNING_BUILDING):
            return
        data = msg.data.strip()
        if data and data not in self.inspection_qr_found:
            self.inspection_qr_found.add(data)
            self._log_benchmark_event(f"QR_Found_{data}")
            log_info(f'Inspection QR found: "{data}" (total: {len(self.inspection_qr_found)})')

    def return_to_h_callback(self, msg: Bool):
        """Off path detected: return to H and land."""
        if not msg.data or self.state not in (
            MissionState.WAITING_FOR_ALTITUDE,
            MissionState.SWITCHING_TO_OFFBOARD,
            MissionState.FLYING_TO_CROSSROAD,
            MissionState.DECIDING_DIRECTION,
            MissionState.PASSING_CHALLENGE,
            MissionState.HOVERING_OVER_T1,
            MissionState.APPROACHING_TOWER,
            MissionState.INSPECTING_TOWER,
            MissionState.RETURNING_FROM_TOWER,
            MissionState.APPROACHING_BUILDING,
            MissionState.SCANNING_BUILDING,
            MissionState.RETURNING_FROM_BUILDING,
        ):
            return
        log_warn('★★★ OFF PATH: Returning to H (landing pad) and landing ★★★')
        cmd = String()
        cmd.data = "STOP"
        self.command_pub.publish(cmd)
        self.transition_to(MissionState.RETURN_TO_H)

    def centered_on_t1_callback(self, msg: Bool):
        if msg.data and self.state == MissionState.CENTERING_ON_T1:
            self._t1_centered_x = self._pose_x
            self._t1_centered_y = self._pose_y
            if self.get_parameter('delivery_hover_release').value:
                log_info('✓ Centered on delivery_marker_t1, descending to hover-release altitude')
                self.transition_to(MissionState.HOVERING_OVER_T1)
            else:
                log_info('✓ Centered on delivery_marker_t1, descending to land')
                self.transition_to(MissionState.LANDING_T1)

    def obstacle_detected_callback(self, msg: String):
        """Score gate crossings: +2 for passing, -0.5 for collision (from obstacle_detector)."""
        data = msg.data.strip()
        if ':' not in data:
            return
        color, action = data.split(':', 1)
        if action == 'fly_through' and color == 'yellow':
            self.scores['gates'] += 2
            self._log_benchmark_event(f"Gate_Passed_Yellow")
            log_info(f'Gate PASSED (yellow, fly through) -> +2 pts')
            self._publish_score()
        elif action == 'fly_over' and color == 'red':
            self.scores['gates'] += 2
            self._log_benchmark_event(f"Gate_Passed_Red")
            log_info(f'Gate PASSED (red, fly over) -> +2 pts')
            self._publish_score()
        elif action == 'collision' or color == 'collision':
            gate_color = color if action == 'collision' else action
            self.scores['gates'] -= 0.5
            self._log_benchmark_event(f"Gate_Collision_{gate_color}")
            log_warn(f'Gate COLLISION ({gate_color}) -> -0.5 pts')
            self._publish_score()

    def nav_penalty_callback(self, msg: String):
        """Navigation penalty: -1 for wrong direction or >0.5m off center line."""
        penalty_type = msg.data.strip()
        self.scores['navigation'] -= 1
        log_warn(f'Navigation penalty ({penalty_type}): -1 pt (nav total: {self.scores["navigation"]})')
        self._publish_score()

    def _nav_state_callback(self, msg: String):
        """Track navigation sub-state and reset progress timer on crossroad events."""
        self._current_nav_state = msg.data
        if msg.data in ('TURNING_AT_CROSSROAD', 'CENTERING_ON_CROSSROAD', 'RETURNING_TO_BASE'):
            self._last_nav_progress_time = self.get_clock().now()
        if msg.data == 'TURNING_AT_CROSSROAD':
            self._prev_crossroad_x = self._last_crossroad_x
            self._prev_crossroad_y = self._last_crossroad_y
            self._last_crossroad_x = self._pose_x
            self._last_crossroad_y = self._pose_y

    def target_reached_callback(self, msg: Int32):
        target_id = msg.data
        self._targets_visited.add(target_id)
        self._log_benchmark_event(f"Target_{target_id}_Reached")
        missing = self._required_targets - self._targets_visited
        log_info(f'★★★ MISSION MILESTONE: Target {target_id} Reached ★★★')
        log_info(f'    Targets visited: {sorted(self._targets_visited)} | '
                 f'required: {sorted(self._required_targets)} | '
                 f'remaining: {sorted(missing)}')
        self.scores['navigation'] += 3
        self._publish_score()

        if target_id == 1:
            log_info('Action: Delivering First Aid Kit - centering on delivery marker then landing')
            if self._prev_crossroad_x is not None:
                self._pre_approach_x = self._prev_crossroad_x
                self._pre_approach_y = self._prev_crossroad_y
                log_info(f'  Return point: crossroad before T1 ({self._pre_approach_x:.2f},{self._pre_approach_y:.2f})')
            elif self._last_crossroad_x is not None:
                self._pre_approach_x = self._last_crossroad_x
                self._pre_approach_y = self._last_crossroad_y
            else:
                self._pre_approach_x = self._pose_x
                self._pre_approach_y = self._pose_y
            self._pre_approach_yaw = self._get_current_yaw()
            self._set_front_camera(False)
            self.transition_to(MissionState.CENTERING_ON_T1)
        elif target_id == 2:
            log_info('Action: Approaching Tower for Inspection')
            if self._last_crossroad_x is not None:
                self._pre_approach_x = self._last_crossroad_x
                self._pre_approach_y = self._last_crossroad_y
                log_info(f'  Return point: last crossroad ({self._pre_approach_x:.2f},{self._pre_approach_y:.2f})')
            else:
                self._pre_approach_x = self._pose_x
                self._pre_approach_y = self._pose_y
            self._pre_approach_yaw = self._get_current_yaw()
            self._set_front_camera(True)
            self.transition_to(MissionState.APPROACHING_TOWER)
        elif target_id == 3:
            log_info('Action: Approaching Building for Scan')
            if self._last_crossroad_x is not None:
                self._pre_approach_x = self._last_crossroad_x
                self._pre_approach_y = self._last_crossroad_y
                log_info(f'  Return point: last crossroad ({self._pre_approach_x:.2f},{self._pre_approach_y:.2f})')
            else:
                self._pre_approach_x = self._pose_x
                self._pre_approach_y = self._pose_y
            self._pre_approach_yaw = self._get_current_yaw()
            self._set_front_camera(True)
            self.transition_to(MissionState.APPROACHING_BUILDING)
        elif target_id == 4:
            log_info('Action: Returning to H for final landing')
            self._set_front_camera(False)
            self.transition_to(MissionState.RETURN_TO_H)

    def transition_to(self, new_state):
        log_info(f'Transition: {self.state.name} -> {new_state.name}')
        self.state = new_state
        self.state_entry_time = self.get_clock().now()
        if new_state == MissionState.IDLE:
            self._idle_tick = 0
            self._ready_banner_shown = False
        self.execute_state_entry(new_state)

    def execute_state_entry(self, state):
        if state == MissionState.ARMING:
            self.request_arm()
        elif state == MissionState.EKF_STABILIZATION:
            # Start streaming hold setpoint immediately so PX4 receives setpoints before OFFBOARD
            self._set_hold_setpoint()
            self.stream_setpoints()
        elif state == MissionState.TAKEOFF:
            # Set takeoff setpoint (streaming already active from EKF_STABILIZATION)
            self.set_takeoff_setpoint()
        elif state == MissionState.STREAMING_FOR_OFFBOARD:
            # Setpoints already streaming from TAKEOFF; just wait for PX4 to accept OFFBOARD
            self.publish_setpoint()
        elif state == MissionState.SWITCHING_TO_OFFBOARD:
            self.publish_setpoint()
        elif state == MissionState.WAITING_FOR_ALTITUDE:
            self.publish_setpoint()
        elif state == MissionState.FLYING_TO_CROSSROAD:
            # During LINE_FOLLOWING: no position setpoints (velocity-only, prevents "jumps").
            # All other sub-states: 4 Hz position heartbeat for drift damping.
            self._nav_heartbeat_counter = 0
            self._last_nav_progress_time = self.get_clock().now()
            self.stream_setpoints()
            log_info('FLYING_TO_CROSSROAD: velocity-only during line-follow/return, position heartbeat otherwise')
        elif state == MissionState.RETURN_TO_H:
            # Fly to H (landing pad) at current altitude, then center and land
            hx = self.get_parameter('landing_pad_x').value
            hy = self.get_parameter('landing_pad_y').value
            alt = getattr(self.current_pose.pose.position, 'z', 0.0)
            if not math.isfinite(alt):
                alt = 0.5
            self.target_setpoint.header.stamp = self.get_clock().now().to_msg()
            self.target_setpoint.header.frame_id = self.setpoint_frame_id
            self.target_setpoint.pose.position.x = float(hx)
            self.target_setpoint.pose.position.y = float(hy)
            self.target_setpoint.pose.position.z = max(alt, 0.5)
            self.target_setpoint.pose.orientation = self._valid_orientation()
            self.stream_setpoints()
            log_info(f'Returning to H at ({hx}, {hy}), then centering and landing')
        elif state == MissionState.CENTERING_ON_H:
            # Hold over H center (no descent yet) until within land_xy_tolerance for center_hold_seconds
            self.center_ok_time = None
            hx = self.get_parameter('landing_pad_x').value
            hy = self.get_parameter('landing_pad_y').value
            alt = self.current_pose.pose.position.z
            self.target_setpoint.header.stamp = self.get_clock().now().to_msg()
            self.target_setpoint.header.frame_id = self.setpoint_frame_id
            self.target_setpoint.pose.position.x = float(hx)
            self.target_setpoint.pose.position.y = float(hy)
            self.target_setpoint.pose.position.z = max(alt, 0.5)
            self.target_setpoint.pose.orientation = self._valid_orientation()
            self.stream_setpoints()
            log_info('Centering over H before landing')
        elif state == MissionState.ALIGNING_FOR_TAKEOFF:
            hx = self.get_parameter('landing_pad_x').value
            hy = self.get_parameter('landing_pad_y').value
            alt = self.current_pose.pose.position.z
            target_yaw = self._takeoff_yaw
            self.target_setpoint.header.stamp = self.get_clock().now().to_msg()
            self.target_setpoint.header.frame_id = self.setpoint_frame_id
            self.target_setpoint.pose.position.x = float(hx)
            self.target_setpoint.pose.position.y = float(hy)
            self.target_setpoint.pose.position.z = max(alt, 0.5)
            self.target_setpoint.pose.orientation = self._yaw_quaternion(target_yaw)
            self.stream_setpoints()
            log_info(f'Aligning to takeoff heading {math.degrees(target_yaw):.0f}° before landing')
        elif state == MissionState.CENTERING_ON_T1:
            self._t1_centered_x = self._pose_x
            self._t1_centered_y = self._pose_y
            alt = self.current_pose.pose.position.z
            self.target_setpoint.header.stamp = self.get_clock().now().to_msg()
            self.target_setpoint.header.frame_id = self.setpoint_frame_id
            self.target_setpoint.pose.position.x = float(self._pose_x)
            self.target_setpoint.pose.position.y = float(self._pose_y)
            self.target_setpoint.pose.position.z = max(alt, 0.5)
            self.target_setpoint.pose.orientation = self._valid_orientation()
            msg = Bool()
            msg.data = True
            self.centering_on_t1_pub.publish(msg)
            log_info(f'Centering on T1 at current pos ({self._pose_x:.2f}, {self._pose_y:.2f})')
        elif state == MissionState.HOVERING_OVER_T1:
            cmd = String()
            cmd.data = "STOP"
            self.command_pub.publish(cmd)
            hover_alt = self.get_parameter('delivery_hover_altitude').value
            self.target_setpoint.header.stamp = self.get_clock().now().to_msg()
            self.target_setpoint.header.frame_id = self.setpoint_frame_id
            self.target_setpoint.pose.position.x = float(self._pose_x)
            self.target_setpoint.pose.position.y = float(self._pose_y)
            self.target_setpoint.pose.position.z = float(hover_alt)
            self.target_setpoint.pose.orientation = self._valid_orientation()
            self.stream_setpoints()
            self.publish_setpoint()
            msg = Bool()
            msg.data = False
            self.centering_on_t1_pub.publish(msg)
            log_info(f'Hover-release: descending to {hover_alt:.2f}m at ({self._pose_x:.2f}, {self._pose_y:.2f})')
        elif state == MissionState.LANDING_T1:
            cmd = String()
            cmd.data = "STOP"
            self.command_pub.publish(cmd)
            self.target_setpoint.header.stamp = self.get_clock().now().to_msg()
            self.target_setpoint.header.frame_id = self.setpoint_frame_id
            self.target_setpoint.pose.position.x = float(self._pose_x)
            self.target_setpoint.pose.position.y = float(self._pose_y)
            self.target_setpoint.pose.position.z = 0.0
            self.target_setpoint.pose.orientation = self._valid_orientation()
            self.stream_setpoints()
            self.publish_setpoint()
            log_info(f'Landing on T1 at current pos ({self._pose_x:.2f}, {self._pose_y:.2f})')
        elif state == MissionState.RELEASING_PACKAGE:
            self.gripper_phase = 'opening'
            self._gripper_phase_time = self.get_clock().now()
            self._send_gripper_command(release=True)
            self._sim_drop_package()
            self._publish_gripper_state('opening')
            log_info('Gripper: OPENING to release package...')
        elif state == MissionState.RESUMING_AFTER_DELIVERY:
            self.resume_phase = 'waiting'
            current_yaw = self._get_current_yaw()
            self._resume_yaw = (current_yaw + math.pi) % (2 * math.pi)
            if self._resume_yaw > math.pi:
                self._resume_yaw -= 2 * math.pi
            self._set_hold_setpoint()
            self.target_setpoint.pose.orientation = self._yaw_quaternion(self._resume_yaw)
            self.stream_setpoints()
            log_info(f'Resuming after delivery: turning 180° (was {math.degrees(current_yaw):.0f}° → resume {math.degrees(self._resume_yaw):.0f}°)')
        elif state == MissionState.RETURNING_FROM_DELIVERY:
            self._start_return_from_inspection('Delivery T1')
        elif state == MissionState.APPROACHING_TOWER:
            self._start_approach(
                self.get_parameter('tower_approach_distance').value,
                self.get_parameter('tower_approach_timeout').value,
                self.get_parameter('tower_inspect_altitude').value,
                self.get_parameter('tower_inspect_radius').value,
                'Tower T2',
                target_x=self.get_parameter('tower_t2_x').value,
                target_y=self.get_parameter('tower_t2_y').value,
            )
        elif state == MissionState.APPROACHING_BUILDING:
            self._start_approach(
                self.get_parameter('building_approach_distance').value,
                self.get_parameter('building_approach_timeout').value,
                self.get_parameter('building_inspect_altitude').value,
                self.get_parameter('building_inspect_radius').value,
                'Building T3',
                target_x=self.get_parameter('building_t3_x').value,
                target_y=self.get_parameter('building_t3_y').value,
            )
        elif state == MissionState.INSPECTING_TOWER:
            self._start_orbit_inspection(
                self.approach_target_x,
                self.approach_target_y,
                self.get_parameter('tower_inspect_altitude').value,
                self.get_parameter('tower_inspect_radius').value,
                self.get_parameter('tower_inspect_duration').value,
                'Tower T2',
                arc_degrees=self.get_parameter('tower_inspect_arc_degrees').value,
            )
        elif state == MissionState.RETURNING_FROM_TOWER:
            self._start_return_from_inspection('Tower T2')
        elif state == MissionState.SCANNING_BUILDING:
            self._start_orbit_inspection(
                self.approach_target_x,
                self.approach_target_y,
                self.get_parameter('building_inspect_altitude').value,
                self.get_parameter('building_inspect_radius').value,
                self.get_parameter('building_inspect_duration').value,
                'Building T3',
                arc_degrees=self.get_parameter('building_inspect_arc_degrees').value,
            )
        elif state == MissionState.RETURNING_FROM_BUILDING:
            self._start_return_from_inspection('Building T3')
        elif state == MissionState.SAFETY_LAND:
            if hasattr(self, 'setpoint_timer'):
                self.destroy_timer(self.setpoint_timer)
                delattr(self, 'setpoint_timer')
            self.request_mode("AUTO.LAND")
            log_error('SAFETY LAND: switching to AUTO.LAND — descending at current position')
        elif state == MissionState.SAFETY_RTL:
            tx = self._takeoff_x if self._takeoff_saved else self.get_parameter('landing_pad_x').value
            ty = self._takeoff_y if self._takeoff_saved else self.get_parameter('landing_pad_y').value
            alt = max(getattr(self.current_pose.pose.position, 'z', 1.0), 1.0)
            self.target_setpoint.header.stamp = self.get_clock().now().to_msg()
            self.target_setpoint.header.frame_id = self.setpoint_frame_id
            self.target_setpoint.pose.position.x = float(tx)
            self.target_setpoint.pose.position.y = float(ty)
            self.target_setpoint.pose.position.z = float(alt)
            self.target_setpoint.pose.orientation = self._valid_orientation()
            self.stream_setpoints()
            if self.drone_state.mode != "OFFBOARD":
                self.request_mode("OFFBOARD")
            log_error(f'SAFETY RTL: flying to takeoff ({tx:.2f}, {ty:.2f}) at {alt:.1f}m, then landing')

    def _rc_channel_active(self, channel_number):
        """Check if an RC channel (1-based) is above the configured PWM threshold."""
        idx = channel_number - 1
        if idx < 0 or idx >= len(self._rc_channels):
            return False
        return self._rc_channels[idx] > self._rc_switch_threshold

    def _check_rc_safety(self):
        """Check RC safety switches. Returns True if a safety override was triggered.
        Priority: SAFETY_LAND > SAFETY_RTL > everything else."""
        if not self._rc_safety_enabled or not self._rc_channels:
            return False

        IMMUNE_STATES = (MissionState.IDLE, MissionState.SAFETY_LAND, MissionState.SAFETY_RTL)

        # LAND switch: highest priority -- overrides even SAFETY_RTL
        if self._rc_channel_active(self._rc_land_channel):
            if self.state not in (MissionState.IDLE, MissionState.SAFETY_LAND):
                log_error(f'⚠ RC SAFETY LAND (CH{self._rc_land_channel}) — immediate landing!')
                self._safety_triggered = True
                cmd = String(); cmd.data = "STOP"
                self.command_pub.publish(cmd)
                self.transition_to(MissionState.SAFETY_LAND)
                return True
            if self.state == MissionState.SAFETY_LAND:
                return True

        # RTL switch: second highest -- only if not already landing
        if self._rc_channel_active(self._rc_rtl_channel):
            if self.state not in IMMUNE_STATES:
                log_error(f'⚠ RC SAFETY RTL (CH{self._rc_rtl_channel}) — returning to takeoff point!')
                self._safety_triggered = True
                cmd = String(); cmd.data = "STOP"
                self.command_pub.publish(cmd)
                self.transition_to(MissionState.SAFETY_RTL)
                return True
            if self.state == MissionState.SAFETY_RTL:
                return True

        return False

    def state_loop(self):
        try:
            self._state_loop_impl()
        except Exception as e:
            import traceback
            tb = traceback.format_exc()
            log_error(f'state_loop CRASHED: {e}\n{tb}')
            print(f'\033[91m[MissionManager] state_loop exception:\n{tb}\033[0m', flush=True)

    def _state_loop_impl(self):
        alt = getattr(self.current_pose.pose.position, 'z', 0.0)
        if not math.isfinite(alt):
            alt = 0.0
        status_msg = String()
        status_msg.data = f"STATE:{self.state.name}|MODE:{self.drone_state.mode}|ALT:{alt:.2f}"
        self.status_pub.publish(status_msg)

        if self.state == MissionState.IDLE:
            self._idle_tick += 1

            if not self._ready_banner_shown:
                fcu_ok = self.drone_state.connected
                p = self.current_pose.pose.position
                has_finite = math.isfinite(p.x) and math.isfinite(p.y) and math.isfinite(p.z)
                has_stamp = self.current_pose.header.stamp.sec > 0
                has_nonzero = (abs(p.x) + abs(p.y) + abs(p.z)) > 0.001
                pos_ok = has_finite and (has_stamp or has_nonzero)
                if fcu_ok and pos_ok:
                    self._ready_banner_shown = True
                    banner = (
                        '\n'
                        '╔══════════════════════════════════════════════════════╗\n'
                        '║           VLM MISSION SYSTEM — READY               ║\n'
                        '║                                                      ║\n'
                        f'║  FCU: connected   Mode: {self.drone_state.mode:<10s}              ║\n'
                        f'║  Position: ({p.x:+.2f}, {p.y:+.2f}, {p.z:+.2f})                 ║\n'
                        f'║  Battery:  {self._battery_voltage:.1f} V                              ║\n'
                        '║                                                      ║\n'
                        '║  Publish Bool(true) to one of:                       ║\n'
                        '║    /vlm/mission_start   → Full mission (all targets)║\n'
                        '║    /vlm/mission_1_start → Mission 1 (delivery)      ║\n'
                        '║    /vlm/mission_2_start → Mission 2 (tower)         ║\n'
                        '║    /vlm/mission_3_start → Mission 3 (building)      ║\n'
                        '║    /vlm/mission_4_start → Mission 4 (landing)       ║\n'
                        '╚══════════════════════════════════════════════════════╝'
                    )
                    print(f'\033[92m{banner}\033[0m', flush=True)
                    log_info('System READY — awaiting mission start command')
                elif self._idle_tick % 5 == 1:
                    parts = []
                    if not fcu_ok:
                        parts.append('FCU not connected')
                    if not pos_ok:
                        parts.append('No valid position')
                    log_info(f'Waiting for system ready: {", ".join(parts)}')

            elif self._idle_tick % 30 == 0:
                log_info(f'IDLE heartbeat (tick={self._idle_tick}, mode={self.drone_state.mode})')

        now = self.get_clock().now()
        duration = (now - self.state_entry_time).nanoseconds / 1e9

        # ─── HIGHEST PRIORITY: RC safety switches ───
        if self._check_rc_safety():
            self._state_loop_safety(duration)
            return

        # Safety: battery voltage check with hysteresis (skip if min_battery_voltage is 0 = disabled)
        if (self.min_battery_voltage > 0.0 and self._battery_voltage > 1.0
                and self.state not in (MissionState.IDLE, MissionState.ALIGNING_FOR_TAKEOFF, MissionState.LANDING,
                                       MissionState.SAFETY_LAND, MissionState.SAFETY_RTL)):
            if self._battery_voltage < self.min_battery_voltage:
                self._low_battery_count = getattr(self, '_low_battery_count', 0) + 1
            else:
                self._low_battery_count = 0
            if self._low_battery_count >= 3:
                if not self._battery_warned:
                    log_error(f'LOW BATTERY: {self._battery_voltage:.1f}V < {self.min_battery_voltage:.1f}V '
                              f'({self._low_battery_count} consecutive) - emergency landing')
                    self._battery_warned = True
                self.request_mode("AUTO.LAND")
                self.transition_to(MissionState.SAFETY_LAND)
                return

        # Safety: pose timeout (no pose for too long while flying)
        if self.state not in (MissionState.IDLE, MissionState.WAITING_FOR_FCU,
                              MissionState.WAITING_FOR_POSITION_OK, MissionState.EKF_STABILIZATION,
                              MissionState.ARMING, MissionState.WAITING_FOR_ARM_STABILITY,
                              MissionState.SAFETY_LAND, MissionState.SAFETY_RTL):
            pose_age = time.time() - self._last_pose_time
            if self.pose_timeout_seconds > 0 and pose_age > self.pose_timeout_seconds:
                if not self._pose_timeout_warned:
                    log_error(f'POSE TIMEOUT: no pose for {pose_age:.1f}s - switching to AUTO.LAND')
                    self._pose_timeout_warned = True
                self.request_mode("AUTO.LAND")
                return

        if self.state == MissionState.WAITING_FOR_FCU:
            if self.drone_state.connected:
                log_info('✓ Drone connected!')
                if self._set_ekf_origin and not self._ekf_origin_sent:
                    self._send_ekf_origin()
                self.transition_to(MissionState.WAITING_FOR_POSITION_OK)
            elif int(duration) % 10 == 0 and int(duration) > 0:
                log_info(f'Waiting for FCU connection... ({int(duration)}s)', throttle=10.0)

        elif self.state == MissionState.WAITING_FOR_POSITION_OK:
            # Check for a valid local position estimate (equivalent to health.is_local_position_ok)
            # Both position and timestamp must be valid for a reliable estimate
            p = self.current_pose.pose.position
            has_valid_position = math.isfinite(p.x) and math.isfinite(p.y) and math.isfinite(p.z)
            has_valid_stamp = self.current_pose.header.stamp.sec > 0
            
            # Additional check: in SITL, an uninitialized EKF often reports exactly 0.0, 0.0, 0.0 
            # without a valid timestamp. We want to wait for the first non-zero or stamped update.
            is_initialized = has_valid_stamp and has_valid_position
            
            if is_initialized:
                log_info(f'✓ Local position estimate OK: ({p.x:.2f}, {p.y:.2f}, {p.z:.2f})')
                self.transition_to(MissionState.EKF_STABILIZATION)
            else:
                if int(duration) % 5 == 0:
                    log_info(f'Waiting for local position estimate... (stamp={has_valid_stamp}, pos={has_valid_position})', throttle=5.0)

        elif self.state == MissionState.EKF_STABILIZATION:
            if duration > self.ekf_stab_seconds:
                log_info('✓ EKF stabilization complete')
                self.transition_to(MissionState.ARMING)
            else:
                log_info(f'Stabilizing EKF... {self.ekf_stab_seconds - duration:.1f}s', throttle=2.0)

        elif self.state == MissionState.ARMING:
            if self.drone_state.armed:
                if not self._takeoff_saved:
                    self._takeoff_x = self._pose_x
                    self._takeoff_y = self._pose_y
                    self._takeoff_yaw = self._get_current_yaw()
                    self._takeoff_saved = True
                    log_info(f'Takeoff position saved: ({self._takeoff_x:.2f}, {self._takeoff_y:.2f}), yaw={math.degrees(self._takeoff_yaw):.0f}°')
                log_info('✓ Drone armed!')
                self.transition_to(MissionState.WAITING_FOR_ARM_STABILITY)
            else:
                self.request_arm()

        elif self.state == MissionState.WAITING_FOR_ARM_STABILITY:
            # Short delay after arm before takeoff (EKF already stabilized)
            if duration > 1.0:
                self.transition_to(MissionState.TAKEOFF)
            else:
                log_info(f'Waiting for arm stability... {1.0 - duration:.1f}s', throttle=2.0)

        elif self.state == MissionState.TAKEOFF:
            # Immediately start streaming setpoints for takeoff
            log_info('✓ Takeoff setpoint configured')
            self.transition_to(MissionState.STREAMING_FOR_OFFBOARD)

        elif self.state == MissionState.WAITING_FOR_ALTITUDE:
            # Keep publishing setpoints during altitude climb
            self.publish_setpoint()
            target_alt = self.get_parameter('target_altitude').value
            if alt > (target_alt * 0.9):
                if self._fly_to_crossroad_after is None:
                    log_info(f'✓ Altitude reached ({alt:.2f}m)')
                    cmd = String()
                    cmd.data = "NAVIGATE:START"
                    self.command_pub.publish(cmd)
                    # Delay transition so navigation receives NAVIGATE:START and publishes velocity before we stop position setpoints (avoids PX4 "invalid setpoints" / blind land)
                    self._fly_to_crossroad_after = self.get_clock().now() + Duration(seconds=0.35)
                if self._fly_to_crossroad_after is not None and self.get_clock().now() >= self._fly_to_crossroad_after:
                    self._fly_to_crossroad_after = None
                    self.transition_to(MissionState.FLYING_TO_CROSSROAD)
        
        elif self.state == MissionState.STREAMING_FOR_OFFBOARD:
            # Keep publishing setpoints (already streaming since TAKEOFF)
            self.publish_setpoint()
            # Wait 2.5s so PX4 receives many setpoints and EKF has time to settle before OFFBOARD
            if duration > 2.5:
                self.transition_to(MissionState.SWITCHING_TO_OFFBOARD)

        elif self.state == MissionState.SWITCHING_TO_OFFBOARD:
            # Keep publishing setpoints
            self.publish_setpoint()
            if self.drone_state.mode == "OFFBOARD":
                log_info('✓ Offboard mode active!')
                self.transition_to(MissionState.WAITING_FOR_ALTITUDE)
            else:
                self.request_mode("OFFBOARD")

        elif self.state == MissionState.FLYING_TO_CROSSROAD:
            timeout = self.get_parameter('mission_flying_timeout').value
            since_progress = (now - self._last_nav_progress_time).nanoseconds / 1e9
            if timeout > 0 and since_progress > timeout:
                log_warn(f'No QR progress for {since_progress:.0f}s (limit {timeout:.0f}s) — returning to base')
                cmd = String()
                cmd.data = "STOP"
                self.command_pub.publish(cmd)
                self.transition_to(MissionState.RETURN_TO_H)

        elif self.state == MissionState.RETURN_TO_H:
            self.publish_setpoint()
            hx = self.get_parameter('landing_pad_x').value
            hy = self.get_parameter('landing_pad_y').value
            tol = self.get_parameter('return_to_h_xy_tolerance').value
            px = getattr(self.current_pose.pose.position, 'x', 0.0)
            py = getattr(self.current_pose.pose.position, 'y', 0.0)
            if not math.isfinite(px):
                px = 0.0
            if not math.isfinite(py):
                py = 0.0
            dx = px - hx
            dy = py - hy
            dist_xy = (dx * dx + dy * dy) ** 0.5
            if dist_xy < tol:
                log_info('✓ Near H, centering over landing pad before landing')
                self.transition_to(MissionState.CENTERING_ON_H)

        elif self.state == MissionState.CENTERING_ON_H:
            self.publish_setpoint()
            hx = self.get_parameter('landing_pad_x').value
            hy = self.get_parameter('landing_pad_y').value
            land_tol = self.get_parameter('land_xy_tolerance').value
            hold_sec = self.get_parameter('center_hold_seconds').value
            dx = self.current_pose.pose.position.x - hx
            dy = self.current_pose.pose.position.y - hy
            dist_xy = (dx * dx + dy * dy) ** 0.5
            if dist_xy < land_tol:
                if self.center_ok_time is None:
                    self.center_ok_time = now
                else:
                    elapsed = (now - self.center_ok_time).nanoseconds / 1e9
                    if elapsed >= hold_sec:
                        log_info('✓ Centered over H, aligning heading for next takeoff')
                        self.transition_to(MissionState.ALIGNING_FOR_TAKEOFF)
            else:
                self.center_ok_time = None

        elif self.state == MissionState.ALIGNING_FOR_TAKEOFF:
            target_yaw = self._takeoff_yaw
            yaw_tol = self.get_parameter('pre_landing_yaw_tolerance').value
            current_yaw = self._get_current_yaw()
            yaw_error = (target_yaw - current_yaw + math.pi) % (2 * math.pi) - math.pi
            self.target_setpoint.pose.orientation = self._yaw_quaternion(target_yaw)
            self.publish_setpoint()
            elapsed = (now - self.state_entry_time).nanoseconds / 1e9
            if abs(yaw_error) < yaw_tol:
                log_info(f'✓ Aligned to takeoff heading {math.degrees(target_yaw):.0f}° (err={math.degrees(yaw_error):.1f}°), descending to land')
                self.transition_to(MissionState.LANDING)
            elif elapsed > 20.0:
                log_warn(f'Alignment timeout ({elapsed:.1f}s, err={math.degrees(yaw_error):.1f}°), landing anyway')
                self.transition_to(MissionState.LANDING)
            elif int(elapsed) % 3 == 0 and int(elapsed) > 0:
                log_info(f'Aligning: yaw={math.degrees(current_yaw):.0f}° → {math.degrees(target_yaw):.0f}° err={math.degrees(yaw_error):.1f}°')

        elif self.state == MissionState.LANDING:
            hx = self.get_parameter('landing_pad_x').value
            hy = self.get_parameter('landing_pad_y').value
            hz = self.get_parameter('landing_pad_z').value
            current_z = self.current_pose.pose.position.z
            descent_rate = 0.3
            target_z = max(float(hz), current_z - descent_rate * 1.0)
            self.target_setpoint.pose.position.x = float(hx)
            self.target_setpoint.pose.position.y = float(hy)
            self.target_setpoint.pose.position.z = target_z
            self.publish_setpoint()
            alt = self.current_pose.pose.position.z
            landed_thresh = self.get_parameter('landed_altitude_threshold').value
            if alt < landed_thresh:
                self.request_mode("AUTO.LAND")
                if hasattr(self, 'setpoint_timer'):
                    self.destroy_timer(self.setpoint_timer)
                    delattr(self, 'setpoint_timer')
                self._request_disarm()
                px = getattr(self.current_pose.pose.position, 'x', 0.0)
                py = getattr(self.current_pose.pose.position, 'y', 0.0)
                dist_to_pad = math.hypot(px - hx, py - hy)
                if dist_to_pad < 0.5:
                    self.scores['landing'] += 2
                    log_info(f'✓ Landed on H (dist={dist_to_pad:.2f}m) -> +2 pts')
                else:
                    self.scores['landing'] -= 0.5
                    log_warn(f'Landed OFF pad (dist={dist_to_pad:.2f}m) -> -0.5 pts')
                self._landed_normally = True
                self._publish_score()
                self._finish_attempt()
                log_info('★★★ MISSION COMPLETE ★★★')
                self.transition_to(MissionState.IDLE)

        elif self.state == MissionState.CENTERING_ON_T1:
            if duration > 15.0:
                if self.get_parameter('delivery_hover_release').value:
                    log_warn(f'T1 centering timeout ({duration:.0f}s) - hover-release at current position')
                    self.transition_to(MissionState.HOVERING_OVER_T1)
                else:
                    log_warn(f'T1 centering timeout ({duration:.0f}s) - landing at current position')
                    self.transition_to(MissionState.LANDING_T1)

        elif self.state == MissionState.HOVERING_OVER_T1:
            self.publish_setpoint()
            hover_alt = self.get_parameter('delivery_hover_altitude').value
            alt = self.current_pose.pose.position.z
            if alt < hover_alt + 0.15:
                log_info(f'✓ At hover-release altitude ({alt:.2f}m)')
                self._score_delivery()
                self._hover_released = True
                if self.gripper_enabled:
                    self.transition_to(MissionState.RELEASING_PACKAGE)
                else:
                    self.transition_to(MissionState.RESUMING_AFTER_DELIVERY)
            elif duration > 15.0:
                log_warn(f'Hover descent timeout ({duration:.0f}s, alt={alt:.2f}m), releasing anyway')
                self._score_delivery()
                self._hover_released = True
                if self.gripper_enabled:
                    self.transition_to(MissionState.RELEASING_PACKAGE)
                else:
                    self.transition_to(MissionState.RESUMING_AFTER_DELIVERY)

        elif self.state == MissionState.LANDING_T1:
            self.target_setpoint.pose.position.z = 0.0
            self.publish_setpoint()
            alt = self.current_pose.pose.position.z
            landed_thresh = self.get_parameter('landed_altitude_threshold').value
            if alt < landed_thresh:
                log_info('✓ Landed on T1 (Mission 1 complete)')
                if hasattr(self, 'setpoint_timer'):
                    self.destroy_timer(self.setpoint_timer)
                    delattr(self, 'setpoint_timer')
                msg = Bool()
                msg.data = False
                self.centering_on_t1_pub.publish(msg)
                self._score_delivery()
                self._hover_released = False
                if self.gripper_enabled:
                    self.transition_to(MissionState.RELEASING_PACKAGE)
                else:
                    self.transition_to(MissionState.RESUMING_AFTER_DELIVERY)

        elif self.state == MissionState.RELEASING_PACKAGE:
            self._state_loop_releasing(duration)

        elif self.state == MissionState.RESUMING_AFTER_DELIVERY:
            self._state_loop_resuming(duration)

        elif self.state == MissionState.RETURNING_FROM_DELIVERY:
            self._state_loop_return_from_inspection(duration)

        elif self.state == MissionState.APPROACHING_TOWER:
            self._state_loop_approach(duration, MissionState.INSPECTING_TOWER)

        elif self.state == MissionState.INSPECTING_TOWER:
            self._state_loop_orbit(duration, 'tower')

        elif self.state == MissionState.RETURNING_FROM_TOWER:
            self._state_loop_return_from_inspection(duration)

        elif self.state == MissionState.APPROACHING_BUILDING:
            self._state_loop_approach(duration, MissionState.SCANNING_BUILDING)

        elif self.state == MissionState.SCANNING_BUILDING:
            self._state_loop_orbit(duration, 'building')

        elif self.state == MissionState.RETURNING_FROM_BUILDING:
            self._state_loop_return_from_inspection(duration)

    # ─── RELEASING_PACKAGE sub-state machine ───

    def _state_loop_releasing(self, duration):
        """Sub-state machine for gripper-based package release on T1."""
        now = self.get_clock().now()
        phase_elapsed = (now - self._gripper_phase_time).nanoseconds / 1e9

        open_wait = self.get_parameter('gripper_open_wait_seconds').value
        confirm_wait = self.get_parameter('gripper_confirm_seconds').value

        if self.gripper_phase == 'opening':
            if phase_elapsed >= open_wait:
                log_info('✓ Gripper open - confirming release...')
                self.gripper_phase = 'confirming'
                self._gripper_phase_time = now
                self._publish_gripper_state('released')
        elif self.gripper_phase == 'confirming':
            if phase_elapsed >= confirm_wait:
                log_info('✓ Package released - closing gripper')
                self._send_gripper_command(release=False)
                self.gripper_phase = 'closing'
                self._gripper_phase_time = now
                self._publish_gripper_state('closing')
        elif self.gripper_phase == 'closing':
            if phase_elapsed >= 1.0:
                log_info('✓ Gripper closed, proceeding to resume')
                self.gripper_phase = 'idle'
                self._publish_gripper_state('closed')
                self.transition_to(MissionState.RESUMING_AFTER_DELIVERY)

    def _send_gripper_command(self, release: bool):
        """Send MAV_CMD_DO_SET_ACTUATOR (187) via MAVROS CommandLong."""
        if not (MAVROS_AVAILABLE and hasattr(self, 'cmd_long_client')):
            log_warn('MAVROS CommandLong not available - gripper command skipped')
            return
        if not self.cmd_long_client.service_is_ready():
            log_warn('CommandLong service not ready - gripper command deferred')
            return

        idx = self.get_parameter('gripper_actuator_index').value
        value = (self.get_parameter('gripper_open_value').value if release
                 else self.get_parameter('gripper_close_value').value)

        req = CommandLong.Request()
        req.command = 187  # MAV_CMD_DO_SET_ACTUATOR
        req.param1 = float(value) if idx == 1 else float('nan')
        req.param2 = float(value) if idx == 2 else float('nan')
        req.param3 = float(value) if idx == 3 else float('nan')
        req.param4 = float(value) if idx == 4 else float('nan')
        req.param5 = float(value) if idx == 5 else float('nan')
        req.param6 = float(value) if idx == 6 else float('nan')
        req.param7 = 0.0
        self.cmd_long_client.call_async(req)
        action = 'OPEN' if release else 'CLOSE'
        log_info(f'Gripper cmd: {action} (actuator {idx}, value {value})')

    def _publish_gripper_state(self, state_str: str):
        """Publish gripper state on /vlm/gripper_state for debug visualization."""
        msg = String()
        msg.data = state_str
        self.gripper_state_pub.publish(msg)

    def _sim_drop_package(self):
        """Spawn a dynamic delivery_package at the drone's current position (sim only).
        The package falls under gravity, giving the visual drop effect.
        Also removes the static package visual from the drone model."""
        px, py, pz = float(self._pose_x), float(self._pose_y), float(self._pose_z)
        pkg_z = pz - 0.025
        try:
            sdf_path = self._find_model_sdf('delivery_package')
            if sdf_path is None:
                log_warn('delivery_package model.sdf not found in GZ_SIM_RESOURCE_PATH or workspace')
                return
            req = (f'sdf_filename: "{sdf_path}", name: "dropped_package", '
                   f'pose: {{position: {{x: {px}, y: {py}, z: {pkg_z}}}}}')
            subprocess.Popen(
                ['gz', 'service', '-s', '/world/vlm_arena/create',
                 '--reqtype', 'gz.msgs.EntityFactory',
                 '--reptype', 'gz.msgs.Boolean',
                 '--timeout', '3000', '--req', req],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            log_info(f'Sim: spawning dropped_package at ({px:.2f}, {py:.2f}, {pkg_z:.2f})')
            subprocess.Popen(
                ['gz', 'service', '-s', '/world/vlm_arena/remove',
                 '--reqtype', 'gz.msgs.Entity',
                 '--reptype', 'gz.msgs.Boolean',
                 '--timeout', '3000',
                 '--req', 'name: "x500_vlm_0::package_link", type: LINK'],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except Exception as e:
            log_warn(f'Sim drop package failed: {e}')

    def _find_model_sdf(self, model_name: str):
        """Search for a Gazebo model SDF in GZ_SIM_RESOURCE_PATH and common workspace paths."""
        resource_paths = os.environ.get('GZ_SIM_RESOURCE_PATH', '').split(':')
        for rp in resource_paths:
            if not rp:
                continue
            candidate = os.path.join(rp, model_name, 'model.sdf')
            if os.path.isfile(candidate):
                return os.path.realpath(candidate)
        script_dir = os.path.dirname(os.path.abspath(__file__))
        fallbacks = [
            os.path.join(script_dir, '..', '..', 'uav_simulator', 'models'),
            os.path.join(script_dir, '..', '..', '..', 'src', 'uav_simulator', 'models'),
            os.path.join(script_dir, '..', '..', '..', '..', 'src', 'uav_simulator', 'models'),
        ]
        for fb in fallbacks:
            candidate = os.path.realpath(os.path.join(fb, model_name, 'model.sdf'))
            if os.path.isfile(candidate):
                return candidate
        return None

    # ─── Safety state handler (RC override) ───

    def _state_loop_safety(self, duration):
        """Handle SAFETY_LAND and SAFETY_RTL states."""
        if self.state == MissionState.SAFETY_LAND:
            if self.drone_state.mode != "AUTO.LAND":
                self.request_mode("AUTO.LAND")
            alt = getattr(self.current_pose.pose.position, 'z', 0.0)
            landed_thresh = self.get_parameter('landed_altitude_threshold').value
            if not self.drone_state.armed or alt < landed_thresh:
                log_info('★ SAFETY LAND complete — drone landed')
                if hasattr(self, 'setpoint_timer'):
                    self.destroy_timer(self.setpoint_timer)
                    delattr(self, 'setpoint_timer')
                self._finish_attempt()
                self.transition_to(MissionState.IDLE)

        elif self.state == MissionState.SAFETY_RTL:
            self.publish_setpoint()
            if self.drone_state.mode != "OFFBOARD":
                self.request_mode("OFFBOARD")
            tx = self._takeoff_x if self._takeoff_saved else self.get_parameter('landing_pad_x').value
            ty = self._takeoff_y if self._takeoff_saved else self.get_parameter('landing_pad_y').value
            dx = self._pose_x - tx
            dy = self._pose_y - ty
            dist_xy = math.hypot(dx, dy)
            log_info(f'SAFETY RTL: dist to home = {dist_xy:.2f}m', throttle=2.0)
            if dist_xy < 0.8:
                log_info('★ SAFETY RTL: reached home — switching to AUTO.LAND')
                if hasattr(self, 'setpoint_timer'):
                    self.destroy_timer(self.setpoint_timer)
                    delattr(self, 'setpoint_timer')
                self.request_mode("AUTO.LAND")
                self.transition_to(MissionState.SAFETY_LAND)

    # ─── RESUMING_AFTER_DELIVERY sub-state machine ───

    def _state_loop_resuming(self, duration):
        """Sub-state machine for re-arming and taking off after T1 delivery.
        When hover-release was used, the drone is still armed and in OFFBOARD
        so it skips straight to climbing."""
        if self.resume_phase == 'waiting':
            wait_time = 1.0 if self._hover_released else 3.0
            if duration >= wait_time:
                if self._hover_released and self.drone_state.armed:
                    log_info('Hover-release: still armed, climbing directly')
                    self.set_takeoff_setpoint(yaw_override=self._resume_yaw)
                    self.stream_setpoints()
                    self.resume_phase = 'climbing'
                else:
                    log_info('Delivery wait done, re-arming')
                    self.resume_phase = 'arming'
        elif self.resume_phase == 'arming':
            self.publish_setpoint()
            if self.drone_state.armed:
                log_info('✓ Re-armed after delivery')
                self._set_hold_setpoint()
                self.target_setpoint.pose.orientation = self._yaw_quaternion(self._resume_yaw)
                self.stream_setpoints()
                self.resume_phase = 'streaming'
                self._resume_sub_time = self.get_clock().now()
            else:
                self.request_arm()
                log_info(f'Re-arm attempt... mode={self.drone_state.mode} armed={self.drone_state.armed}', throttle=3.0)
        elif self.resume_phase == 'streaming':
            self.publish_setpoint()
            sub_elapsed = (self.get_clock().now() - self._resume_sub_time).nanoseconds / 1e9
            if sub_elapsed > 2.5:
                self.resume_phase = 'switching'
        elif self.resume_phase == 'switching':
            self.set_takeoff_setpoint(yaw_override=self._resume_yaw)
            self.publish_setpoint()
            if self.drone_state.mode == "OFFBOARD":
                log_info('✓ OFFBOARD re-engaged after delivery')
                self.resume_phase = 'climbing'
            else:
                self.request_mode("OFFBOARD")
        elif self.resume_phase == 'climbing':
            self.publish_setpoint()
            alt = getattr(self.current_pose.pose.position, 'z', 0.0)
            if not math.isfinite(alt):
                alt = 0.0
            target_alt = self.get_parameter('target_altitude').value
            target_yaw = self._resume_yaw
            current_yaw = self._get_current_yaw()
            yaw_error = (target_yaw - current_yaw + math.pi) % (2 * math.pi) - math.pi
            alt_ok = alt > target_alt * 0.9
            yaw_ok = abs(yaw_error) < 0.25
            if alt_ok and yaw_ok:
                nav_targets = self._required_targets - {4}
                nav_done = nav_targets.issubset(self._targets_visited)
                if nav_done and self._full_mission:
                    log_info(f'✓ All inspection targets complete after delivery — navigating toward landing pad')
                    clear_cmd = String()
                    clear_cmd.data = "CLEAR_QR_DIRECTION"
                    self.command_pub.publish(clear_cmd)
                    cmd = String()
                    cmd.data = "NAVIGATE:START"
                    self.command_pub.publish(cmd)
                    self.transition_to(MissionState.FLYING_TO_CROSSROAD)
                elif self._full_mission:
                    log_info(f'✓ Altitude and heading OK (alt={alt:.2f}m, yaw_err={math.degrees(yaw_error):.1f}°), returning to crossroad to continue mission')
                    self.transition_to(MissionState.RETURNING_FROM_DELIVERY)
                else:
                    log_info(f'✓ Individual mission: returning to H via route (alt={alt:.2f}m, yaw_err={math.degrees(yaw_error):.1f}°)')
                    cmd = String()
                    cmd.data = "RETURN_TO_BASE"
                    self.command_pub.publish(cmd)
                    self.transition_to(MissionState.FLYING_TO_CROSSROAD)
            elif alt_ok and not yaw_ok:
                log_info(f'Altitude OK but aligning heading (err={math.degrees(yaw_error):.1f}°)', throttle=2.0)

    # ─── Approach logic (advance toward tower/building before orbiting) ───

    def _start_approach(self, distance, timeout, altitude, orbit_radius, label,
                        target_x=None, target_y=None):
        """Fly toward the orbit perimeter of a target structure.

        If target_x/target_y are given, they are used as the exact orbit center.
        Otherwise, the center is estimated as (drone_pos + distance * heading).
        The drone flies to the orbit perimeter (orbit center minus orbit_radius
        from the approach direction).
        """
        cmd = String()
        cmd.data = "STOP"
        self.command_pub.publish(cmd)

        yaw = self._get_current_yaw()
        has_explicit_target = (target_x is not None and target_y is not None
                                and not (target_x == 0.0 and target_y == 0.0))
        if has_explicit_target:
            self.approach_target_x = float(target_x)
            self.approach_target_y = float(target_y)
        else:
            self.approach_target_x = self._pose_x + distance * math.cos(yaw)
            self.approach_target_y = self._pose_y + distance * math.sin(yaw)

        actual_dist = math.hypot(self.approach_target_x - self._pose_x,
                                  self.approach_target_y - self._pose_y)
        if actual_dist > 0.01:
            unit_dx = (self._pose_x - self.approach_target_x) / actual_dist
            unit_dy = (self._pose_y - self.approach_target_y) / actual_dist
        else:
            unit_dx, unit_dy = 1.0, 0.0
        self.approach_fly_x = self.approach_target_x + orbit_radius * unit_dx
        self.approach_fly_y = self.approach_target_y + orbit_radius * unit_dy
        fly_distance = math.hypot(self.approach_fly_x - self._pose_x,
                                  self.approach_fly_y - self._pose_y)
        self.approach_timeout = timeout
        self.approach_start_time = self.get_clock().now()
        self.inspection_qr_found = set()

        self.target_setpoint.header.stamp = self.get_clock().now().to_msg()
        self.target_setpoint.header.frame_id = self.setpoint_frame_id
        self.target_setpoint.pose.position.x = float(self.approach_fly_x)
        self.target_setpoint.pose.position.y = float(self.approach_fly_y)
        self.target_setpoint.pose.position.z = float(altitude)
        self.target_setpoint.pose.orientation = self._yaw_quaternion(yaw)
        self.stream_setpoints()
        self.publish_setpoint()
        log_info(
            f'Approaching {label}: from ({self._pose_x:.2f},{self._pose_y:.2f}) '
            f'fly {fly_distance:.1f}m at yaw={math.degrees(yaw):.0f}°, '
            f'fly_to=({self.approach_fly_x:.2f},{self.approach_fly_y:.2f}), '
            f'orbit_center=({self.approach_target_x:.2f},{self.approach_target_y:.2f}), '
            f'alt={altitude:.1f}m'
        )

    def _state_loop_approach(self, duration, next_state):
        """Fly toward orbit perimeter, transition to next_state when close enough or timeout."""
        if self.approach_start_time is None:
            self.transition_to(next_state)
            return

        self.publish_setpoint()

        dx = self.approach_fly_x - self._pose_x
        dy = self.approach_fly_y - self._pose_y
        dist = math.hypot(dx, dy)

        elapsed = (self.get_clock().now() - self.approach_start_time).nanoseconds / 1e9

        if dist < self.approach_reached_dist:
            log_info(f'Approach complete: at orbit perimeter (dist={dist:.2f}m, elapsed={elapsed:.1f}s)')
            self.approach_start_time = None
            self.transition_to(next_state)
            return

        if elapsed >= self.approach_timeout:
            log_warn(f'Approach timeout ({elapsed:.1f}s >= {self.approach_timeout}s), dist={dist:.2f}m. Starting inspection at current position.')
            self.approach_start_time = None
            self.transition_to(next_state)
            return

        log_info(f'Approaching: dist={dist:.2f}m, elapsed={elapsed:.1f}s/{self.approach_timeout}s',
                 throttle=2.0)

    # ─── Orbit inspection logic ───

    def _start_orbit_inspection(self, cx, cy, alt, radius, duration, label, arc_degrees=360.0):
        """Initialize orbit inspection around a target.

        arc_degrees controls how much of the circle to sweep:
        - 360 = full circle (starts at drone's current position)
        - <360 = partial arc centered on the approach direction so the
          drone inspects the face of the structure closest to the path.
        """
        cmd = String()
        cmd.data = "STOP"
        self.command_pub.publish(cmd)
        self.orbit_center = (float(cx), float(cy))
        self.orbit_radius = float(radius)
        self.orbit_altitude = float(alt)
        self.orbit_duration = float(duration)
        self.orbit_arc_radians = math.radians(float(arc_degrees))
        self.orbit_start_time = self.get_clock().now()
        self.orbit_paused_seconds = 0.0
        self.orbit_max_pos_error = self.get_parameter('orbit_max_position_error').value
        pre_approach_qrs = self.inspection_qr_found
        self.inspection_qr_found = set()
        if pre_approach_qrs:
            self.inspection_qr_found.update(pre_approach_qrs)
            log_info(f'Kept {len(pre_approach_qrs)} QR(s) from approach: {list(pre_approach_qrs)}')

        approach_theta = math.atan2(
            self._pose_y - cy, self._pose_x - cx
        )
        if self.orbit_arc_radians >= 2.0 * math.pi - 0.01:
            self.orbit_theta_offset = approach_theta
        else:
            self.orbit_theta_offset = approach_theta - self.orbit_arc_radians / 2.0

        self.stream_setpoints()
        log_info(
            f'Starting orbit inspection of {label} at center=({cx:.2f},{cy:.2f}), '
            f'r={radius}m, alt={alt}m, dur={duration}s, '
            f'arc={arc_degrees:.0f}°, θ₀={math.degrees(self.orbit_theta_offset):.0f}° '
            f'(drone at {self._pose_x:.2f},{self._pose_y:.2f})'
        )

    def _yaw_quaternion(self, yaw_rad):
        """Create a quaternion from a yaw angle (radians, ENU)."""
        return Quaternion(
            x=0.0,
            y=0.0,
            z=float(math.sin(yaw_rad / 2.0)),
            w=float(math.cos(yaw_rad / 2.0))
        )

    def _send_ekf_origin(self):
        """Start periodic publishing of GPS global origin so PX4 EKF has a NED
        reference frame.  Required for VIO setups without GPS.
        Publishes every 1s for 10s to ensure PX4 receives it."""
        self._ekf_origin_lat = self.get_parameter('ekf_origin_lat').value
        self._ekf_origin_lon = self.get_parameter('ekf_origin_lon').value
        self._ekf_origin_alt = self.get_parameter('ekf_origin_alt').value
        self._ekf_origin_count = 0
        self._ekf_origin_timer = self.create_timer(1.0, self._ekf_origin_tick)
        self._ekf_origin_sent = True
        log_info(f'EKF origin publish started: lat={self._ekf_origin_lat}, '
                 f'lon={self._ekf_origin_lon}, alt={self._ekf_origin_alt}')

    def _ekf_origin_tick(self):
        """Periodic callback that publishes the EKF origin until confirmed."""
        self._ekf_origin_count += 1
        msg = GeoPointStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.position.latitude = float(self._ekf_origin_lat)
        msg.position.longitude = float(self._ekf_origin_lon)
        msg.position.altitude = float(self._ekf_origin_alt)
        self.gp_origin_pub.publish(msg)
        if self._ekf_origin_count >= 10:
            self.destroy_timer(self._ekf_origin_timer)
            log_info(f'EKF origin publish complete ({self._ekf_origin_count} msgs sent)')

    def _get_current_yaw(self):
        """Extract yaw (radians) from the current pose quaternion."""
        q = self.current_pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny, cosy)

    def _update_orbit_setpoint(self):
        """Recompute orbit position at 20Hz for smooth circular path."""
        if self.orbit_start_time is None or self.orbit_center is None:
            return
        cx, cy = self.orbit_center
        effective_elapsed = (self.get_clock().now() - self.orbit_start_time).nanoseconds / 1e9 - self.orbit_paused_seconds
        theta = self.orbit_theta_offset + self.orbit_arc_radians * effective_elapsed / self.orbit_duration
        x = cx + self.orbit_radius * math.cos(theta)
        y = cy + self.orbit_radius * math.sin(theta)
        yaw = math.atan2(cy - y, cx - x)
        self.target_setpoint.header.stamp = self.get_clock().now().to_msg()
        self.target_setpoint.header.frame_id = self.setpoint_frame_id
        self.target_setpoint.pose.position.x = float(x)
        self.target_setpoint.pose.position.y = float(y)
        self.target_setpoint.pose.position.z = float(self.orbit_altitude)
        self.target_setpoint.pose.orientation = self._yaw_quaternion(yaw)

    def _state_loop_orbit(self, duration, target_type):
        """Shared orbit state loop for tower and building inspection.
        Position updates happen at 20Hz via _update_orbit_setpoint; this 1Hz
        loop handles timeouts, pose staleness, and pause logic."""
        if self.orbit_start_time is None:
            return

        # Safety: abort if pose is stale
        pose_age = time.time() - self._last_pose_time
        if pose_age > self.pose_timeout_seconds:
            log_error(f'Pose lost during orbit (age={pose_age:.1f}s)! Aborting inspection.')
            self._finish_orbit_inspection(target_type)
            return

        effective_elapsed = (self.get_clock().now() - self.orbit_start_time).nanoseconds / 1e9 - self.orbit_paused_seconds
        if effective_elapsed >= self.orbit_duration:
            self._finish_orbit_inspection(target_type)
            return

        cx, cy = self.orbit_center
        theta = self.orbit_theta_offset + self.orbit_arc_radians * effective_elapsed / self.orbit_duration
        x = cx + self.orbit_radius * math.cos(theta)
        y = cy + self.orbit_radius * math.sin(theta)

        # Progress check: if drone is too far from current setpoint, pause theta advancement
        pos_error = math.hypot(self._pose_x - x, self._pose_y - y)
        if pos_error > self.orbit_max_pos_error:
            self.orbit_paused_seconds += 1.0
            log_warn(f'Orbit paused: position error={pos_error:.2f}m > {self.orbit_max_pos_error}m',
                     throttle=2.0)

        log_info(
            f'Orbit {target_type}: θ={math.degrees(theta):.0f}° pos=({x:.1f},{y:.1f}) '
            f'err={pos_error:.2f}m QRs={len(self.inspection_qr_found)}',
            throttle=5.0
        )

    def _save_inspection_qrs(self, target_type, found):
        """Append inspection QR results to ~/vlm_logs/inspection_qrs.log."""
        try:
            log_dir = os.path.expanduser('~/vlm_logs')
            os.makedirs(log_dir, exist_ok=True)
            log_path = os.path.join(log_dir, 'inspection_qrs.log')
            label = 'Tower T2' if target_type == 'tower' else 'Building T3'
            ts = datetime.now().strftime('%Y-%m-%d %H:%M:%S')
            with open(log_path, 'a') as f:
                f.write(f'{ts} | {label} | QRs found: {len(found)}\n')
                for qr in sorted(found):
                    f.write(f'  - {qr}\n')
                f.write('\n')
            log_info(f'Inspection QRs saved to {log_path}')
        except OSError as e:
            log_warn(f'Failed to save inspection QRs: {e}')

    def _finish_orbit_inspection(self, target_type):
        """Complete orbit inspection, score results, fly back to crossroad."""
        found = list(self.inspection_qr_found)
        log_info(f'Orbit inspection complete. QR codes found: {found}')

        if target_type == 'tower':
            insul_count = sum(1 for q in found if q.startswith('INSUL_'))
            self.scores['tower_qr'] += 2 * insul_count
            log_info(f'Tower score: {insul_count} insulators x 2 = {2 * insul_count} pts')
        elif target_type == 'building':
            victim_count = sum(1 for q in found if q.startswith('VICTIM:'))
            self.scores['building_qr'] += 2 * victim_count
            log_info(f'Building score: {victim_count} victims x 2 = {2 * victim_count} pts')

        self._save_inspection_qrs(target_type, found)
        self._publish_score()
        self._set_front_camera(False)
        self.orbit_start_time = None

        if target_type == 'tower':
            self.transition_to(MissionState.RETURNING_FROM_TOWER)
        else:
            self.transition_to(MissionState.RETURNING_FROM_BUILDING)

    def _start_return_from_inspection(self, label):
        """Fly back to the pre-approach crossroad position to avoid colliding
        with the inspected structure on the return path."""
        cmd = String()
        cmd.data = "STOP"
        self.command_pub.publish(cmd)

        self.approach_target_x = self._pre_approach_x
        self.approach_target_y = self._pre_approach_y
        self.approach_timeout = 15.0
        self.approach_start_time = self.get_clock().now()

        yaw = math.atan2(
            self._pre_approach_y - self._pose_y,
            self._pre_approach_x - self._pose_x,
        )

        alt = self.get_parameter('target_altitude').value
        self.target_setpoint.header.stamp = self.get_clock().now().to_msg()
        self.target_setpoint.header.frame_id = self.setpoint_frame_id
        self.target_setpoint.pose.position.x = float(self._pre_approach_x)
        self.target_setpoint.pose.position.y = float(self._pre_approach_y)
        self.target_setpoint.pose.position.z = float(alt)
        self.target_setpoint.pose.orientation = self._yaw_quaternion(yaw)
        self.stream_setpoints()
        self.publish_setpoint()
        log_info(
            f'Returning from {label}: flying back to crossroad '
            f'({self._pre_approach_x:.2f},{self._pre_approach_y:.2f}) '
            f'from ({self._pose_x:.2f},{self._pose_y:.2f}), alt={alt:.1f}m'
        )

    def _state_loop_return_from_inspection(self, duration):
        """Monitor progress flying back to the pre-approach crossroad."""
        if self.approach_start_time is None:
            self._resume_navigation_after_inspection()
            return

        self.publish_setpoint()

        dx = self.approach_target_x - self._pose_x
        dy = self.approach_target_y - self._pose_y
        dist = math.hypot(dx, dy)
        elapsed = (self.get_clock().now() - self.approach_start_time).nanoseconds / 1e9

        if dist < self.approach_reached_dist:
            log_info(f'Return to crossroad complete (dist={dist:.2f}m, elapsed={elapsed:.1f}s)')
            self.approach_start_time = None
            self._resume_navigation_after_inspection()
            return

        if elapsed >= self.approach_timeout:
            log_warn(f'Return to crossroad timeout ({elapsed:.1f}s), dist={dist:.2f}m. Resuming navigation.')
            self.approach_start_time = None
            self._resume_navigation_after_inspection()
            return

        log_info(f'Returning to crossroad: dist={dist:.2f}m, elapsed={elapsed:.1f}s',
                 throttle=2.0)

    def _resume_navigation_after_inspection(self):
        """Clear stale QR direction, send NAVIGATE:START, transition to FLYING_TO_CROSSROAD.
        Without clearing, the navigation would use the old QR heading (toward the target
        just visited) instead of the drone's current heading (facing away from it).
        Full mission: always NAVIGATE:START — the crossroad QR provides the correct
        direction for the next target (e.g. 'W' toward landing pad after targets 1-3).
        Individual mission: RETURN_TO_BASE to retrace the route back to H."""
        nav_targets = self._required_targets - {4}
        nav_done = nav_targets.issubset(self._targets_visited)
        if nav_done and not self._full_mission:
            log_info('Individual mission complete after inspection — returning to H via route')
            cmd = String()
            cmd.data = "RETURN_TO_BASE"
            self.command_pub.publish(cmd)
            self.transition_to(MissionState.FLYING_TO_CROSSROAD)
            return
        if nav_done and self._full_mission:
            log_info('All inspection targets (1-3) complete — navigating toward landing pad (target 4)')
        clear_cmd = String()
        clear_cmd.data = "CLEAR_QR_DIRECTION"
        self.command_pub.publish(clear_cmd)
        cmd = String()
        cmd.data = "NAVIGATE:START"
        self.command_pub.publish(cmd)
        self.transition_to(MissionState.FLYING_TO_CROSSROAD)

    # ─── Scoring ───

    def _score_delivery(self):
        """Score delivery based on drift from the visually-confirmed centered position."""
        px = getattr(self.current_pose.pose.position, 'x', 0.0)
        py = getattr(self.current_pose.pose.position, 'y', 0.0)
        dist = math.hypot(px - self._t1_centered_x, py - self._t1_centered_y)
        if dist < 0.2:
            self.scores['delivery'] += 5
            log_info(f'Delivery precision: {dist:.2f}m (<0.2m) -> +5 pts')
        elif dist < 0.5:
            self.scores['delivery'] += 3
            log_info(f'Delivery precision: {dist:.2f}m (<0.5m) -> +3 pts')
        else:
            log_info(f'Delivery precision: {dist:.2f}m (>0.5m) -> +0 pts')
        self._publish_score()

    def _publish_score(self):
        """Publish current scores as JSON on /vlm/score. Formula: Score = Σ(Si × Kai) per FA-7."""
        total = sum(
            self.scores[elem] * self.ka_per_element.get(elem, 9)
            for elem in self.scores
        )
        valid = self._is_score_valid()
        missing = sorted(self._required_targets - self._targets_visited)
        data = {
            **self.scores,
            'ka': self.ka_per_element,
            'total': total,
            'valid': valid,
            'targets_visited': sorted(self._targets_visited),
            'targets_required': sorted(self._required_targets),
            'targets_missing': missing,
        }
        msg = String()
        msg.data = json.dumps(data)
        self.score_pub.publish(msg)
        validity = '✓' if valid else f'✗ missing={missing}'
        log_info(f'Score: total={total}, validity={validity}, breakdown={self.scores}')

    def request_arm(self):
        if MAVROS_AVAILABLE and hasattr(self, 'arm_client'):
            if self.arm_client.service_is_ready():
                req = CommandBool.Request(value=True)
                self.arm_client.call_async(req)

    def _request_disarm(self):
        if MAVROS_AVAILABLE and hasattr(self, 'arm_client'):
            if self.arm_client.service_is_ready():
                req = CommandBool.Request(value=False)
                self.arm_client.call_async(req)
                log_info('Disarm command sent')

    def request_mode(self, mode_name):
        if MAVROS_AVAILABLE and hasattr(self, 'mode_client'):
            if self.mode_client.service_is_ready():
                req = SetMode.Request(custom_mode=mode_name)
                self.mode_client.call_async(req)

    def _set_front_camera(self, use_front: bool):
        """Tell QR reader to switch between front (tower scan) and down (ground QR) camera."""
        msg = Bool()
        msg.data = use_front
        self.use_front_camera_pub.publish(msg)
        cam = 'FRONT' if use_front else 'DOWN'
        log_info(f'Camera switch -> {cam}')

    def _valid_orientation(self):
        """Return a valid quaternion for setpoints (PX4/MAVROS reject 0,0,0,0).
        Caches the last good orientation to avoid yaw snap on transient VIO failures."""
        q = self.current_pose.pose.orientation
        x = getattr(q, 'x', 0.0) or 0.0
        y = getattr(q, 'y', 0.0) or 0.0
        z = getattr(q, 'z', 0.0) or 0.0
        w = getattr(q, 'w', 1.0) or 1.0
        if not all(math.isfinite(v) for v in (x, y, z, w)):
            return getattr(self, '_last_valid_quat', IDENTITY_QUATERNION)
        n2 = x * x + y * y + z * z + w * w
        if n2 < 0.01:
            return getattr(self, '_last_valid_quat', IDENTITY_QUATERNION)
        self._last_valid_quat = q
        return q

    def _set_hold_setpoint(self):
        """Set target to current position (hold) - ensures finite values for PX4."""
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

    def set_takeoff_setpoint(self, yaw_override=None):
        """Set the target setpoint for takeoff using local position (finite values only).
        yaw_override allows resume-after-delivery to use the current heading."""
        target_alt = self.get_parameter('target_altitude').value
        x = getattr(self.current_pose.pose.position, 'x', 0.0) or 0.0
        y = getattr(self.current_pose.pose.position, 'y', 0.0) or 0.0
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(target_alt)):
            x, y, target_alt = 0.0, 0.0, max(0.5, float(target_alt) if math.isfinite(target_alt) else 2.0)
        yaw = yaw_override if yaw_override is not None else self._takeoff_yaw
        self.target_setpoint.header.stamp = self.get_clock().now().to_msg()
        self.target_setpoint.header.frame_id = self.setpoint_frame_id
        self.target_setpoint.pose.position.x = float(x)
        self.target_setpoint.pose.position.y = float(y)
        self.target_setpoint.pose.position.z = float(target_alt)
        self.target_setpoint.pose.orientation = self._yaw_quaternion(yaw)
        log_info(f'Takeoff setpoint set: ({self.target_setpoint.pose.position.x:.2f}, '
                              f'{self.target_setpoint.pose.position.y:.2f}, {target_alt:.2f}) yaw={math.degrees(yaw):.0f}°')
    
    def stream_setpoints(self):
        """Start streaming setpoints for OFFBOARD mode"""
        # Create a timer to publish setpoints at 20Hz (required for OFFBOARD)
        if not hasattr(self, 'setpoint_timer'):
            self.setpoint_timer = self.create_timer(0.05, self.publish_setpoint)
    
    def publish_setpoint(self):
        """Publish the current target setpoint (only if position is finite and bounded, for PX4).
        During FLYING_TO_CROSSROAD / CENTERING_ON_T1:
          - LINE_FOLLOWING / RETURNING_TO_BASE: returns early (velocity-only,
            avoids position/velocity conflict that causes jumps or slowing)
          - TURNING_AT_CROSSROAD / CENTERING_ON_CROSSROAD: 4 Hz position heartbeat
            anchored to the crossroad position where the turn started (fixed XY
            prevents lateral drift during yaw rotation)
          - MOVING_FORWARD / SEARCHING_FOR_LINE: 4 Hz heartbeat with current
            position for drift damping
        During orbit states (INSPECTING_TOWER, SCANNING_BUILDING) the orbit
        position is recomputed at 20Hz for a smooth path."""
        if self.state in (MissionState.INSPECTING_TOWER, MissionState.SCANNING_BUILDING):
            self._update_orbit_setpoint()
        elif self.state in (MissionState.FLYING_TO_CROSSROAD, MissionState.CENTERING_ON_T1):
            nav = getattr(self, '_current_nav_state', 'IDLE')
            if nav in ('LINE_FOLLOWING', 'RETURNING_TO_BASE'):
                self._turn_anchor_pos = None
                return
            self._nav_heartbeat_counter = getattr(self, '_nav_heartbeat_counter', 0) + 1
            if self._nav_heartbeat_counter % 5 != 0:
                return
            if nav in ('TURNING_AT_CROSSROAD', 'CENTERING_ON_CROSSROAD'):
                if self._turn_anchor_pos is None:
                    self._turn_anchor_pos = (float(self._pose_x), float(self._pose_y))
                self.target_setpoint.pose.position.x = self._turn_anchor_pos[0]
                self.target_setpoint.pose.position.y = self._turn_anchor_pos[1]
            else:
                self._turn_anchor_pos = None
                self.target_setpoint.pose.position.x = float(self._pose_x)
                self.target_setpoint.pose.position.y = float(self._pose_y)
            self.target_setpoint.pose.position.z = float(self._pose_z)
            self.target_setpoint.pose.orientation = self._valid_orientation()
        if not self.target_setpoint.header.frame_id:
            return
        p = self.target_setpoint.pose.position
        if not (math.isfinite(p.x) and math.isfinite(p.y) and math.isfinite(p.z)):
            return
        # Clamp to safe range to avoid PX4 "invalid setpoint" / blind land failsafe
        SETPOINT_POSITION_MAX = 1e6
        self.target_setpoint.pose.position.x = max(-SETPOINT_POSITION_MAX, min(SETPOINT_POSITION_MAX, float(p.x)))
        self.target_setpoint.pose.position.y = max(-SETPOINT_POSITION_MAX, min(SETPOINT_POSITION_MAX, float(p.y)))
        self.target_setpoint.pose.position.z = max(-SETPOINT_POSITION_MAX, min(SETPOINT_POSITION_MAX, float(p.z)))
        # Ensure orientation is valid (PX4/MAVROS reject 0,0,0,0).
        # Only replace if zero — preserve explicitly set orientations (e.g. ALIGNING_FOR_TAKEOFF).
        q = self.target_setpoint.pose.orientation
        if q.x == 0.0 and q.y == 0.0 and q.z == 0.0 and q.w == 0.0:
            self.target_setpoint.pose.orientation = self._valid_orientation()
        self.target_setpoint.header.stamp = self.get_clock().now().to_msg()
        self.setpoint_pub.publish(self.target_setpoint)


def main(args=None):
    rclpy.init(args=args)
    node = MissionManagerNode()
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
