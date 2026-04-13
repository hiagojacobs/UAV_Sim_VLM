#!/usr/bin/python3
"""
Petrobras Robotics Challenge - Mission Manager Node

State machine implementing all 4 competition phases:
  Phase 1: Mapping - takeoff, fly to each base, land, takeoff, return
  Phase 2: Inspection - follow pipeline, detect sensor defects
  Phase 3: Gas Maintenance - read digital display, signal conformity
  Phase 4: Equipment Transport - detect package, read QR, pick up, deliver

Reuses the arm/takeoff/offboard startup sequence from vlm_mission.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from rclpy.duration import Duration
from std_msgs.msg import String, Bool, Float32
from sensor_msgs.msg import BatteryState
from geometry_msgs.msg import PoseStamped, Quaternion
from enum import Enum, auto
import json
import math
import time
import os
from node_logger import NodeLogger

try:
    from mavros_msgs.srv import CommandBool, SetMode, CommandLong
    from mavros_msgs.msg import State
    MAVROS_AVAILABLE = True
except ImportError:
    MAVROS_AVAILABLE = False

IDENTITY_QUATERNION = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)

_log = NodeLogger("PetrobrasManager", "blue")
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
    STREAMING_FOR_OFFBOARD = auto()
    SWITCHING_TO_OFFBOARD = auto()
    WAITING_FOR_ALTITUDE = auto()
    # Phase 1
    PHASE1_MAPPING = auto()
    PHASE1_NAVIGATE_TO_BASE = auto()
    PHASE1_HOVERING_OVER_BASE = auto()
    PHASE1_DESCENDING_TO_BASE = auto()
    PHASE1_LANDED_ON_BASE = auto()
    PHASE1_TAKEOFF_FROM_BASE = auto()
    # Phase 2
    PHASE2_NAVIGATE_TO_PIPELINE = auto()
    PHASE2_FOLLOWING_PIPELINE = auto()
    PHASE2_SENSOR_DETECTED = auto()
    PHASE2_SIGNALING_DEFECT = auto()
    # Phase 3
    PHASE3_NAVIGATE_TO_BASE = auto()
    PHASE3_HOVERING_OVER_DISPLAY = auto()
    PHASE3_READING_GAS = auto()
    PHASE3_SIGNALING_GAS = auto()
    PHASE3_WAITING_FOR_ZERO = auto()
    PHASE3_READING_ZERO = auto()
    PHASE3_SIGNALING_ZERO = auto()
    # Phase 4
    PHASE4_NAVIGATE_TO_BASE = auto()
    PHASE4_HOVERING_OVER_PACKAGE = auto()
    PHASE4_PICKING_UP = auto()
    PHASE4_NAVIGATE_TO_DEST = auto()
    PHASE4_DELIVERING = auto()
    # Common
    RETURNING_TO_COASTAL = auto()
    LANDING = auto()
    SAFETY_LAND = auto()


class PetrobrasManagerNode(Node):
    def __init__(self):
        super().__init__('petrobras_manager')

        self.declare_parameter('use_mavros', True)
        self.declare_parameter('mavros_namespace', '/mavros')
        self.declare_parameter('active_phase', 1)
        self.declare_parameter('max_attempts', 3)
        self.declare_parameter('phase_timeout', 600.0)
        self.declare_parameter('target_altitude', 1.8)
        self.declare_parameter('land_altitude_threshold', 0.15)
        self.declare_parameter('ekf_stabilization_seconds', 12.0)
        self.declare_parameter('pose_timeout_seconds', 5.0)
        self.declare_parameter('coastal_base_x', -3.0)
        self.declare_parameter('coastal_base_y', -3.25)
        self.declare_parameter('coastal_base_z', 0.52)
        self.declare_parameter('suspended_platform_1_x', -2.0)
        self.declare_parameter('suspended_platform_1_y', 1.0)
        self.declare_parameter('suspended_platform_1_z', 1.27)
        self.declare_parameter('suspended_platform_2_x', 2.0)
        self.declare_parameter('suspended_platform_2_y', -3.0)
        self.declare_parameter('suspended_platform_2_z', 1.27)
        self.declare_parameter('ground_base_1_x', -1.5)
        self.declare_parameter('ground_base_1_y', 3.0)
        self.declare_parameter('ground_base_1_z', 0.03)
        self.declare_parameter('ground_base_2_x', 0.0)
        self.declare_parameter('ground_base_2_y', 2.0)
        self.declare_parameter('ground_base_2_z', 0.03)
        self.declare_parameter('ground_base_3_x', 3.0)
        self.declare_parameter('ground_base_3_y', 3.0)
        self.declare_parameter('ground_base_3_z', 0.03)
        self.declare_parameter('pipeline_start_x', -0.7)
        self.declare_parameter('pipeline_start_y', -4.7)
        self.declare_parameter('pipeline_end_x', 2.7)
        self.declare_parameter('pipeline_end_y', 4.7)
        self.declare_parameter('pipeline_altitude', 0.35)
        self.declare_parameter('gas_min_conformity', 45)
        self.declare_parameter('gas_max_conformity', 55)
        self.declare_parameter('zero_min_conformity', -5)
        self.declare_parameter('zero_max_conformity', 5)
        self.declare_parameter('gas_read_timeout', 30.0)
        self.declare_parameter('zero_wait_min', 30.0)
        self.declare_parameter('zero_wait_max', 60.0)
        self.declare_parameter('zero_read_timeout', 90.0)
        self.declare_parameter('signal_duration', 10.0)
        self.declare_parameter('gripper_enabled', False)
        self.declare_parameter('gripper_actuator_index', 1)
        self.declare_parameter('gripper_open_value', 1.0)
        self.declare_parameter('gripper_close_value', 0.0)
        self.declare_parameter('min_battery_voltage', 0.0)
        self.declare_parameter('rc_safety_enabled', False)
        self.declare_parameter('setpoint_frame_id', 'map')
        self.declare_parameter('pose_qos_reliable', False)
        self.declare_parameter('auto_start', False)
        self.declare_parameter('use_mapping', True)
        default_map_path = os.path.expanduser('~/petrobras_logs/base_map.json')
        self.declare_parameter('map_file_path', default_map_path)

        ns = self.get_parameter('mavros_namespace').value
        if ns and not ns.startswith('/'):
            ns = '/' + ns

        self.state = MissionState.IDLE
        self.drone_state = State() if MAVROS_AVAILABLE else None
        self.current_pose = PoseStamped()
        self.target_setpoint = PoseStamped()
        self._pose_x = 0.0
        self._pose_y = 0.0
        self._pose_z = 0.0
        self._pose_stamp_sec = 0
        self.state_entry_time = self.get_clock().now()
        self._last_pose_time = time.time()
        self._pose_timeout_warned = False
        self._battery_voltage = 0.0
        self._battery_warned = False
        self.ekf_stab_seconds = self.get_parameter('ekf_stabilization_seconds').value
        self.pose_timeout_seconds = self.get_parameter('pose_timeout_seconds').value
        self.min_battery_voltage = self.get_parameter('min_battery_voltage').value
        self.setpoint_frame_id = self.get_parameter('setpoint_frame_id').value
        self._takeoff_yaw = 0.0
        self._takeoff_saved = False

        self.active_phase = self.get_parameter('active_phase').value
        self._phase_start_time = None
        self._base_visit_index = 0
        self._bases_list = []
        self._navigate_after_altitude = None

        self._mapped_bases = None
        self._mapping_complete_received = False
        if self.get_parameter('use_mapping').value:
            self._delete_map_file()
        else:
            self._load_map_from_file()

        self._sensors_found = []
        self._defect_signaled = False
        self._gas_value = None
        self._zero_value = None
        self._gas_conformity = None
        self._zero_conformity = None
        self._package_destination = None
        self._package_picked_up = False

        self.scores = {
            'phase1_landings': 0,
            'phase2_sensors': 0,
            'phase2_defects': 0,
            'phase3_gas_read': 0,
            'phase3_zero_read': 0,
            'phase4_deliveries': 0,
            'coastal_landings': 0,
        }

        self.nav_command_pub = self.create_publisher(String, '/petrobras/nav_command', 10)
        self.phase_command_pub = self.create_publisher(String, '/petrobras/phase_command', 10)
        self.status_pub = self.create_publisher(String, '/petrobras/mission_status', 10)
        self.score_pub = self.create_publisher(String, '/petrobras/score', 10)
        self.mission_start_pub = self.create_publisher(Bool, '/petrobras/mission_start', 10)
        self.setpoint_pub = self.create_publisher(
            PoseStamped, f'{ns}/setpoint_position/local', 10)

        pose_reliable = self.get_parameter('pose_qos_reliable').value
        pose_rel = QoSReliabilityPolicy.RELIABLE if pose_reliable else QoSReliabilityPolicy.BEST_EFFORT
        qos_mavros = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST, depth=10)
        qos_pose = QoSProfile(
            reliability=pose_rel,
            history=QoSHistoryPolicy.KEEP_LAST, depth=10)

        self.start_sub = self.create_subscription(
            Bool, '/petrobras/mission_start', self.start_callback, 10)
        self.phase_1_start_sub = self.create_subscription(
            Bool, '/petrobras/phase_1_start',
            lambda msg: self._phase_n_start_callback(msg, 1), 10)
        self.phase_2_start_sub = self.create_subscription(
            Bool, '/petrobras/phase_2_start',
            lambda msg: self._phase_n_start_callback(msg, 2), 10)
        self.phase_3_start_sub = self.create_subscription(
            Bool, '/petrobras/phase_3_start',
            lambda msg: self._phase_n_start_callback(msg, 3), 10)
        self.phase_4_start_sub = self.create_subscription(
            Bool, '/petrobras/phase_4_start',
            lambda msg: self._phase_n_start_callback(msg, 4), 10)
        if MAVROS_AVAILABLE:
            self.mavros_state_sub = self.create_subscription(
                State, f'{ns}/state', self.mavros_state_callback, qos_mavros)
        self.pose_sub = self.create_subscription(
            PoseStamped, f'{ns}/local_position/pose', self.pose_callback, qos_pose)
        self.battery_sub = self.create_subscription(
            BatteryState, f'{ns}/battery', self.battery_callback, qos_mavros)
        self.nav_reached_sub = self.create_subscription(
            Bool, '/petrobras/nav/reached_waypoint', self._nav_reached_callback, 10)
        self.nav_landed_sub = self.create_subscription(
            Bool, '/petrobras/nav/landed', self._nav_landed_callback, 10)
        self.sensor_sub = self.create_subscription(
            String, '/petrobras/vision/sensor_detected', self._sensor_detected_callback, 10)
        self.display_gas_sub = self.create_subscription(
            Float32, '/petrobras/display/gas_value', self._gas_value_callback, 10)
        self.display_zero_sub = self.create_subscription(
            Float32, '/petrobras/display/zero_value', self._zero_value_callback, 10)
        self.package_dest_sub = self.create_subscription(
            String, '/petrobras/package/destination', self._package_dest_callback, 10)
        self.package_picked_sub = self.create_subscription(
            Bool, '/petrobras/package/picked_up', self._package_picked_callback, 10)
        self.package_delivered_sub = self.create_subscription(
            Bool, '/petrobras/package/delivered', self._package_delivered_callback, 10)
        self.mapping_complete_sub = self.create_subscription(
            Bool, '/petrobras/mapping/complete', self._mapping_complete_callback, 10)
        self.base_map_sub = self.create_subscription(
            String, '/petrobras/base_map', self._base_map_callback, 10)

        if MAVROS_AVAILABLE and self.get_parameter('use_mavros').value:
            self.arm_client = self.create_client(CommandBool, f'{ns}/cmd/arming')
            self.mode_client = self.create_client(SetMode, f'{ns}/set_mode')
            self.cmd_long_client = self.create_client(CommandLong, f'{ns}/cmd/command')

        self.create_timer(1.0, self.state_loop)

        auto_start = self.get_parameter('auto_start').value
        log_info(f'Petrobras Mission Manager ready. Phase: {self.active_phase}, auto_start={auto_start}')

        if auto_start:
            log_info('Auto-start enabled — beginning mission sequence')
            self.transition_to(MissionState.WAITING_FOR_FCU)

    def mavros_state_callback(self, msg):
        self.drone_state = msg

    def battery_callback(self, msg):
        self._battery_voltage = msg.voltage if math.isfinite(msg.voltage) else 0.0

    def pose_callback(self, msg):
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

    def start_callback(self, msg):
        if msg.data and self.state == MissionState.IDLE:
            log_info('Mission START signal received!')
            self.transition_to(MissionState.WAITING_FOR_FCU)

    def _phase_n_start_callback(self, msg, phase_id: int):
        """Start a specific phase via /petrobras/phase_N_start topic."""
        if not msg.data or self.state != MissionState.IDLE:
            return
        phase_id = max(1, min(4, phase_id))
        log_info(f'Phase {phase_id} START signal received!')
        self.active_phase = phase_id
        start_msg = Bool()
        start_msg.data = True
        self.mission_start_pub.publish(start_msg)
        self.transition_to(MissionState.WAITING_FOR_FCU)

    def _nav_reached_callback(self, msg):
        if not msg.data:
            return
        if self.state == MissionState.PHASE1_NAVIGATE_TO_BASE:
            log_info('Reached base waypoint')
            self.transition_to(MissionState.PHASE1_HOVERING_OVER_BASE)
        elif self.state == MissionState.PHASE2_NAVIGATE_TO_PIPELINE:
            log_info('Reached pipeline start')
            self.transition_to(MissionState.PHASE2_FOLLOWING_PIPELINE)
        elif self.state == MissionState.PHASE3_NAVIGATE_TO_BASE:
            log_info('Reached gas display base')
            self.transition_to(MissionState.PHASE3_HOVERING_OVER_DISPLAY)
        elif self.state == MissionState.PHASE4_NAVIGATE_TO_BASE:
            log_info('Reached package base')
            self.transition_to(MissionState.PHASE4_HOVERING_OVER_PACKAGE)
        elif self.state == MissionState.PHASE4_NAVIGATE_TO_DEST:
            log_info('Reached delivery destination')
            self.transition_to(MissionState.PHASE4_DELIVERING)
        elif self.state == MissionState.RETURNING_TO_COASTAL:
            log_info('Reached coastal base')
            self.transition_to(MissionState.LANDING)

    def _nav_landed_callback(self, msg):
        if not msg.data:
            return
        if self.state == MissionState.PHASE1_DESCENDING_TO_BASE:
            self.scores['phase1_landings'] += 1
            self._publish_score()
            log_info('Landed on base')
            self.transition_to(MissionState.PHASE1_LANDED_ON_BASE)
        elif self.state == MissionState.LANDING:
            self.scores['coastal_landings'] += 1
            self._publish_score()
            log_info('*** MISSION COMPLETE ***')
            self.transition_to(MissionState.IDLE)

    def _sensor_detected_callback(self, msg):
        if self.state != MissionState.PHASE2_FOLLOWING_PIPELINE:
            return
        sensor_info = msg.data
        self._sensors_found.append(sensor_info)
        self.scores['phase2_sensors'] += 1
        log_info(f'Sensor detected: {sensor_info} (total: {len(self._sensors_found)})')
        if 'red' in sensor_info.lower():
            log_info('DEFECT sensor (red) found!')
            self.transition_to(MissionState.PHASE2_SENSOR_DETECTED)

    def _gas_value_callback(self, msg):
        self._gas_value = msg.data
        if self.state == MissionState.PHASE3_READING_GAS:
            gas_min = self.get_parameter('gas_min_conformity').value
            gas_max = self.get_parameter('gas_max_conformity').value
            self._gas_conformity = gas_min <= self._gas_value <= gas_max
            log_info(f'Gas: {self._gas_value:.1f}% conformity={self._gas_conformity}')
            self.scores['phase3_gas_read'] += 1
            self._publish_score()
            self.transition_to(MissionState.PHASE3_SIGNALING_GAS)

    def _zero_value_callback(self, msg):
        self._zero_value = msg.data
        if self.state == MissionState.PHASE3_READING_ZERO:
            zero_min = self.get_parameter('zero_min_conformity').value
            zero_max = self.get_parameter('zero_max_conformity').value
            self._zero_conformity = zero_min <= self._zero_value <= zero_max
            log_info(f'Zero: {self._zero_value:.1f}% conformity={self._zero_conformity}')
            self.scores['phase3_zero_read'] += 1
            self._publish_score()
            self.transition_to(MissionState.PHASE3_SIGNALING_ZERO)

    def _package_dest_callback(self, msg):
        self._package_destination = msg.data
        log_info(f'Package destination: {self._package_destination}')

    def _package_picked_callback(self, msg):
        if msg.data and self.state == MissionState.PHASE4_PICKING_UP:
            self._package_picked_up = True
            log_info('Package picked up')
            self.transition_to(MissionState.PHASE4_NAVIGATE_TO_DEST)

    def _package_delivered_callback(self, msg):
        if msg.data and self.state == MissionState.PHASE4_DELIVERING:
            self.scores['phase4_deliveries'] += 1
            self._publish_score()
            log_info('Package delivered')
            self.transition_to(MissionState.RETURNING_TO_COASTAL)

    def _mapping_complete_callback(self, msg):
        if msg.data and self.state == MissionState.PHASE1_MAPPING:
            log_info('Mapping phase complete signal received')
            self._mapping_complete_received = True

    def _base_map_callback(self, msg):
        try:
            data = json.loads(msg.data)
            if 'bases' in data:
                self._mapped_bases = data['bases']
        except (json.JSONDecodeError, TypeError):
            pass

    def transition_to(self, new_state):
        log_info(f'Transition: {self.state.name} -> {new_state.name}')
        self.state = new_state
        self.state_entry_time = self.get_clock().now()
        self._execute_state_entry(new_state)

    def _execute_state_entry(self, state):
        if state == MissionState.EKF_STABILIZATION:
            self._set_hold_setpoint()
            self._stream_setpoints()
        elif state == MissionState.ARMING:
            self._request_arm()
        elif state == MissionState.TAKEOFF:
            self._set_takeoff_setpoint()
        elif state in (MissionState.STREAMING_FOR_OFFBOARD,
                       MissionState.SWITCHING_TO_OFFBOARD,
                       MissionState.WAITING_FOR_ALTITUDE):
            self._publish_setpoint()
        elif state == MissionState.PHASE1_MAPPING:
            self._mapping_complete_received = False
            self._mapped_bases = None
            self._phase_start_time = self.get_clock().now()
            self._send_phase('MAPPING:START')
            log_info('Phase 1: autonomous mapping started')
        elif state == MissionState.PHASE1_NAVIGATE_TO_BASE:
            self._nav_to_current_base()
        elif state == MissionState.PHASE1_HOVERING_OVER_BASE:
            self._send_nav('HOVER')
        elif state == MissionState.PHASE1_DESCENDING_TO_BASE:
            b = self._bases_list[self._base_visit_index]
            self._send_nav(f'LAND:{b[0]:.2f},{b[1]:.2f},{b[2]:.2f}')
        elif state == MissionState.PHASE1_TAKEOFF_FROM_BASE:
            alt = self.get_parameter('target_altitude').value
            self._send_nav(f'TAKEOFF:{alt:.2f}')
        elif state == MissionState.PHASE2_NAVIGATE_TO_PIPELINE:
            self._start_phase2()
        elif state == MissionState.PHASE2_FOLLOWING_PIPELINE:
            self._send_phase('PIPELINE_FOLLOW:START')
            self._send_nav('PIPELINE_FOLLOW')
        elif state == MissionState.PHASE2_SENSOR_DETECTED:
            self._send_nav('HOVER')
        elif state == MissionState.PHASE2_SIGNALING_DEFECT:
            self._send_phase('SIGNAL_DEFECT')
            self._defect_signaled = True
            self.scores['phase2_defects'] += 1
            self._publish_score()
        elif state == MissionState.PHASE3_NAVIGATE_TO_BASE:
            self._start_phase3()
        elif state == MissionState.PHASE3_HOVERING_OVER_DISPLAY:
            self._send_nav('HOVER')
            self._send_phase('DISPLAY_READ:START')
        elif state == MissionState.PHASE3_SIGNALING_GAS:
            c = 'CONFORME' if self._gas_conformity else 'NAO_CONFORME'
            self._send_phase(f'SIGNAL:{c}')
        elif state == MissionState.PHASE3_READING_ZERO:
            self._send_phase('DISPLAY_READ:ZERO')
        elif state == MissionState.PHASE3_SIGNALING_ZERO:
            c = 'CONFORME' if self._zero_conformity else 'NAO_CONFORME'
            self._send_phase(f'SIGNAL:{c}')
        elif state == MissionState.PHASE4_NAVIGATE_TO_BASE:
            self._start_phase4()
        elif state == MissionState.PHASE4_HOVERING_OVER_PACKAGE:
            self._send_nav('HOVER')
            self._send_phase('PACKAGE_DETECT:START')
        elif state == MissionState.PHASE4_PICKING_UP:
            self._send_gripper(close=True)
        elif state == MissionState.PHASE4_NAVIGATE_TO_DEST:
            dest = self._resolve_destination()
            if dest:
                alt = self.get_parameter('target_altitude').value
                self._send_nav(f'GOTO:{dest[0]:.2f},{dest[1]:.2f},{alt:.2f}')
            else:
                log_warn('No destination, returning')
                self.transition_to(MissionState.RETURNING_TO_COASTAL)
        elif state == MissionState.PHASE4_DELIVERING:
            self._send_gripper(close=False)
            self._send_nav('HOVER')
        elif state == MissionState.RETURNING_TO_COASTAL:
            cx = self.get_parameter('coastal_base_x').value
            cy = self.get_parameter('coastal_base_y').value
            alt = self.get_parameter('target_altitude').value
            self._send_nav(f'GOTO:{cx:.2f},{cy:.2f},{alt:.2f}')
        elif state == MissionState.LANDING:
            cx = self.get_parameter('coastal_base_x').value
            cy = self.get_parameter('coastal_base_y').value
            cz = self.get_parameter('coastal_base_z').value
            self._send_nav(f'LAND:{cx:.2f},{cy:.2f},{cz:.2f}')
        elif state == MissionState.SAFETY_LAND:
            if hasattr(self, 'setpoint_timer'):
                self.destroy_timer(self.setpoint_timer)
                delattr(self, 'setpoint_timer')
            self._request_mode("AUTO.LAND")

    def _build_bases_list(self):
        bases = []
        for prefix in ['ground_base_1', 'ground_base_2', 'ground_base_3',
                        'suspended_platform_1', 'suspended_platform_2']:
            x = self.get_parameter(f'{prefix}_x').value
            y = self.get_parameter(f'{prefix}_y').value
            z = self.get_parameter(f'{prefix}_z').value
            bases.append((x, y, z))
        return bases

    def _build_bases_from_map(self):
        """Build visit list from autonomously mapped base positions."""
        bases = []
        for b in self._mapped_bases:
            x = b.get('x', 0.0)
            y = b.get('y', 0.0)
            z = 0.03
            bases.append((x, y, z))
        log_info(f'Built {len(bases)} bases from mapping data')
        return bases

    def _delete_map_file(self):
        """Delete any existing map file when use_mapping is active,
        forcing a fresh mapping run."""
        fpath = os.path.expanduser(self.get_parameter('map_file_path').value)
        if os.path.isfile(fpath):
            try:
                os.remove(fpath)
                log_info(f'use_mapping active — deleted old map: {fpath}')
            except OSError as e:
                log_warn(f'Could not delete map file {fpath}: {e}')
        else:
            log_info('use_mapping active — no previous map file found')

    def _load_map_from_file(self):
        """Load a previously saved base map from disk.

        This allows Phase 2/3/4 to use base positions discovered during
        a prior Phase 1 mapping run, even across separate launch sessions.
        """
        fpath = os.path.expanduser(self.get_parameter('map_file_path').value)
        if not os.path.isfile(fpath):
            return
        try:
            with open(fpath, 'r') as f:
                data = json.load(f)
            bases = data.get('bases', [])
            if bases:
                self._mapped_bases = bases
                ts = data.get('timestamp', 'unknown')
                log_info(f'Loaded {len(bases)} mapped bases from {fpath} '
                         f'(mapped at {ts})')
                for i, b in enumerate(bases):
                    log_info(f'  Base {i+1}: ({b["x"]:.2f}, {b["y"]:.2f})')
        except (json.JSONDecodeError, OSError, KeyError) as e:
            log_warn(f'Could not load map file {fpath}: {e}')

    def _get_base_xy(self, prefix):
        """Get base position, preferring mapped data over YAML config.

        Matches the configured position to the nearest mapped base (within 2m).
        This way Phase 3/4 automatically benefit from mapped positions
        without code changes in their specific methods.
        """
        cfg_x = self.get_parameter(f'{prefix}_x').value
        cfg_y = self.get_parameter(f'{prefix}_y').value
        if not self._mapped_bases:
            return cfg_x, cfg_y
        best = None
        best_d = float('inf')
        for b in self._mapped_bases:
            d = math.hypot(b['x'] - cfg_x, b['y'] - cfg_y)
            if d < best_d:
                best_d = d
                best = b
        if best and best_d < 2.0:
            return best['x'], best['y']
        return cfg_x, cfg_y

    def _nav_to_current_base(self):
        if self._base_visit_index >= len(self._bases_list):
            self.transition_to(MissionState.RETURNING_TO_COASTAL)
            return
        b = self._bases_list[self._base_visit_index]
        alt = max(self.get_parameter('target_altitude').value, b[2] + 0.5)
        self._send_nav(f'GOTO:{b[0]:.2f},{b[1]:.2f},{alt:.2f}')
        log_info(f'Phase1: base {self._base_visit_index+1}/{len(self._bases_list)} at ({b[0]:.1f},{b[1]:.1f},{b[2]:.1f})')

    def _start_phase2(self):
        self._sensors_found = []
        self._defect_signaled = False
        self._phase_start_time = self.get_clock().now()
        px = self.get_parameter('pipeline_start_x').value
        py = self.get_parameter('pipeline_start_y').value
        alt = self.get_parameter('pipeline_altitude').value
        self._send_nav(f'GOTO:{px:.2f},{py:.2f},{alt:.2f}')

    def _start_phase3(self):
        self._gas_value = None
        self._zero_value = None
        self._gas_conformity = None
        self._zero_conformity = None
        self._phase_start_time = self.get_clock().now()
        x, y = self._get_base_xy('ground_base_1')
        alt = self.get_parameter('target_altitude').value
        self._send_nav(f'GOTO:{x:.2f},{y:.2f},{alt:.2f}')

    def _start_phase4(self):
        self._package_destination = None
        self._package_picked_up = False
        self._phase_start_time = self.get_clock().now()
        x, y = self._get_base_xy('ground_base_2')
        alt = self.get_parameter('target_altitude').value
        self._send_nav(f'GOTO:{x:.2f},{y:.2f},{alt:.2f}')

    def _resolve_destination(self):
        base_map = {
            'A': 'ground_base_1', 'B': 'ground_base_2', 'C': 'ground_base_3',
            'D': 'suspended_platform_1', 'E': 'suspended_platform_2',
        }
        d = self._package_destination
        if d and d.upper() in base_map:
            p = base_map[d.upper()]
            x, y = self._get_base_xy(p)
            z = self.get_parameter(f'{p}_z').value
            return (x, y, z)
        return None

    def state_loop(self):
        alt = self._pose_z
        if not math.isfinite(alt):
            alt = 0.0
        mode = self.drone_state.mode if self.drone_state else 'N/A'
        s = String()
        s.data = f"STATE:{self.state.name}|MODE:{mode}|ALT:{alt:.2f}"
        self.status_pub.publish(s)

        now = self.get_clock().now()
        dur = (now - self.state_entry_time).nanoseconds / 1e9

        if (self.min_battery_voltage > 0.0 and self._battery_voltage > 1.0
                and self._battery_voltage < self.min_battery_voltage
                and self.state not in (MissionState.IDLE, MissionState.SAFETY_LAND)):
            if not self._battery_warned:
                log_error(f'LOW BATTERY: {self._battery_voltage:.1f}V')
                self._battery_warned = True
            self._request_mode("AUTO.LAND")
            return

        if self.state not in (MissionState.IDLE, MissionState.WAITING_FOR_FCU, MissionState.SAFETY_LAND):
            pose_age = time.time() - self._last_pose_time
            if self.pose_timeout_seconds > 0 and pose_age > self.pose_timeout_seconds:
                if not self._pose_timeout_warned:
                    log_error(f'POSE TIMEOUT: {pose_age:.1f}s')
                    self._pose_timeout_warned = True
                self._request_mode("AUTO.LAND")
                return

        if self._phase_start_time is not None:
            pe = (now - self._phase_start_time).nanoseconds / 1e9
            to = self.get_parameter('phase_timeout').value
            if pe > to:
                log_warn(f'Phase timeout ({pe:.0f}s)')
                self._phase_start_time = None
                self.transition_to(MissionState.RETURNING_TO_COASTAL)
                return

        if self.state == MissionState.WAITING_FOR_FCU:
            if self.drone_state and self.drone_state.connected:
                log_info('Drone connected')
                self.transition_to(MissionState.WAITING_FOR_POSITION_OK)

        elif self.state == MissionState.WAITING_FOR_POSITION_OK:
            p = self.current_pose.pose.position
            ok = (math.isfinite(p.x) and math.isfinite(p.y) and math.isfinite(p.z)) or self.current_pose.header.stamp.sec > 0
            if ok:
                log_info('Local position OK')
                self.transition_to(MissionState.EKF_STABILIZATION)
            else:
                log_info('Waiting for position...', throttle=3.0)

        elif self.state == MissionState.EKF_STABILIZATION:
            if dur > self.ekf_stab_seconds:
                log_info('EKF stable')
                self.transition_to(MissionState.ARMING)
            else:
                log_info(f'EKF stabilizing... {self.ekf_stab_seconds - dur:.1f}s', throttle=2.0)

        elif self.state == MissionState.ARMING:
            if self.drone_state and self.drone_state.armed:
                if not self._takeoff_saved:
                    self._takeoff_yaw = self._get_current_yaw()
                    self._takeoff_saved = True
                self.transition_to(MissionState.WAITING_FOR_ARM_STABILITY)
            else:
                self._request_arm()

        elif self.state == MissionState.WAITING_FOR_ARM_STABILITY:
            if dur > 1.0:
                self.transition_to(MissionState.TAKEOFF)

        elif self.state == MissionState.TAKEOFF:
            self.transition_to(MissionState.STREAMING_FOR_OFFBOARD)

        elif self.state == MissionState.STREAMING_FOR_OFFBOARD:
            self._publish_setpoint()
            if dur > 2.5:
                self.transition_to(MissionState.SWITCHING_TO_OFFBOARD)

        elif self.state == MissionState.SWITCHING_TO_OFFBOARD:
            self._publish_setpoint()
            if self.drone_state and self.drone_state.mode == "OFFBOARD":
                log_info('Offboard active')
                self.transition_to(MissionState.WAITING_FOR_ALTITUDE)
            else:
                self._request_mode("OFFBOARD")

        elif self.state == MissionState.WAITING_FOR_ALTITUDE:
            self._publish_setpoint()
            ta = self.get_parameter('target_altitude').value
            if alt > ta * 0.9:
                if self._navigate_after_altitude is None:
                    log_info(f'Altitude OK ({alt:.2f}m)')
                    self._navigate_after_altitude = now + Duration(seconds=0.5)
                if self._navigate_after_altitude and now >= self._navigate_after_altitude:
                    self._navigate_after_altitude = None
                    if hasattr(self, 'setpoint_timer'):
                        self.destroy_timer(self.setpoint_timer)
                        delattr(self, 'setpoint_timer')
                    self._begin_active_phase()

        elif self.state == MissionState.PHASE1_MAPPING:
            if self._mapping_complete_received:
                if self._mapped_bases:
                    self._bases_list = self._build_bases_from_map()
                    log_info(f'Using {len(self._bases_list)} mapped bases')
                else:
                    self._bases_list = self._build_bases_list()
                    log_warn('No bases mapped, falling back to config positions')
                self._base_visit_index = 0
                self.transition_to(MissionState.PHASE1_NAVIGATE_TO_BASE)

        elif self.state == MissionState.PHASE1_HOVERING_OVER_BASE:
            if dur > 2.0:
                self.transition_to(MissionState.PHASE1_DESCENDING_TO_BASE)

        elif self.state == MissionState.PHASE1_DESCENDING_TO_BASE:
            if dur > 25.0:
                log_warn(f'Landing timeout ({dur:.0f}s) — forcing transition')
                self.scores['phase1_landings'] += 1
                self._publish_score()
                self.transition_to(MissionState.PHASE1_LANDED_ON_BASE)

        elif self.state == MissionState.PHASE1_LANDED_ON_BASE:
            if dur > 3.0:
                self.transition_to(MissionState.PHASE1_TAKEOFF_FROM_BASE)

        elif self.state == MissionState.PHASE1_TAKEOFF_FROM_BASE:
            ta = self.get_parameter('target_altitude').value
            if alt > ta * 0.85:
                self._base_visit_index += 1
                if self._base_visit_index < len(self._bases_list):
                    self.transition_to(MissionState.PHASE1_NAVIGATE_TO_BASE)
                else:
                    log_info('All bases visited')
                    self.transition_to(MissionState.RETURNING_TO_COASTAL)

        elif self.state == MissionState.PHASE2_FOLLOWING_PIPELINE:
            ex = self.get_parameter('pipeline_end_x').value
            ey = self.get_parameter('pipeline_end_y').value
            if math.hypot(self._pose_x - ex, self._pose_y - ey) < 0.5:
                log_info('Pipeline end reached')
                self._send_phase('PIPELINE_FOLLOW:STOP')
                self.transition_to(MissionState.RETURNING_TO_COASTAL)

        elif self.state == MissionState.PHASE2_SENSOR_DETECTED:
            if dur > 3.0:
                self.transition_to(MissionState.PHASE2_SIGNALING_DEFECT)

        elif self.state == MissionState.PHASE2_SIGNALING_DEFECT:
            sd = self.get_parameter('signal_duration').value
            if dur > sd:
                self.transition_to(MissionState.PHASE2_FOLLOWING_PIPELINE)

        elif self.state == MissionState.PHASE3_HOVERING_OVER_DISPLAY:
            if dur > 2.0:
                self.transition_to(MissionState.PHASE3_READING_GAS)

        elif self.state == MissionState.PHASE3_READING_GAS:
            if dur > self.get_parameter('gas_read_timeout').value:
                log_warn('Gas read timeout')
                self._gas_conformity = False
                self.transition_to(MissionState.PHASE3_SIGNALING_GAS)

        elif self.state == MissionState.PHASE3_SIGNALING_GAS:
            if dur > self.get_parameter('signal_duration').value:
                self.transition_to(MissionState.PHASE3_WAITING_FOR_ZERO)

        elif self.state == MissionState.PHASE3_WAITING_FOR_ZERO:
            if dur > self.get_parameter('zero_wait_min').value:
                self.transition_to(MissionState.PHASE3_READING_ZERO)

        elif self.state == MissionState.PHASE3_READING_ZERO:
            if dur > self.get_parameter('zero_read_timeout').value:
                self._zero_conformity = False
                self.transition_to(MissionState.PHASE3_SIGNALING_ZERO)

        elif self.state == MissionState.PHASE3_SIGNALING_ZERO:
            if dur > self.get_parameter('signal_duration').value:
                self.transition_to(MissionState.RETURNING_TO_COASTAL)

        elif self.state == MissionState.PHASE4_HOVERING_OVER_PACKAGE:
            if dur > 3.0 and self._package_destination:
                self.transition_to(MissionState.PHASE4_PICKING_UP)
            elif dur > 15.0:
                log_warn('Package detection timeout')
                self.transition_to(MissionState.RETURNING_TO_COASTAL)

        elif self.state == MissionState.PHASE4_PICKING_UP:
            if dur > 5.0 and not self._package_picked_up:
                log_warn('Pickup timeout')
                self.transition_to(MissionState.RETURNING_TO_COASTAL)

        elif self.state == MissionState.PHASE4_DELIVERING:
            if dur > 3.0:
                self.scores['phase4_deliveries'] += 1
                self._publish_score()
                self.transition_to(MissionState.RETURNING_TO_COASTAL)

        elif self.state == MissionState.LANDING:
            lt = self.get_parameter('land_altitude_threshold').value
            if alt < lt:
                self.scores['coastal_landings'] += 1
                self._publish_score()
                log_info('*** MISSION COMPLETE ***')
                self.transition_to(MissionState.IDLE)

        elif self.state == MissionState.SAFETY_LAND:
            lt = self.get_parameter('land_altitude_threshold').value
            if (self.drone_state and not self.drone_state.armed) or alt < lt:
                log_info('Safety land complete')
                self.transition_to(MissionState.IDLE)

    def _begin_active_phase(self):
        p = self.active_phase
        log_info(f'Beginning Phase {p}')
        if p == 1:
            self._phase_start_time = self.get_clock().now()
            if self._mapped_bases:
                log_info(f'Reusing saved map with {len(self._mapped_bases)} '
                         f'bases — skipping survey')
                self._bases_list = self._build_bases_from_map()
                self._base_visit_index = 0
                self.transition_to(MissionState.PHASE1_NAVIGATE_TO_BASE)
            elif self.get_parameter('use_mapping').value:
                self.transition_to(MissionState.PHASE1_MAPPING)
            else:
                self._bases_list = self._build_bases_list()
                self._base_visit_index = 0
                self.transition_to(MissionState.PHASE1_NAVIGATE_TO_BASE)
        elif p == 2:
            self.transition_to(MissionState.PHASE2_NAVIGATE_TO_PIPELINE)
        elif p == 3:
            self.transition_to(MissionState.PHASE3_NAVIGATE_TO_BASE)
        elif p == 4:
            self.transition_to(MissionState.PHASE4_NAVIGATE_TO_BASE)
        else:
            log_error(f'Unknown phase {p}')
            self.transition_to(MissionState.RETURNING_TO_COASTAL)

    def _send_nav(self, cmd):
        m = String(); m.data = cmd
        self.nav_command_pub.publish(m)
        log_info(f'Nav: {cmd}')

    def _send_phase(self, cmd):
        m = String(); m.data = cmd
        self.phase_command_pub.publish(m)

    def _send_gripper(self, close):
        if not (MAVROS_AVAILABLE and hasattr(self, 'cmd_long_client')):
            return
        if not self.cmd_long_client.service_is_ready():
            return
        if not self.get_parameter('gripper_enabled').value:
            log_info('Gripper disabled')
            return
        idx = self.get_parameter('gripper_actuator_index').value
        val = (self.get_parameter('gripper_close_value').value if close
               else self.get_parameter('gripper_open_value').value)
        req = CommandLong.Request()
        req.command = 187
        req.param1 = float(val) if idx == 1 else float('nan')
        req.param2 = float(val) if idx == 2 else float('nan')
        req.param3 = float(val) if idx == 3 else float('nan')
        req.param4 = float(val) if idx == 4 else float('nan')
        req.param5 = float(val) if idx == 5 else float('nan')
        req.param6 = float(val) if idx == 6 else float('nan')
        req.param7 = 0.0
        self.cmd_long_client.call_async(req)

    def _request_arm(self):
        if MAVROS_AVAILABLE and hasattr(self, 'arm_client'):
            if self.arm_client.service_is_ready():
                self.arm_client.call_async(CommandBool.Request(value=True))

    def _request_mode(self, mode):
        if MAVROS_AVAILABLE and hasattr(self, 'mode_client'):
            if self.mode_client.service_is_ready():
                self.mode_client.call_async(SetMode.Request(custom_mode=mode))

    def _get_current_yaw(self):
        q = self.current_pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny, cosy)

    def _yaw_quaternion(self, yaw):
        return Quaternion(x=0.0, y=0.0,
                          z=float(math.sin(yaw / 2.0)),
                          w=float(math.cos(yaw / 2.0)))

    def _valid_orientation(self):
        q = self.current_pose.pose.orientation
        x = getattr(q, 'x', 0.0) or 0.0
        y = getattr(q, 'y', 0.0) or 0.0
        z = getattr(q, 'z', 0.0) or 0.0
        w = getattr(q, 'w', 1.0) or 1.0
        if not all(math.isfinite(v) for v in (x, y, z, w)):
            return IDENTITY_QUATERNION
        if (x*x + y*y + z*z + w*w) < 0.01:
            return IDENTITY_QUATERNION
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
        ta = self.get_parameter('target_altitude').value
        x = getattr(self.current_pose.pose.position, 'x', 0.0) or 0.0
        y = getattr(self.current_pose.pose.position, 'y', 0.0) or 0.0
        if not (math.isfinite(x) and math.isfinite(y)):
            x, y = 0.0, 0.0
        self.target_setpoint.header.stamp = self.get_clock().now().to_msg()
        self.target_setpoint.header.frame_id = self.setpoint_frame_id
        self.target_setpoint.pose.position.x = float(x)
        self.target_setpoint.pose.position.y = float(y)
        self.target_setpoint.pose.position.z = float(ta)
        self.target_setpoint.pose.orientation = self._yaw_quaternion(self._takeoff_yaw)
        log_info(f'Takeoff: ({x:.2f}, {y:.2f}, {ta:.2f})')

    def _stream_setpoints(self):
        if not hasattr(self, 'setpoint_timer'):
            self.setpoint_timer = self.create_timer(0.05, self._publish_setpoint)

    def _publish_setpoint(self):
        if not self.target_setpoint.header.frame_id:
            return
        p = self.target_setpoint.pose.position
        if not (math.isfinite(p.x) and math.isfinite(p.y) and math.isfinite(p.z)):
            return
        M = 1e6
        self.target_setpoint.pose.position.x = max(-M, min(M, float(p.x)))
        self.target_setpoint.pose.position.y = max(-M, min(M, float(p.y)))
        self.target_setpoint.pose.position.z = max(-M, min(M, float(p.z)))
        self.target_setpoint.pose.orientation = self._valid_orientation()
        self.target_setpoint.header.stamp = self.get_clock().now().to_msg()
        self.setpoint_pub.publish(self.target_setpoint)

    def _publish_score(self):
        total = sum(self.scores.values())
        data = {**self.scores, 'total': total, 'phase': self.active_phase}
        m = String(); m.data = json.dumps(data)
        self.score_pub.publish(m)
        log_info(f'Score: total={total}')


def main(args=None):
    rclpy.init(args=args)
    node = PetrobrasManagerNode()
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
