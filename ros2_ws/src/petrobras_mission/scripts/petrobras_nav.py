#!/usr/bin/python3
"""
Petrobras Robotics Challenge - Navigation Node

Waypoint-based 3D navigation for the Petrobras arena.
Unlike VLM (line following), this uses free-space waypoint navigation
with PD position control, precision landing, and pipeline following.

Commands (received on /petrobras/nav_command as String):
  GOTO:x,y,z     - fly to waypoint
  HOVER           - hold current position
  LAND:x,y,z     - descend to (x,y,z), publish landed when altitude < threshold
  TAKEOFF:alt     - climb to altitude
  PIPELINE_FOLLOW - follow pipeline using lateral offset from arena_vision
  STOP            - zero velocity, idle

Reuses MAVROS velocity interface patterns from vlm_mission navigation_node.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from std_msgs.msg import String, Bool, Float32
from geometry_msgs.msg import Twist, PoseStamped
from enum import Enum, auto
import math
import time
from node_logger import NodeLogger

_log = NodeLogger("PetrobrasNav", "orange")
log_info = _log.info
log_warn = _log.warn
log_error = _log.error


class NavState(Enum):
    IDLE = auto()
    NAVIGATING_TO_WAYPOINT = auto()
    HOVERING = auto()
    DESCENDING_TO_LAND = auto()
    LANDED = auto()
    ASCENDING = auto()
    FOLLOWING_PIPELINE = auto()


class PetrobrasNavNode(Node):
    def __init__(self):
        super().__init__('petrobras_nav')

        self.declare_parameter('mavros_namespace', '/mavros')
        self.declare_parameter('cruise_altitude', 1.8)
        self.declare_parameter('landing_descent_speed', 0.15)
        self.declare_parameter('takeoff_climb_speed', 0.4)
        self.declare_parameter('position_tolerance_xy', 0.3)
        self.declare_parameter('position_tolerance_z', 0.2)
        self.declare_parameter('landing_tolerance', 0.15)
        self.declare_parameter('landed_altitude_threshold', 0.12)
        self.declare_parameter('max_horizontal_speed', 0.5)
        self.declare_parameter('max_vertical_speed', 0.3)
        self.declare_parameter('position_p_gain', 0.6)
        self.declare_parameter('position_d_gain', 0.2)
        self.declare_parameter('altitude_p_gain', 0.8)
        self.declare_parameter('yaw_p_gain', 1.0)
        self.declare_parameter('pipeline_follow_speed', 0.25)
        self.declare_parameter('pipeline_lateral_gain', 1.0)
        self.declare_parameter('pipeline_altitude', 0.35)
        self.declare_parameter('pipeline_start_x', -0.7)
        self.declare_parameter('pipeline_start_y', -4.7)
        self.declare_parameter('pipeline_end_x', 2.7)
        self.declare_parameter('pipeline_end_y', 4.7)
        self.declare_parameter('hover_position_hold_gain', 0.5)
        self.declare_parameter('heartbeat_rate', 20.0)
        self.declare_parameter('twist_linear_max', 1.5)
        self.declare_parameter('twist_angular_max', 2.0)
        self.declare_parameter('local_position_frame', 'enu')
        self.declare_parameter('pose_yaw_enu', True)
        self.declare_parameter('pose_qos_reliable', False)

        ns = self.get_parameter('mavros_namespace').value
        if ns and not ns.startswith('/'):
            ns = '/' + ns

        self.local_position_frame = self.get_parameter('local_position_frame').value
        self.pose_yaw_enu = self.get_parameter('pose_yaw_enu').value

        self.nav_state = NavState.IDLE
        self._pose_x = 0.0
        self._pose_y = 0.0
        self._pose_z = 0.0
        self._last_pose_time = time.time()
        self._current_yaw = 0.0

        self._target_x = 0.0
        self._target_y = 0.0
        self._target_z = 0.0
        self._prev_error_x = 0.0
        self._prev_error_y = 0.0
        self._prev_error_z = 0.0

        self._pipeline_offset = 0.0
        self._pipeline_detected = False
        # Pre-compute pipeline direction from config endpoints
        psx = self.get_parameter('pipeline_start_x').value
        psy = self.get_parameter('pipeline_start_y').value
        pex = self.get_parameter('pipeline_end_x').value
        pey = self.get_parameter('pipeline_end_y').value
        self._pipeline_direction_yaw = math.atan2(pey - psy, pex - psx)

        self._hover_x = 0.0
        self._hover_y = 0.0
        self._hover_z = 0.0

        # Publishers
        self.cmd_vel_pub = self.create_publisher(
            Twist, f'{ns}/setpoint_velocity/cmd_vel_unstamped', 10)
        self.state_pub = self.create_publisher(String, '/petrobras/nav/state', 10)
        self.reached_pub = self.create_publisher(Bool, '/petrobras/nav/reached_waypoint', 10)
        self.landed_pub = self.create_publisher(Bool, '/petrobras/nav/landed', 10)

        # QoS for MAVROS pose (configurable for sim RELIABLE vs real BEST_EFFORT)
        pose_reliable = self.get_parameter('pose_qos_reliable').value
        pose_rel = QoSReliabilityPolicy.RELIABLE if pose_reliable else QoSReliabilityPolicy.BEST_EFFORT
        qos_pose = QoSProfile(
            reliability=pose_rel,
            history=QoSHistoryPolicy.KEEP_LAST, depth=10)

        # Subscribers
        self.pose_sub = self.create_subscription(
            PoseStamped, f'{ns}/local_position/pose', self._pose_callback, qos_pose)
        self.nav_cmd_sub = self.create_subscription(
            String, '/petrobras/nav_command', self._nav_command_callback, 10)
        self.pipeline_offset_sub = self.create_subscription(
            Float32, '/petrobras/vision/pipeline_offset', self._pipeline_offset_callback, 10)
        self.pipeline_detected_sub = self.create_subscription(
            Bool, '/petrobras/vision/pipeline_detected', self._pipeline_detected_callback, 10)
        self.base_offset_sub = self.create_subscription(
            Float32, '/petrobras/vision/base_offset', self._base_offset_callback, 10)
        self.base_detected_sub = self.create_subscription(
            Bool, '/petrobras/vision/base_detected', self._base_detected_callback, 10)
        self.base_world_sub = self.create_subscription(
            String, '/petrobras/vision/base_world_pos', self._base_world_callback, 10)

        self._base_offset_x = 0.0
        self._base_vision_detected = False
        self._base_vision_x = 0.0
        self._base_vision_y = 0.0
        self._base_vision_time = 0.0

        rate = self.get_parameter('heartbeat_rate').value
        self.create_timer(1.0 / rate, self._control_loop)

        log_info('Petrobras Navigation Node ready')

    def _pose_callback(self, msg):
        self._last_pose_time = time.time()
        p = msg.pose.position
        self._pose_x = float(p.x) if math.isfinite(p.x) else self._pose_x
        self._pose_y = float(p.y) if math.isfinite(p.y) else self._pose_y
        self._pose_z = float(p.z) if math.isfinite(p.z) else self._pose_z
        q = msg.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self._current_yaw = math.atan2(siny, cosy)

    def _nav_command_callback(self, msg):
        cmd = msg.data.strip()
        log_info(f'Nav command received: {cmd}')

        if cmd == 'STOP':
            self.nav_state = NavState.IDLE
            self._publish_zero_vel()
        elif cmd == 'HOVER':
            self._hover_x = self._pose_x
            self._hover_y = self._pose_y
            self._hover_z = self._pose_z
            self.nav_state = NavState.HOVERING
        elif cmd.startswith('GOTO:'):
            parts = cmd[5:].split(',')
            if len(parts) >= 3:
                self._target_x = float(parts[0])
                self._target_y = float(parts[1])
                self._target_z = float(parts[2])
                self._prev_error_x = 0.0
                self._prev_error_y = 0.0
                self._prev_error_z = 0.0
                self.nav_state = NavState.NAVIGATING_TO_WAYPOINT
                log_info(f'Going to ({self._target_x:.2f}, {self._target_y:.2f}, {self._target_z:.2f})')
        elif cmd.startswith('LAND:'):
            parts = cmd[5:].split(',')
            if len(parts) >= 3:
                self._target_x = float(parts[0])
                self._target_y = float(parts[1])
                self._target_z = float(parts[2])
                self.nav_state = NavState.DESCENDING_TO_LAND
                self._landing_start_time = time.time()
                self._landing_prev_alt = self._pose_z
                self._landing_stall_start = None
                log_info(f'Landing at ({self._target_x:.2f}, {self._target_y:.2f})')
        elif cmd.startswith('TAKEOFF:'):
            alt = float(cmd[8:])
            self._target_x = self._pose_x
            self._target_y = self._pose_y
            self._target_z = alt
            self.nav_state = NavState.ASCENDING
            log_info(f'Taking off to {alt:.2f}m')
        elif cmd == 'PIPELINE_FOLLOW':
            self.nav_state = NavState.FOLLOWING_PIPELINE
            log_info('Starting pipeline follow')

    def _pipeline_offset_callback(self, msg):
        self._pipeline_offset = msg.data

    def _pipeline_detected_callback(self, msg):
        self._pipeline_detected = msg.data

    def _base_offset_callback(self, msg):
        self._base_offset_x = msg.data

    def _base_detected_callback(self, msg):
        self._base_vision_detected = msg.data

    def _base_world_callback(self, msg):
        try:
            parts = msg.data.split(',')
            self._base_vision_x = float(parts[0])
            self._base_vision_y = float(parts[1])
            self._base_vision_time = time.time()
        except (ValueError, IndexError):
            pass

    def _control_loop(self):
        # Publish state
        sm = String()
        sm.data = self.nav_state.name
        self.state_pub.publish(sm)

        if self.nav_state == NavState.IDLE:
            return

        t = Twist()

        if self.nav_state == NavState.NAVIGATING_TO_WAYPOINT:
            t = self._compute_goto_velocity()
            tol_xy = self.get_parameter('position_tolerance_xy').value
            tol_z = self.get_parameter('position_tolerance_z').value
            ex = self._target_x - self._pose_x
            ey = self._target_y - self._pose_y
            ez = self._target_z - self._pose_z
            dist_xy = math.hypot(ex, ey)
            if dist_xy < tol_xy and abs(ez) < tol_z:
                log_info(f'Waypoint reached (d_xy={dist_xy:.2f}, d_z={abs(ez):.2f})')
                self.nav_state = NavState.HOVERING
                self._hover_x = self._target_x
                self._hover_y = self._target_y
                self._hover_z = self._target_z
                m = Bool(); m.data = True
                self.reached_pub.publish(m)
                return

        elif self.nav_state == NavState.HOVERING:
            t = self._compute_hover_velocity()

        elif self.nav_state == NavState.DESCENDING_TO_LAND:
            t = self._compute_landing_velocity()
            thresh = self.get_parameter('landed_altitude_threshold').value
            if self._pose_z < thresh or self._check_landing_stall():
                log_info(f'Landed (z={self._pose_z:.2f}m)')
                self.nav_state = NavState.LANDED
                self._publish_zero_vel()
                m = Bool(); m.data = True
                self.landed_pub.publish(m)
                return

        elif self.nav_state == NavState.ASCENDING:
            t = self._compute_goto_velocity()
            tol_z = self.get_parameter('position_tolerance_z').value
            if abs(self._target_z - self._pose_z) < tol_z:
                log_info(f'Altitude reached ({self._pose_z:.2f}m)')
                self.nav_state = NavState.HOVERING
                self._hover_x = self._pose_x
                self._hover_y = self._pose_y
                self._hover_z = self._target_z
                m = Bool(); m.data = True
                self.reached_pub.publish(m)
                return

        elif self.nav_state == NavState.FOLLOWING_PIPELINE:
            t = self._compute_pipeline_velocity()

        self._clamp_and_publish(t)

    def _compute_goto_velocity(self):
        kp = self.get_parameter('position_p_gain').value
        kd = self.get_parameter('position_d_gain').value
        kp_z = self.get_parameter('altitude_p_gain').value
        max_h = self.get_parameter('max_horizontal_speed').value
        max_v = self.get_parameter('max_vertical_speed').value

        ex = self._target_x - self._pose_x
        ey = self._target_y - self._pose_y
        ez = self._target_z - self._pose_z

        dx = ex - self._prev_error_x
        dy = ey - self._prev_error_y
        dz = ez - self._prev_error_z
        self._prev_error_x = ex
        self._prev_error_y = ey
        self._prev_error_z = ez

        vx = kp * ex + kd * dx
        vy = kp * ey + kd * dy
        vz = kp_z * ez + kd * dz

        speed_h = math.hypot(vx, vy)
        if speed_h > max_h:
            scale = max_h / speed_h
            vx *= scale
            vy *= scale
        vz = max(-max_v, min(max_v, vz))

        # Yaw toward target
        target_yaw = math.atan2(ey, ex)
        yaw_err = (target_yaw - self._current_yaw + math.pi) % (2 * math.pi) - math.pi
        kp_yaw = self.get_parameter('yaw_p_gain').value
        yaw_cmd = max(-1.0, min(1.0, kp_yaw * yaw_err))

        t = Twist()
        t.linear.x = vx
        t.linear.y = vy
        t.linear.z = vz
        t.angular.z = yaw_cmd
        return t

    def _compute_hover_velocity(self):
        kp = self.get_parameter('hover_position_hold_gain').value
        ex = self._hover_x - self._pose_x
        ey = self._hover_y - self._pose_y
        ez = self._hover_z - self._pose_z

        t = Twist()
        t.linear.x = max(-0.3, min(0.3, kp * ex))
        t.linear.y = max(-0.3, min(0.3, kp * ey))
        t.linear.z = max(-0.2, min(0.2, kp * ez))
        return t

    def _check_landing_stall(self):
        """Detect if altitude stopped changing during descent (e.g. landed on elevated surface)."""
        now = time.time()
        elapsed = now - self._landing_start_time
        if elapsed < 5.0:
            return False

        alt_delta = abs(self._pose_z - self._landing_prev_alt)
        if alt_delta < 0.03:
            if self._landing_stall_start is None:
                self._landing_stall_start = now
            elif now - self._landing_stall_start > 3.0:
                log_info(f'Landing stall: altitude stable at {self._pose_z:.2f}m for 3s')
                return True
        else:
            self._landing_stall_start = None
            self._landing_prev_alt = self._pose_z
        return False

    def _compute_landing_velocity(self):
        descent = self.get_parameter('landing_descent_speed').value
        tol = self.get_parameter('landing_tolerance').value
        kp = self.get_parameter('hover_position_hold_gain').value

        vision_fresh = (time.time() - self._base_vision_time) < 0.5
        if vision_fresh and self._base_vision_detected and self._pose_z > 0.3:
            self._target_x = self._base_vision_x
            self._target_y = self._base_vision_y

        ex = self._target_x - self._pose_x
        ey = self._target_y - self._pose_y
        dist_xy = math.hypot(ex, ey)

        t = Twist()
        t.linear.x = max(-0.3, min(0.3, kp * ex))
        t.linear.y = max(-0.3, min(0.3, kp * ey))

        if dist_xy < tol:
            t.linear.z = -descent
        else:
            ez = max(self._target_z + 0.5, 0.5) - self._pose_z
            t.linear.z = max(-0.1, min(0.2, 0.5 * ez))
            src = 'VIS' if vision_fresh else 'POS'
            log_info(f'Centering [{src}]: d_xy={dist_xy:.2f}m', throttle=2.0)

        return t

    def _compute_pipeline_velocity(self):
        fwd_speed = self.get_parameter('pipeline_follow_speed').value
        lat_gain = self.get_parameter('pipeline_lateral_gain').value
        target_alt = self.get_parameter('pipeline_altitude').value
        kp_z = self.get_parameter('altitude_p_gain').value

        # Decompose forward speed along pipeline direction (world frame)
        fwd_yaw = self._pipeline_direction_yaw
        vx_fwd = fwd_speed * math.cos(fwd_yaw)
        vy_fwd = fwd_speed * math.sin(fwd_yaw)

        # Lateral correction perpendicular to pipeline direction
        vx_lat = 0.0
        vy_lat = 0.0
        if self._pipeline_detected:
            lat_cmd = max(-0.3, min(0.3, -lat_gain * self._pipeline_offset))
            perp_yaw = fwd_yaw + math.pi / 2
            vx_lat = lat_cmd * math.cos(perp_yaw)
            vy_lat = lat_cmd * math.sin(perp_yaw)

        ez = target_alt - self._pose_z

        t = Twist()
        t.linear.x = vx_fwd + vx_lat
        t.linear.y = vy_fwd + vy_lat
        t.linear.z = max(-0.2, min(0.2, kp_z * ez))

        # Yaw toward pipeline direction
        yaw_err = (fwd_yaw - self._current_yaw + math.pi) % (2 * math.pi) - math.pi
        kp_yaw = self.get_parameter('yaw_p_gain').value
        t.angular.z = max(-1.0, min(1.0, kp_yaw * yaw_err))

        return t

    def _clamp_and_publish(self, t):
        lin_max = self.get_parameter('twist_linear_max').value
        ang_max = self.get_parameter('twist_angular_max').value
        t.linear.x = max(-lin_max, min(lin_max, t.linear.x))
        t.linear.y = max(-lin_max, min(lin_max, t.linear.y))
        t.linear.z = max(-lin_max, min(lin_max, t.linear.z))
        t.angular.z = max(-ang_max, min(ang_max, t.angular.z))
        self.cmd_vel_pub.publish(t)

    def _publish_zero_vel(self):
        self.cmd_vel_pub.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = PetrobrasNavNode()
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
