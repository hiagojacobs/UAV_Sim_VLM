#!/usr/bin/python3
"""
VLM Air - Interactive Test Menu Node (ROS2 / MAVROS / PX4)
Console-based menu for testing drone operations: arming, takeoff, position
setpoints, EKF origin, mode switching, and scripted test flights.

Usage:
  ros2 launch vlm_mission vlm_test.launch.py
  # or standalone:
  ros2 run vlm_mission test_menu_node.py
"""

import math
import time
import threading
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from std_msgs.msg import String, Bool
from geometry_msgs.msg import PoseStamped, Quaternion, Twist
from geographic_msgs.msg import GeoPointStamped
from sensor_msgs.msg import BatteryState

try:
    from mavros_msgs.srv import CommandBool, SetMode, CommandTOL, CommandLong
    from mavros_msgs.msg import State
    MAVROS_AVAILABLE = True
except ImportError:
    MAVROS_AVAILABLE = False
    print('[WARN] mavros_msgs not available')


class TestMenuNode(Node):
    def __init__(self):
        super().__init__('test_menu')

        self.declare_parameter('mavros_namespace', '/mavros')
        self.declare_parameter('target_altitude', 1.5)
        self.declare_parameter('ekf_origin_lat', 0.0)
        self.declare_parameter('ekf_origin_lon', 0.0)
        self.declare_parameter('ekf_origin_alt', 0.0)

        self.ns = self.get_parameter('mavros_namespace').value
        self.target_alt = self.get_parameter('target_altitude').value

        # State
        self.current_pose = PoseStamped()
        self.drone_state = State()
        self.battery_voltage = 0.0
        self._setpoint_active = False
        self._setpoint_timer = None
        self.target_setpoint = PoseStamped()
        self.target_setpoint.header.frame_id = 'map'

        # QoS for MAVROS telemetry
        qos_be = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST, depth=10
        )

        # Subscribers
        self.create_subscription(PoseStamped, f'{self.ns}/local_position/pose',
                                 self._pose_cb, qos_be)
        self.create_subscription(State, f'{self.ns}/state',
                                 self._state_cb, qos_be)
        self.create_subscription(BatteryState, f'{self.ns}/battery',
                                 self._battery_cb, qos_be)

        # Publishers
        self.setpoint_pub = self.create_publisher(
            PoseStamped, f'{self.ns}/setpoint_position/local', 10)
        self.vel_pub = self.create_publisher(
            Twist, f'{self.ns}/setpoint_velocity/cmd_vel_unstamped', 10)
        self.gp_origin_pub = self.create_publisher(
            GeoPointStamped, f'{self.ns}/global_position/set_gp_origin', 10)

        # QR detection
        self.qr_detections = []
        self._qr_lock = threading.Lock()
        self.create_subscription(String, '/vlm/qr_detected', self._qr_cb, 10)

        # Mission topics
        self.mission_start_pub = self.create_publisher(Bool, '/vlm/mission_start', 10)
        self.mission_cmd_pub = self.create_publisher(String, '/vlm/mission_command', 10)
        for i in range(1, 5):
            setattr(self, f'mission_{i}_pub',
                    self.create_publisher(Bool, f'/vlm/mission_{i}_start', 10))

        # Service clients
        if MAVROS_AVAILABLE:
            self.arm_client = self.create_client(CommandBool, f'{self.ns}/cmd/arming')
            self.mode_client = self.create_client(SetMode, f'{self.ns}/set_mode')
            self.takeoff_client = self.create_client(CommandTOL, f'{self.ns}/cmd/takeoff')
            self.cmd_client = self.create_client(CommandLong, f'{self.ns}/cmd/command')

        self.get_logger().info('Test Menu Node ready')

    # ─── Callbacks ───

    def _pose_cb(self, msg):
        self.current_pose = msg

    def _state_cb(self, msg):
        self.drone_state = msg

    def _battery_cb(self, msg):
        self.battery_voltage = msg.voltage

    def _qr_cb(self, msg):
        with self._qr_lock:
            self.qr_detections.append((time.monotonic(), msg.data))

    # ─── Helpers ───

    def _pos(self):
        p = self.current_pose.pose.position
        return p.x, p.y, p.z

    def _yaw(self):
        q = self.current_pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny, cosy)

    def _yaw_quat(self, yaw_rad):
        return Quaternion(x=0.0, y=0.0,
                          z=float(math.sin(yaw_rad / 2.0)),
                          w=float(math.cos(yaw_rad / 2.0)))

    def _call_service(self, client, request, name='service', timeout=5.0):
        if not client.wait_for_service(timeout_sec=timeout):
            print(f'  [ERROR] {name} service not available')
            return None
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if future.result() is not None:
            print(f'  [OK] {name}: {future.result()}')
            return future.result()
        print(f'  [ERROR] {name} call failed')
        return None

    # ─── Setpoint streaming ───

    def _start_setpoints(self):
        if self._setpoint_timer is None:
            self._setpoint_timer = self.create_timer(0.05, self._publish_setpoint)
            self._setpoint_active = True
            print('  Setpoint streaming started (20Hz)')

    def _stop_setpoints(self):
        if self._setpoint_timer is not None:
            self.destroy_timer(self._setpoint_timer)
            self._setpoint_timer = None
            self._setpoint_active = False
            print('  Setpoint streaming stopped')

    def _publish_setpoint(self):
        self.target_setpoint.header.stamp = self.get_clock().now().to_msg()
        self.setpoint_pub.publish(self.target_setpoint)

    def _set_target(self, x, y, z, yaw=None):
        self.target_setpoint.pose.position.x = float(x)
        self.target_setpoint.pose.position.y = float(y)
        self.target_setpoint.pose.position.z = float(z)
        if yaw is not None:
            self.target_setpoint.pose.orientation = self._yaw_quat(yaw)
        else:
            self.target_setpoint.pose.orientation = self._yaw_quat(self._yaw())

    # ─── Drone commands ───

    def cmd_set_ekf_origin(self):
        lat = self.get_parameter('ekf_origin_lat').value
        lon = self.get_parameter('ekf_origin_lon').value
        alt = self.get_parameter('ekf_origin_alt').value
        msg = GeoPointStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.position.latitude = float(lat)
        msg.position.longitude = float(lon)
        msg.position.altitude = float(alt)
        for _ in range(5):
            self.gp_origin_pub.publish(msg)
            time.sleep(0.2)
        print(f'  EKF origin published: ({lat}, {lon}, {alt})')

    def cmd_arm(self):
        if not MAVROS_AVAILABLE:
            return
        req = CommandBool.Request(value=True)
        self._call_service(self.arm_client, req, 'ARM')

    def cmd_disarm(self):
        if not MAVROS_AVAILABLE:
            return
        req = CommandBool.Request(value=False)
        self._call_service(self.arm_client, req, 'DISARM')

    def cmd_set_mode(self, mode):
        if not MAVROS_AVAILABLE:
            return
        req = SetMode.Request(custom_mode=mode)
        self._call_service(self.mode_client, req, f'SET_MODE({mode})')

    def cmd_takeoff(self, alt=None):
        if alt is None:
            alt = self.target_alt
        if not MAVROS_AVAILABLE:
            return
        req = CommandTOL.Request(altitude=float(alt))
        self._call_service(self.takeoff_client, req, f'TAKEOFF({alt}m)')

    def cmd_land(self):
        self.cmd_set_mode('AUTO.LAND')

    def cmd_goto(self, x, y, z, yaw=None):
        self._set_target(x, y, z, yaw)
        self._start_setpoints()
        print(f'  Target: ({x:.2f}, {y:.2f}, {z:.2f})')

    # ─── Scripted test flights ───

    def test_offboard_takeoff_land(self):
        """Full OFFBOARD sequence: EKF origin -> stream setpoints -> arm -> OFFBOARD -> climb -> land"""
        x, y, z = self._pos()
        alt = self.target_alt
        yaw = self._yaw()

        print('\n=== OFFBOARD Takeoff + Land Test ===')

        print('[1/7] Setting EKF origin...')
        self.cmd_set_ekf_origin()
        time.sleep(2)

        print('[2/7] Pre-streaming setpoints at current position...')
        self._set_target(x, y, max(z, 0.0), yaw)
        self._start_setpoints()
        time.sleep(2)

        print('[3/7] Arming...')
        self.cmd_arm()
        time.sleep(2)

        print(f'[4/7] Switching to OFFBOARD...')
        self.cmd_set_mode('OFFBOARD')
        time.sleep(1)

        print(f'[5/7] Climbing to {alt}m...')
        self._set_target(x, y, alt, yaw)
        time.sleep(6)

        x2, y2, z2 = self._pos()
        print(f'  Current: ({x2:.2f}, {y2:.2f}, {z2:.2f})')

        print('[6/7] Landing...')
        self.cmd_land()
        time.sleep(8)

        print('[7/7] Disarming...')
        self._stop_setpoints()
        self.cmd_disarm()
        print('=== Test complete ===\n')

    def test_box_pattern(self):
        """Fly a box pattern: takeoff -> 4 waypoints -> land"""
        alt = self.target_alt
        x0, y0, _ = self._pos()
        yaw = self._yaw()
        side = 1.0

        try:
            s = input(f'  Box side length [{side}m]: ').strip()
            if s:
                side = float(s)
        except ValueError:
            pass

        print(f'\n=== Box Pattern ({side}m side) ===')

        print('[1/8] EKF origin + arm + OFFBOARD...')
        self.cmd_set_ekf_origin()
        time.sleep(2)
        self._set_target(x0, y0, 0.0, yaw)
        self._start_setpoints()
        time.sleep(2)
        self.cmd_arm()
        time.sleep(2)
        self.cmd_set_mode('OFFBOARD')
        time.sleep(1)

        print(f'[2/8] Takeoff to {alt}m...')
        self._set_target(x0, y0, alt, yaw)
        time.sleep(5)

        waypoints = [
            (x0 + side, y0,        alt, 'Forward'),
            (x0 + side, y0 + side, alt, 'Left'),
            (x0,        y0 + side, alt, 'Back'),
            (x0,        y0,        alt, 'Right (home)'),
        ]

        for i, (wx, wy, wz, label) in enumerate(waypoints):
            print(f'[{3+i}/8] {label} -> ({wx:.2f}, {wy:.2f})...')
            self._set_target(wx, wy, wz, yaw)
            time.sleep(5)
            cx, cy, cz = self._pos()
            print(f'  Current: ({cx:.2f}, {cy:.2f}, {cz:.2f})')

        print('[7/8] Landing...')
        self.cmd_land()
        time.sleep(8)

        print('[8/8] Disarming...')
        self._stop_setpoints()
        self.cmd_disarm()
        print('=== Box complete ===\n')

    def test_forward_and_back(self):
        """Takeoff -> fly forward -> return -> land"""
        alt = self.target_alt
        x0, y0, _ = self._pos()
        yaw = self._yaw()
        dist = 1.0

        try:
            s = input(f'  Forward distance [{dist}m]: ').strip()
            if s:
                dist = float(s)
        except ValueError:
            pass

        print(f'\n=== Forward {dist}m + Return ===')

        self.cmd_set_ekf_origin()
        time.sleep(2)
        self._set_target(x0, y0, 0.0, yaw)
        self._start_setpoints()
        time.sleep(2)
        self.cmd_arm()
        time.sleep(2)
        self.cmd_set_mode('OFFBOARD')
        time.sleep(1)

        print(f'Takeoff to {alt}m...')
        self._set_target(x0, y0, alt, yaw)
        time.sleep(5)

        fx = x0 + dist * math.cos(yaw)
        fy = y0 + dist * math.sin(yaw)
        print(f'Forward to ({fx:.2f}, {fy:.2f})...')
        self._set_target(fx, fy, alt, yaw)
        time.sleep(5)

        cx, cy, cz = self._pos()
        print(f'  At ({cx:.2f}, {cy:.2f}, {cz:.2f}), returning...')
        self._set_target(x0, y0, alt, yaw)
        time.sleep(5)

        print('Landing...')
        self.cmd_land()
        time.sleep(8)
        self._stop_setpoints()
        self.cmd_disarm()
        print('=== Done ===\n')

    def test_altitude_hold(self):
        """Takeoff and hover for N seconds, then land"""
        alt = self.target_alt
        hold = 10

        try:
            s = input(f'  Hold time [{hold}s]: ').strip()
            if s:
                hold = int(s)
        except ValueError:
            pass

        x0, y0, _ = self._pos()
        yaw = self._yaw()

        print(f'\n=== Hover at {alt}m for {hold}s ===')
        self.cmd_set_ekf_origin()
        time.sleep(2)
        self._set_target(x0, y0, 0.0, yaw)
        self._start_setpoints()
        time.sleep(2)
        self.cmd_arm()
        time.sleep(2)
        self.cmd_set_mode('OFFBOARD')
        time.sleep(1)

        self._set_target(x0, y0, alt, yaw)
        for i in range(hold):
            cx, cy, cz = self._pos()
            print(f'  [{i+1}/{hold}] ({cx:.2f}, {cy:.2f}, {cz:.2f})')
            time.sleep(1)

        self.cmd_land()
        time.sleep(8)
        self._stop_setpoints()
        self.cmd_disarm()
        print('=== Done ===\n')

    def test_yaw_rotation(self):
        """Takeoff and rotate 360 degrees, then land"""
        alt = self.target_alt
        x0, y0, _ = self._pos()
        yaw0 = self._yaw()

        print(f'\n=== Yaw rotation test ===')
        self.cmd_set_ekf_origin()
        time.sleep(2)
        self._set_target(x0, y0, 0.0, yaw0)
        self._start_setpoints()
        time.sleep(2)
        self.cmd_arm()
        time.sleep(2)
        self.cmd_set_mode('OFFBOARD')
        time.sleep(1)

        self._set_target(x0, y0, alt, yaw0)
        time.sleep(5)

        steps = 12
        for i in range(steps + 1):
            yaw = yaw0 + (2 * math.pi * i / steps)
            self._set_target(x0, y0, alt, yaw)
            print(f'  Yaw: {math.degrees(yaw):.0f} deg')
            time.sleep(2)

        self.cmd_land()
        time.sleep(8)
        self._stop_setpoints()
        self.cmd_disarm()
        print('=== Done ===\n')

    # ─── Shape flights ───

    def _auto_startup(self, label='Shape'):
        """Shared startup: EKF origin -> stream -> arm -> OFFBOARD -> takeoff."""
        alt = self.target_alt
        x0, y0, _ = self._pos()
        yaw = self._yaw()
        print(f'\n=== {label} at {alt}m ===')
        print('  Startup: EKF origin...')
        self.cmd_set_ekf_origin()
        time.sleep(2)
        self._set_target(x0, y0, 0.0, yaw)
        self._start_setpoints()
        time.sleep(2)
        print('  Startup: Arming...')
        self.cmd_arm()
        time.sleep(2)
        print('  Startup: OFFBOARD...')
        self.cmd_set_mode('OFFBOARD')
        time.sleep(1)
        print(f'  Startup: Takeoff to {alt}m...')
        self._set_target(x0, y0, alt, yaw)
        time.sleep(5)
        return x0, y0, alt, yaw

    def _auto_landing(self):
        """Shared landing: AUTO.LAND -> disarm -> stop setpoints."""
        print('  Landing...')
        self.cmd_land()
        time.sleep(8)
        self._stop_setpoints()
        self.cmd_disarm()
        print('=== Done ===\n')

    def _fly_waypoints(self, waypoints, dwell=0.15):
        """Fly through a list of (x, y, z) waypoints with dwell time per point."""
        total = len(waypoints)
        for i, (wx, wy, wz) in enumerate(waypoints):
            yaw = self._yaw()
            self._set_target(wx, wy, wz, yaw)
            if (i % max(1, total // 10)) == 0 or i == total - 1:
                print(f'  [{i+1}/{total}] ({wx:.2f}, {wy:.2f}, {wz:.2f})')
            time.sleep(dwell)

    def shape_circle(self):
        """Fly a circle"""
        radius = 1.0
        try:
            s = input(f'  Radius [{radius}m]: ').strip()
            if s:
                radius = float(s)
        except ValueError:
            pass

        x0, y0, alt, yaw = self._auto_startup(f'Circle r={radius}m')

        points = 72
        waypoints = []
        for i in range(points + 1):
            theta = 2 * math.pi * i / points
            wx = x0 + radius * math.cos(theta) - radius
            wy = y0 + radius * math.sin(theta)
            waypoints.append((wx, wy, alt))

        self._fly_waypoints(waypoints, dwell=0.2)
        self._set_target(x0, y0, alt)
        time.sleep(3)
        self._auto_landing()

    def shape_square(self):
        """Fly a square"""
        side = 1.0
        try:
            s = input(f'  Side length [{side}m]: ').strip()
            if s:
                side = float(s)
        except ValueError:
            pass

        x0, y0, alt, yaw = self._auto_startup(f'Square {side}m')

        steps_per_side = 15
        waypoints = []
        corners = [
            (x0 + side, y0),
            (x0 + side, y0 + side),
            (x0,        y0 + side),
            (x0,        y0),
        ]
        prev_x, prev_y = x0, y0
        for cx, cy in corners:
            for j in range(1, steps_per_side + 1):
                frac = j / steps_per_side
                wx = prev_x + (cx - prev_x) * frac
                wy = prev_y + (cy - prev_y) * frac
                waypoints.append((wx, wy, alt))
            prev_x, prev_y = cx, cy

        self._fly_waypoints(waypoints, dwell=0.2)
        self._auto_landing()

    def shape_star(self):
        """Fly a 5-pointed star"""
        radius = 1.5
        try:
            s = input(f'  Star radius [{radius}m]: ').strip()
            if s:
                radius = float(s)
        except ValueError:
            pass

        x0, y0, alt, yaw = self._auto_startup(f'Star r={radius}m')

        # 5-pointed star vertices (outer points connected by skipping one)
        outer = []
        for i in range(5):
            angle = math.pi / 2 + 2 * math.pi * i / 5
            outer.append((x0 + radius * math.cos(angle),
                          y0 + radius * math.sin(angle)))
        # Star order: 0->2->4->1->3->0
        order = [0, 2, 4, 1, 3, 0]

        steps_per_seg = 15
        waypoints = []
        for seg in range(len(order) - 1):
            ax, ay = outer[order[seg]]
            bx, by = outer[order[seg + 1]]
            for j in range(1, steps_per_seg + 1):
                frac = j / steps_per_seg
                wx = ax + (bx - ax) * frac
                wy = ay + (by - ay) * frac
                waypoints.append((wx, wy, alt))

        self._fly_waypoints(waypoints, dwell=0.2)
        self._set_target(x0, y0, alt)
        time.sleep(3)
        self._auto_landing()

    def shape_figure_eight(self):
        """Fly a figure-8 (two tangent circles)"""
        radius = 1.0
        try:
            s = input(f'  Lobe radius [{radius}m]: ').strip()
            if s:
                radius = float(s)
        except ValueError:
            pass

        x0, y0, alt, yaw = self._auto_startup(f'Figure-8 r={radius}m')

        points_per_lobe = 48
        waypoints = []
        # Right lobe (clockwise)
        cx1, cy1 = x0, y0 + radius
        for i in range(points_per_lobe + 1):
            theta = -math.pi / 2 + 2 * math.pi * i / points_per_lobe
            wx = cx1 + radius * math.cos(theta)
            wy = cy1 + radius * math.sin(theta)
            waypoints.append((wx, wy, alt))
        # Left lobe (counter-clockwise)
        cx2, cy2 = x0, y0 - radius
        for i in range(points_per_lobe + 1):
            theta = math.pi / 2 - 2 * math.pi * i / points_per_lobe
            wx = cx2 + radius * math.cos(theta)
            wy = cy2 + radius * math.sin(theta)
            waypoints.append((wx, wy, alt))

        self._fly_waypoints(waypoints, dwell=0.15)
        self._set_target(x0, y0, alt)
        time.sleep(2)
        self._auto_landing()

    # ─── QR navigation test ───

    def test_qr_navigation(self):
        """Fly forward, wait for N QR detections, then return and land."""
        dist = 2.0
        num_qr = 3
        timeout = 120.0
        forward_speed = 0.3

        try:
            s = input(f'  Forward distance [{dist}m]: ').strip()
            if s:
                dist = float(s)
            s = input(f'  Number of QRs to read [{num_qr}]: ').strip()
            if s:
                num_qr = int(s)
            s = input(f'  Timeout [{timeout}s]: ').strip()
            if s:
                timeout = float(s)
            s = input(f'  Forward speed [{forward_speed} m/s]: ').strip()
            if s:
                forward_speed = float(s)
        except ValueError:
            pass

        x0, y0, alt, yaw0 = self._auto_startup(
            f'QR Nav: {num_qr} QRs, {dist}m fwd')

        with self._qr_lock:
            self.qr_detections.clear()

        unique_qrs = []
        phase = 'FORWARD'
        t_start = time.monotonic()
        target_x = x0 + dist * math.cos(yaw0)
        target_y = y0 + dist * math.sin(yaw0)

        print(f'  Flying forward to ({target_x:.2f}, {target_y:.2f})...')
        self._set_target(target_x, target_y, alt, yaw0)

        while time.monotonic() - t_start < timeout:
            cx, cy, cz = self._pos()

            with self._qr_lock:
                new_detections = list(self.qr_detections)
                self.qr_detections.clear()

            for t_det, qr_data in new_detections:
                if qr_data not in [q[1] for q in unique_qrs]:
                    unique_qrs.append((t_det, qr_data))
                    print(f'  *** QR #{len(unique_qrs)}/{num_qr} detected: '
                          f'"{qr_data}" at ({cx:.2f}, {cy:.2f}, {cz:.2f})')

            if len(unique_qrs) >= num_qr and phase == 'FORWARD':
                print(f'  All {num_qr} QRs read! Returning to start...')
                phase = 'RETURN'
                self._set_target(x0, y0, alt, yaw0 + math.pi)

            if phase == 'RETURN':
                dx = cx - x0
                dy = cy - y0
                if math.sqrt(dx * dx + dy * dy) < 0.3:
                    print(f'  Reached start position ({cx:.2f}, {cy:.2f})')
                    break

            if phase == 'FORWARD':
                dx = cx - target_x
                dy = cy - target_y
                if math.sqrt(dx * dx + dy * dy) < 0.3:
                    if len(unique_qrs) < num_qr:
                        print(f'  Reached forward point. Hovering and '
                              f'waiting for QRs ({len(unique_qrs)}/{num_qr})...')
                        phase = 'HOVER'

            if phase == 'HOVER':
                pass

            elapsed = time.monotonic() - t_start
            if int(elapsed) % 10 == 0 and elapsed > 0:
                remaining = timeout - elapsed
                if remaining > 0 and int(elapsed * 10) % 100 == 0:
                    print(f'  [{elapsed:.0f}s] Pos: ({cx:.2f}, {cy:.2f}, '
                          f'{cz:.2f}) QRs: {len(unique_qrs)}/{num_qr} '
                          f'Phase: {phase}')

            time.sleep(0.2)
        else:
            elapsed = time.monotonic() - t_start
            print(f'  TIMEOUT after {elapsed:.0f}s '
                  f'({len(unique_qrs)}/{num_qr} QRs read)')
            print(f'  Returning to start...')
            self._set_target(x0, y0, alt, yaw0 + math.pi)
            time.sleep(max(5, dist * 2))

        print(f'\n  --- QR Navigation Summary ---')
        print(f'  QRs detected: {len(unique_qrs)}/{num_qr}')
        for i, (t_det, qr_data) in enumerate(unique_qrs):
            print(f'    {i+1}. "{qr_data}" at t={t_det - t_start:.1f}s')
        print()

        self._set_target(x0, y0, alt, yaw0)
        time.sleep(3)
        self._auto_landing()

    # ─── Mission triggers ───

    def trigger_mission(self, n=None):
        msg = Bool()
        msg.data = True
        if n is None:
            self.mission_start_pub.publish(msg)
            print('  Full mission start signal sent')
        else:
            pub = getattr(self, f'mission_{n}_pub', None)
            if pub:
                pub.publish(msg)
                print(f'  Mission {n} start signal sent')

    # ─── Menu ───

    def print_status(self):
        x, y, z = self._pos()
        yaw = math.degrees(self._yaw())
        s = self.drone_state
        print(f'\n  ---- Drone Status ----')
        print(f'  Connected: {s.connected}  Armed: {s.armed}  Mode: {s.mode}')
        print(f'  Position:  x={x:.3f}  y={y:.3f}  z={z:.3f}')
        print(f'  Yaw: {yaw:.1f} deg   Battery: {self.battery_voltage:.1f}V')
        print(f'  Setpoints: {"STREAMING" if self._setpoint_active else "stopped"}')
        print()

    def print_menu(self):
        print('╔══════════════════════════════════════════╗')
        print('║     VLM Air - Test Menu (ROS2/PX4)     ║')
        print('╠══════════════════════════════════════════╣')
        print('║  0: Print drone status                  ║')
        print('║  1: Set EKF origin (fake GPS)           ║')
        print('║  2: ARM                                 ║')
        print('║  3: DISARM                              ║')
        print('║  4: Set mode OFFBOARD                   ║')
        print('║  5: Set mode AUTO.LAND                  ║')
        print('║  6: Set mode AUTO.RTL                   ║')
        print('║  7: Start setpoint streaming            ║')
        print('║  8: Stop setpoint streaming             ║')
        print('║  9: Go to position (x y z)              ║')
        print('╠══════════════════════════════════════════╣')
        print('║ 10: Test: OFFBOARD takeoff + land       ║')
        print('║ 11: Test: Box pattern                   ║')
        print('║ 12: Test: Forward + return              ║')
        print('║ 13: Test: Altitude hold                 ║')
        print('║ 14: Test: Yaw rotation 360              ║')
        print('╠══════════════════════════════════════════╣')
        print('║ 15: Shape: Circle                       ║')
        print('║ 16: Shape: Square                       ║')
        print('║ 17: Shape: Star (5-pointed)             ║')
        print('║ 18: Shape: Figure-8                     ║')
        print('╠══════════════════════════════════════════╣')
        print('║ 19: QR navigation (fwd + read N QRs)    ║')
        print('╠══════════════════════════════════════════╣')
        print('║ 20: Trigger full mission                ║')
        print('║ 21: Trigger mission 1 (delivery)        ║')
        print('║ 22: Trigger mission 2 (tower)           ║')
        print('║ 23: Trigger mission 3 (building)        ║')
        print('║ 24: Trigger mission 4 (return)          ║')
        print('╠══════════════════════════════════════════╣')
        print('║  q: Quit                                ║')
        print('╚══════════════════════════════════════════╝')

    def run_menu(self):
        while rclpy.ok():
            self.print_menu()
            try:
                choice = input('\n> ').strip().lower()
            except (EOFError, KeyboardInterrupt):
                break

            if choice == 'q':
                break
            elif choice == '0':
                self.print_status()
            elif choice == '1':
                self.cmd_set_ekf_origin()
            elif choice == '2':
                self.cmd_arm()
            elif choice == '3':
                self.cmd_disarm()
            elif choice == '4':
                self.cmd_set_mode('OFFBOARD')
            elif choice == '5':
                self.cmd_land()
            elif choice == '6':
                self.cmd_set_mode('AUTO.RTL')
            elif choice == '7':
                x, y, z = self._pos()
                self._set_target(x, y, max(z, self.target_alt))
                self._start_setpoints()
            elif choice == '8':
                self._stop_setpoints()
            elif choice == '9':
                try:
                    coords = input('  x y z (space separated): ').strip().split()
                    if len(coords) >= 3:
                        x, y, z = float(coords[0]), float(coords[1]), float(coords[2])
                        yaw = float(coords[3]) if len(coords) > 3 else None
                        self.cmd_goto(x, y, z, yaw)
                    else:
                        print('  Need at least x y z')
                except ValueError:
                    print('  Invalid coordinates')
            elif choice == '10':
                self.test_offboard_takeoff_land()
            elif choice == '11':
                self.test_box_pattern()
            elif choice == '12':
                self.test_forward_and_back()
            elif choice == '13':
                self.test_altitude_hold()
            elif choice == '14':
                self.test_yaw_rotation()
            elif choice == '15':
                self.shape_circle()
            elif choice == '16':
                self.shape_square()
            elif choice == '17':
                self.shape_star()
            elif choice == '18':
                self.shape_figure_eight()
            elif choice == '19':
                self.test_qr_navigation()
            elif choice == '20':
                self.trigger_mission()
            elif choice == '21':
                self.trigger_mission(1)
            elif choice == '22':
                self.trigger_mission(2)
            elif choice == '23':
                self.trigger_mission(3)
            elif choice == '24':
                self.trigger_mission(4)
            else:
                print('  Unknown option')

        self._stop_setpoints()
        print('\nTest Menu exited.')


def main(args=None):
    rclpy.init(args=args)
    node = TestMenuNode()

    # Spin in background thread so menu input doesn't block
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    # Give subscribers time to connect
    time.sleep(1)
    node.print_status()

    try:
        node.run_menu()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
