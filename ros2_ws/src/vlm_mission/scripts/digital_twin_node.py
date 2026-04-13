#!/usr/bin/python3
"""
VLM Air - Digital Twin / RViz Visualization Node

Subscribes to drone telemetry and publishes RViz-compatible markers:
- Drone path trail (nav_msgs/Path)
- Waypoint markers (saved by navigation_node)
- Mission state text overlay
- Target setpoint marker
- Orbit visualization
- Gate obstacle markers
- Arena boundary lines

Also optionally syncs the drone's real pose to a Gazebo model
for digital twin visualization.
"""

import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from std_msgs.msg import String, Bool, ColorRGBA
from geometry_msgs.msg import PoseStamped, Point, Vector3, Twist
from nav_msgs.msg import Path
from visualization_msgs.msg import Marker, MarkerArray
from builtin_interfaces.msg import Duration
import subprocess
import json


class DigitalTwinNode(Node):

    def __init__(self):
        super().__init__('digital_twin_node')

        self.declare_parameter('mavros_namespace', '/mavros')
        self.declare_parameter('pose_topic', '/mavros/local_position/pose')
        self.declare_parameter('max_path_points', 2000)
        self.declare_parameter('publish_rate', 5.0)
        self.declare_parameter('sync_gazebo', False)
        self.declare_parameter('gazebo_model_name', 'x500_vlm')
        self.declare_parameter('gazebo_world_name', 'vlm_arena')
        # Arena bounds for visualization (0 = don't draw)
        self.declare_parameter('arena_x_min', -12.0)
        self.declare_parameter('arena_x_max', 12.0)
        self.declare_parameter('arena_y_min', -12.0)
        self.declare_parameter('arena_y_max', 16.0)

        self.max_path_points = self.get_parameter('max_path_points').value
        self.sync_gazebo = self.get_parameter('sync_gazebo').value
        self.gz_model = self.get_parameter('gazebo_model_name').value
        self.gz_world = self.get_parameter('gazebo_world_name').value
        pose_topic = self.get_parameter('pose_topic').value
        rate = self.get_parameter('publish_rate').value

        self.arena_x_min = self.get_parameter('arena_x_min').value
        self.arena_x_max = self.get_parameter('arena_x_max').value
        self.arena_y_min = self.get_parameter('arena_y_min').value
        self.arena_y_max = self.get_parameter('arena_y_max').value

        # State
        self.path_msg = Path()
        self.path_msg.header.frame_id = 'map'
        self.current_pose = None
        self.mission_state = ''
        self.nav_state = ''
        self.gate_state = ''
        self.gripper_state = ''
        self.score_text = ''
        self.target_setpoint = None
        self.cmd_vel = None
        self.waypoints = []

        qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1
        )

        # Subscribers
        self.pose_sub = self.create_subscription(PoseStamped, pose_topic, self._pose_cb, qos)
        self.setpoint_sub = self.create_subscription(
            PoseStamped, f'{self.get_parameter("mavros_namespace").value}/setpoint_position/local',
            self._setpoint_cb, 10)
        self.cmd_vel_sub = self.create_subscription(
            Twist, f'{self.get_parameter("mavros_namespace").value}/setpoint_velocity/cmd_vel_unstamped',
            self._cmd_vel_cb, 10)
        self.mission_status_sub = self.create_subscription(String, '/vlm/mission_status', self._mission_cb, 10)
        self.nav_state_sub = self.create_subscription(String, '/vlm/navigation/state', self._nav_state_cb, 10)
        self.gate_state_sub = self.create_subscription(String, '/vlm/gate_state', self._gate_state_cb, 10)
        self.gripper_state_sub = self.create_subscription(String, '/vlm/gripper_state', self._gripper_state_cb, 10)
        self.score_sub = self.create_subscription(String, '/vlm/score', self._score_cb, 10)

        # Publishers
        self.path_pub = self.create_publisher(Path, '/vlm/rviz/path', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/vlm/rviz/markers', 10)
        self.setpoint_pub = self.create_publisher(PoseStamped, '/vlm/rviz/setpoint', 10)

        self.timer = self.create_timer(1.0 / rate, self._publish_all)

        mode = "Digital Twin (Gazebo sync)" if self.sync_gazebo else "RViz Monitor"
        self.get_logger().info(f'Digital Twin Node started in {mode} mode at {rate}Hz')

    def _pose_cb(self, msg: PoseStamped):
        self.current_pose = msg
        stamped = PoseStamped()
        stamped.header.stamp = self.get_clock().now().to_msg()
        stamped.header.frame_id = 'map'
        stamped.pose = msg.pose
        self.path_msg.poses.append(stamped)
        if len(self.path_msg.poses) > self.max_path_points:
            self.path_msg.poses = self.path_msg.poses[-self.max_path_points:]

    def _setpoint_cb(self, msg: PoseStamped):
        self.target_setpoint = msg

    def _cmd_vel_cb(self, msg: Twist):
        self.cmd_vel = msg

    def _mission_cb(self, msg: String):
        self.mission_state = msg.data or ''

    def _nav_state_cb(self, msg: String):
        self.nav_state = msg.data or ''

    def _gate_state_cb(self, msg: String):
        self.gate_state = msg.data or ''

    def _gripper_state_cb(self, msg: String):
        self.gripper_state = msg.data or ''

    def _score_cb(self, msg: String):
        try:
            s = json.loads(msg.data)
            self.score_text = f"Score: {s.get('total', 0)}"
        except Exception:
            self.score_text = msg.data or ''

    def _publish_all(self):
        now = self.get_clock().now().to_msg()

        # Path
        self.path_msg.header.stamp = now
        self.path_pub.publish(self.path_msg)

        # Setpoint
        if self.target_setpoint is not None:
            sp = PoseStamped()
            sp.header.stamp = now
            sp.header.frame_id = 'map'
            sp.pose = self.target_setpoint.pose
            self.setpoint_pub.publish(sp)

        # Markers
        markers = MarkerArray()
        markers.markers = []

        # 1. Drone 3D model (mesh) or fallback sphere
        if self.current_pose is not None:
            m = self._make_marker(0, 'drone_pos', Marker.MESH_RESOURCE, now)
            m.mesh_resource = 'package://vlm_mission/meshes/5010Base.dae'
            m.mesh_use_embedded_materials = True
            m.pose = self.current_pose.pose
            m.scale = Vector3(x=1.0, y=1.0, z=1.0)
            m.color = ColorRGBA(r=0.7, g=0.7, b=0.7, a=1.0)
            markers.markers.append(m)

        # 2. Velocity arrow
        if self.current_pose is not None and self.cmd_vel is not None:
            m = self._make_marker(1, 'velocity', Marker.ARROW, now)
            start = self.current_pose.pose.position
            speed = math.hypot(self.cmd_vel.linear.x, self.cmd_vel.linear.y)
            if speed > 0.05:
                scale_f = min(2.0, speed * 1.5)
                end = Point()
                end.x = start.x + self.cmd_vel.linear.x * scale_f
                end.y = start.y + self.cmd_vel.linear.y * scale_f
                end.z = start.z + self.cmd_vel.linear.z * scale_f
                m.points = [start, end]
                m.scale = Vector3(x=0.06, y=0.12, z=0.0)
                m.color = ColorRGBA(r=1.0, g=0.5, b=0.0, a=0.8)
                markers.markers.append(m)

        # 3. Target setpoint marker
        if self.target_setpoint is not None:
            p = self.target_setpoint.pose.position
            if math.isfinite(p.x) and math.isfinite(p.y) and abs(p.x) < 1000:
                m = self._make_marker(2, 'setpoint', Marker.CUBE, now)
                m.pose = self.target_setpoint.pose
                m.scale = Vector3(x=0.2, y=0.2, z=0.2)
                m.color = ColorRGBA(r=1.0, g=0.0, b=0.5, a=0.6)
                markers.markers.append(m)

        # 4. Mission state text
        state_text = self._format_state_text()
        if state_text:
            m = self._make_marker(3, 'mission_text', Marker.TEXT_VIEW_FACING, now)
            m.text = state_text
            if self.current_pose is not None:
                m.pose.position.x = self.current_pose.pose.position.x
                m.pose.position.y = self.current_pose.pose.position.y
                m.pose.position.z = self.current_pose.pose.position.z + 0.6
            else:
                m.pose.position.z = 2.5
            m.scale = Vector3(x=0.0, y=0.0, z=0.18)
            is_safety = 'SAFETY_' in state_text
            if is_safety:
                m.color = ColorRGBA(r=1.0, g=0.15, b=0.15, a=1.0)
            else:
                m.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=0.9)
            markers.markers.append(m)

        # 5. Arena boundary lines
        arena_markers = self._make_arena_markers(now)
        markers.markers.extend(arena_markers)

        # 6. Gate state indicator
        if self.gate_state and not self.gate_state.startswith('none'):
            gate_m = self._make_gate_marker(6, now)
            if gate_m:
                markers.markers.append(gate_m)

        # 7. Gripper state indicator
        if self.gripper_state and self.gripper_state != 'idle':
            grip_m = self._make_gripper_marker(7, now)
            if grip_m:
                markers.markers.append(grip_m)

        self.marker_pub.publish(markers)

        # Gazebo sync
        if self.sync_gazebo and self.current_pose is not None:
            self._sync_to_gazebo()

    def _format_state_text(self) -> str:
        parts = []
        if self.mission_state:
            try:
                fields = dict(f.split(':') for f in self.mission_state.split('|') if ':' in f)
                state = fields.get('STATE', '?')
                mode = fields.get('MODE', '?')
                alt = fields.get('ALT', '?')
                parts.append(f"{state}\nPX4:{mode} Alt:{alt}m")
            except Exception:
                parts.append(self.mission_state)
        if self.nav_state:
            parts.append(f"Nav: {self.nav_state}")
        if self.gripper_state and self.gripper_state != 'idle':
            parts.append(f"Gripper: {self.gripper_state.upper()}")
        if self.score_text:
            parts.append(self.score_text)
        return '\n'.join(parts)

    def _make_marker(self, mid: int, ns: str, mtype: int, stamp) -> Marker:
        m = Marker()
        m.header.frame_id = 'map'
        m.header.stamp = stamp
        m.ns = ns
        m.id = mid
        m.type = mtype
        m.action = Marker.ADD
        m.lifetime = Duration(sec=0, nanosec=int(0.5e9))
        m.pose.orientation.w = 1.0
        return m

    def _make_arena_markers(self, stamp) -> list:
        x0, x1 = self.arena_x_min, self.arena_x_max
        y0, y1 = self.arena_y_min, self.arena_y_max
        if x0 == 0.0 and x1 == 0.0 and y0 == 0.0 and y1 == 0.0:
            return []

        m = self._make_marker(10, 'arena', Marker.LINE_STRIP, stamp)
        m.scale = Vector3(x=0.05, y=0.0, z=0.0)
        m.color = ColorRGBA(r=0.3, g=0.8, b=0.3, a=0.5)
        m.lifetime = Duration(sec=2, nanosec=0)
        corners = [
            Point(x=x0, y=y0, z=0.05),
            Point(x=x1, y=y0, z=0.05),
            Point(x=x1, y=y1, z=0.05),
            Point(x=x0, y=y1, z=0.05),
            Point(x=x0, y=y0, z=0.05),
        ]
        m.points = corners
        return [m]

    def _make_gate_marker(self, mid: int, stamp) -> Marker:
        parts = self.gate_state.split(':')
        phase = parts[0] if len(parts) > 0 else 'none'
        color_name = parts[1] if len(parts) > 1 else ''
        if phase == 'none':
            return None

        m = self._make_marker(mid, 'gate', Marker.TEXT_VIEW_FACING, stamp)
        m.text = f"GATE: {phase.upper()} ({color_name})"
        if self.current_pose is not None:
            m.pose.position.x = self.current_pose.pose.position.x
            m.pose.position.y = self.current_pose.pose.position.y
            m.pose.position.z = self.current_pose.pose.position.z + 0.9
        else:
            m.pose.position.z = 3.0
        m.scale = Vector3(x=0.0, y=0.0, z=0.15)
        if phase == 'approaching':
            m.color = ColorRGBA(r=1.0, g=0.8, b=0.0, a=0.9)
        elif phase == 'passing':
            m.color = ColorRGBA(r=1.0, g=0.0, b=0.0, a=0.9)
        else:
            m.color = ColorRGBA(r=0.0, g=1.0, b=0.0, a=0.9)
        return m

    def _make_gripper_marker(self, mid: int, stamp) -> Marker:
        m = self._make_marker(mid, 'gripper', Marker.TEXT_VIEW_FACING, stamp)
        label = self.gripper_state.upper()
        m.text = f"GRIPPER: {label}"
        if self.current_pose is not None:
            m.pose.position.x = self.current_pose.pose.position.x
            m.pose.position.y = self.current_pose.pose.position.y
            m.pose.position.z = self.current_pose.pose.position.z - 0.4
        else:
            m.pose.position.z = 1.0
        m.scale = Vector3(x=0.0, y=0.0, z=0.15)
        if self.gripper_state == 'opening':
            m.color = ColorRGBA(r=1.0, g=0.6, b=0.0, a=0.9)
        elif self.gripper_state == 'released':
            m.color = ColorRGBA(r=0.0, g=1.0, b=0.0, a=0.9)
        elif self.gripper_state == 'closing':
            m.color = ColorRGBA(r=0.3, g=0.6, b=1.0, a=0.9)
        else:
            m.color = ColorRGBA(r=0.7, g=0.7, b=0.7, a=0.7)
        return m

    def _sync_to_gazebo(self):
        """Move the Gazebo model to match the real drone's pose."""
        p = self.current_pose.pose.position
        q = self.current_pose.pose.orientation
        try:
            cmd = [
                'gz', 'service', '-s',
                f'/world/{self.gz_world}/set_pose',
                '--reqtype', 'gz.msgs.Pose',
                '--reptype', 'gz.msgs.Boolean',
                '--timeout', '100',
                '--req',
                f'name: "{self.gz_model}" '
                f'position: {{x: {p.x}, y: {p.y}, z: {p.z}}} '
                f'orientation: {{x: {q.x}, y: {q.y}, z: {q.z}, w: {q.w}}}'
            ]
            subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except Exception:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = DigitalTwinNode()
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
