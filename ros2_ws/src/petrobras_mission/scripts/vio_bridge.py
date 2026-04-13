#!/usr/bin/python3
"""
Petrobras Mission - VIO Bridge (Sim + Real)
Bridges odometry (Gazebo or ZED Mini) to MAVROS vision_pose/pose for EKF fusion.
Works in both SITL (Gazebo) and real hardware (ZED Mini VIO).
Includes automatic topic discovery and robust error handling.
"""

import math
import rclpy
import traceback
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from geometry_msgs.msg import PoseStamped, Quaternion, TwistStamped
from nav_msgs.msg import Odometry
from node_logger import NodeLogger

_log = NodeLogger("VIOBridge", "yellow")

IDENTITY_QUATERNION = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)


class VIOBridge(Node):
    def __init__(self):
        super().__init__('vio_bridge')

        self.declare_parameter('mavros_namespace', '/mavros')
        self.declare_parameter('odometry_topic', '/model/x500_vlm_0/odometry')
        self.declare_parameter('output_frame_id', 'odom')
        self.declare_parameter('odom_qos_reliable', True)

        self.ns = self.get_parameter('mavros_namespace').value
        if self.ns and not self.ns.startswith('/'):
            self.ns = '/' + self.ns
        self.odom_topic = self.get_parameter('odometry_topic').value
        self.output_frame_id = self.get_parameter('output_frame_id').value

        self.last_pose = None
        self.odometry_received = False
        self.msg_count = 0

        odom_reliable = self.get_parameter('odom_qos_reliable').value
        odom_reliability = QoSReliabilityPolicy.RELIABLE if odom_reliable else QoSReliabilityPolicy.BEST_EFFORT
        self.qos_odom = QoSProfile(
            reliability=odom_reliability,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10
        )

        self.vision_pub = self.create_publisher(PoseStamped, f'{self.ns}/vision_pose/pose', 10)
        self.vision_speed_pub = self.create_publisher(TwistStamped, f'{self.ns}/vision_speed/send', 10)

        self.pose_sub = self.create_subscription(Odometry, self.odom_topic, self.pose_callback, self.qos_odom)

        self.discovery_timer = self.create_timer(2.0, self.check_topic_discovery)
        self.warn_timer = self.create_timer(10.0, self.warn_if_no_odom)

        _log.info(
            f'VIO Bridge started. ns={self.ns}, odom={self.odom_topic}, '
            f'frame_id={self.output_frame_id}, qos={"RELIABLE" if odom_reliable else "BEST_EFFORT"}'
        )

    def check_topic_discovery(self):
        """If no data received, try to find the correct odometry topic."""
        if self.odometry_received:
            return

        topics = self.get_topic_names_and_types()
        found_topic = None

        priority_keywords = ['x500_vlm', 'zed', 'vio', 'odom']
        candidates = []
        for name, types in topics:
            if 'nav_msgs/msg/Odometry' in types and 'odometry' in name.lower():
                candidates.append(name)

        if not candidates:
            return

        for keyword in priority_keywords:
            for c in candidates:
                if keyword in c.lower():
                    found_topic = c
                    break
            if found_topic:
                break

        if not found_topic:
            found_topic = candidates[0]

        if found_topic and found_topic != self.odom_topic:
            _log.info(f'Discovered alternative odometry topic: {found_topic}')
            self.odom_topic = found_topic
            self.destroy_subscription(self.pose_sub)
            self.pose_sub = self.create_subscription(Odometry, self.odom_topic, self.pose_callback, self.qos_odom)

    def _is_valid(self, val):
        try:
            fval = float(val)
            return math.isfinite(fval)
        except (ValueError, TypeError):
            return False

    def _pose_valid(self, pose):
        p = pose.position
        if not (self._is_valid(p.x) and self._is_valid(p.y) and self._is_valid(p.z)):
            return False

        q = pose.orientation
        coords = [getattr(q, a, 0.0) for a in ('x', 'y', 'z', 'w')]
        if not all(self._is_valid(v) for v in coords):
            return False

        n2 = sum(float(v)**2 for v in coords)
        if n2 < 0.01 or n2 > 2.0:
            return False
        return True

    def pose_callback(self, msg: Odometry):
        """Forward each odometry pose to vision_pose with sanitization."""
        try:
            self.odometry_received = True
            self.msg_count += 1

            stamp = msg.header.stamp

            if not self._pose_valid(msg.pose.pose):
                if self.last_pose is not None:
                    self.last_pose.header.stamp = stamp
                    self.vision_pub.publish(self.last_pose)
                return

            out = PoseStamped()
            out.header.stamp = stamp
            out.header.frame_id = self.output_frame_id

            p = msg.pose.pose.position
            out.pose.position.x = float(p.x)
            out.pose.position.y = float(p.y)
            out.pose.position.z = float(p.z)

            q = msg.pose.pose.orientation
            out.pose.orientation.x = float(q.x)
            out.pose.orientation.y = float(q.y)
            out.pose.orientation.z = float(q.z)
            out.pose.orientation.w = float(q.w)

            self.last_pose = out
            self.vision_pub.publish(out)

            twist = TwistStamped()
            twist.header = out.header
            t = msg.twist.twist

            for attr in ('x', 'y', 'z'):
                lv = getattr(t.linear, attr, 0.0)
                setattr(twist.twist.linear, attr, float(lv) if self._is_valid(lv) else 0.0)
                av = getattr(t.angular, attr, 0.0)
                setattr(twist.twist.angular, attr, float(av) if self._is_valid(av) else 0.0)

            self.vision_speed_pub.publish(twist)

        except Exception as e:
            if self.msg_count % 100 == 1:
                _log.error(f'Error in VIOBridge callback: {e}\n{traceback.format_exc()}')

    def warn_if_no_odom(self):
        if not self.odometry_received:
            _log.warn(
                f'No odometry received on {self.odom_topic}. '
                'Check if Gazebo/ZED Mini and the parameter_bridge are running.'
            )


def main(args=None):
    rclpy.init(args=args)
    node = VIOBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        _log.error(f"VIOBridge crashed: {e}")
    finally:
        try:
            node.destroy_node()
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
