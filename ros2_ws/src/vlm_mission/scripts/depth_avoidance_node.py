#!/usr/bin/python3
"""
VLM Air - Depth-Based Obstacle Avoidance Node
Uses a depth camera (ZED Mini real / StereoOV7251 sim) to detect obstacles
in the flight path and publish avoidance commands for navigation_node.

Divides the depth image into vertical zones (left, center, right) and
publishes the minimum distance per zone plus an avoidance recommendation.
"""

import math
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String, Bool, Float64
from geometry_msgs.msg import Vector3
from cv_bridge import CvBridge
import numpy as np
from node_logger import NodeLogger

_log = NodeLogger("DepthAvoid", "cyan")


class DepthAvoidanceNode(Node):

    def __init__(self):
        super().__init__('depth_avoidance_node')

        self.declare_parameter('depth_topic', '/camera/depth/image_raw')
        self.declare_parameter('depth_qos_reliable', True)
        self.declare_parameter('enabled', True)
        self.declare_parameter('processing_rate', 10.0)

        # Zone layout (fraction of image width)
        self.declare_parameter('left_zone_frac', 0.33)
        self.declare_parameter('right_zone_start_frac', 0.67)

        # Vertical ROI: only look at central vertical band (skip sky/floor)
        self.declare_parameter('roi_top_frac', 0.15)
        self.declare_parameter('roi_bottom_frac', 0.85)

        # Distance thresholds (meters)
        self.declare_parameter('min_valid_depth', 0.3)
        self.declare_parameter('max_valid_depth', 15.0)
        self.declare_parameter('warn_distance', 3.0)
        self.declare_parameter('critical_distance', 1.5)
        self.declare_parameter('emergency_distance', 0.8)

        # Avoidance behaviour
        self.declare_parameter('lateral_speed', 0.3)
        self.declare_parameter('climb_speed', 0.3)
        self.declare_parameter('slowdown_factor', 0.5)

        depth_topic = self.get_parameter('depth_topic').value
        depth_reliable = self.get_parameter('depth_qos_reliable').value
        self.enabled = self.get_parameter('enabled').value
        processing_rate = self.get_parameter('processing_rate').value
        self.left_zone_frac = self.get_parameter('left_zone_frac').value
        self.right_zone_start = self.get_parameter('right_zone_start_frac').value
        self.roi_top_frac = self.get_parameter('roi_top_frac').value
        self.roi_bottom_frac = self.get_parameter('roi_bottom_frac').value
        self.min_valid = self.get_parameter('min_valid_depth').value
        self.max_valid = self.get_parameter('max_valid_depth').value
        self.warn_dist = self.get_parameter('warn_distance').value
        self.critical_dist = self.get_parameter('critical_distance').value
        self.emergency_dist = self.get_parameter('emergency_distance').value
        self.lateral_speed = self.get_parameter('lateral_speed').value
        self.climb_speed = self.get_parameter('climb_speed').value
        self.slowdown_factor = self.get_parameter('slowdown_factor').value

        self._min_interval = 1.0 / max(processing_rate, 1.0)
        self._last_process_time = 0.0
        self._frame_count = 0
        self.bridge = CvBridge()

        # Publishers
        # Avoidance command: x=forward_scale(0-1), y=lateral(neg=left), z=climb
        self.avoidance_pub = self.create_publisher(Vector3, '/vlm/depth_avoidance', 10)
        # Per-zone distances for diagnostics
        self.distances_pub = self.create_publisher(Vector3, '/vlm/depth_distances', 10)
        # Simple flag: obstacle detected within critical range
        self.obstacle_detected_pub = self.create_publisher(Bool, '/vlm/depth_obstacle_detected', 10)
        # Severity string for logging: "clear", "warn", "critical", "emergency"
        self.severity_pub = self.create_publisher(String, '/vlm/depth_severity', 10)

        qos = QoSProfile(
            reliability=(QoSReliabilityPolicy.RELIABLE if depth_reliable
                         else QoSReliabilityPolicy.BEST_EFFORT),
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1
        )
        self.depth_sub = self.create_subscription(Image, depth_topic, self._depth_cb, qos)

        state = "ENABLED" if self.enabled else "DISABLED"
        _log.info(
            f'Depth Avoidance {state} on {depth_topic} '
            f'(warn={self.warn_dist}m crit={self.critical_dist}m emerg={self.emergency_dist}m)'
        )

    def _depth_cb(self, msg: Image):
        if not self.enabled:
            return

        now = time.time()
        if (now - self._last_process_time) < self._min_interval:
            return
        self._last_process_time = now
        self._frame_count += 1

        try:
            depth = self.bridge.imgmsg_to_cv2(msg, 'passthrough')
        except Exception as e:
            _log.error(f'Depth conversion failed: {e}', throttle=5.0)
            return

        if self._frame_count == 1:
            _log.info(f'First depth frame: {msg.width}x{msg.height} enc={msg.encoding}')

        depth_f = depth.astype(np.float32)

        h, w = depth_f.shape[:2]
        y_top = int(h * self.roi_top_frac)
        y_bot = int(h * self.roi_bottom_frac)
        roi = depth_f[y_top:y_bot, :]

        x_left = int(w * self.left_zone_frac)
        x_right = int(w * self.right_zone_start)

        d_left = self._zone_min_dist(roi[:, :x_left])
        d_center = self._zone_min_dist(roi[:, x_left:x_right])
        d_right = self._zone_min_dist(roi[:, x_right:])

        dist_msg = Vector3(x=d_left, y=d_center, z=d_right)
        self.distances_pub.publish(dist_msg)

        d_front = d_center
        severity = self._classify(d_left, d_center, d_right)

        self.severity_pub.publish(String(data=severity))
        self.obstacle_detected_pub.publish(Bool(data=severity in ('critical', 'emergency')))

        avoidance = Vector3()
        if severity == 'clear':
            avoidance.x = 1.0
        elif severity == 'warn':
            avoidance.x = 1.0
        elif severity == 'critical':
            avoidance.x = self.slowdown_factor
            if d_left > d_right and d_left > self.critical_dist:
                avoidance.y = -self.lateral_speed
            elif d_right > d_left and d_right > self.critical_dist:
                avoidance.y = self.lateral_speed
            else:
                avoidance.z = self.climb_speed
        elif severity == 'emergency':
            avoidance.x = 0.0
            if d_left > d_right and d_left > self.emergency_dist:
                avoidance.y = -self.lateral_speed
            elif d_right > d_left and d_right > self.emergency_dist:
                avoidance.y = self.lateral_speed
            else:
                avoidance.z = self.climb_speed

        self.avoidance_pub.publish(avoidance)

        if severity in ('critical', 'emergency') and self._frame_count % 10 == 0:
            _log.warn(
                f'{severity.upper()} obstacle: L={d_left:.1f}m C={d_center:.1f}m R={d_right:.1f}m',
                throttle=1.0
            )

    def _zone_min_dist(self, zone: np.ndarray) -> float:
        valid = zone[(zone > self.min_valid) & (zone < self.max_valid) & np.isfinite(zone)]
        if valid.size == 0:
            return self.max_valid
        return float(np.percentile(valid, 5))

    def _classify(self, d_left: float, d_center: float, d_right: float) -> str:
        d_min = min(d_left, d_center, d_right)
        if d_center <= self.emergency_dist or d_min <= self.emergency_dist * 0.7:
            return 'emergency'
        if d_center <= self.critical_dist or d_min <= self.critical_dist * 0.7:
            return 'critical'
        if d_center <= self.warn_dist:
            return 'warn'
        return 'clear'


def main(args=None):
    rclpy.init(args=args)
    node = DepthAvoidanceNode()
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
