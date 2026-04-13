#!/usr/bin/python3
"""
VLM Air Autonomous Race - Magenta Gate Detector

Detects magenta race gates from the forward camera using HSV color filtering.
Tracks gate passage by monitoring contour area changes over time:
  - Area grows as drone approaches a gate
  - Area drops sharply (or gate disappears) once the drone flies through
  - A passage event is published when this pattern is detected
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float64, String
from geometry_msgs.msg import Point
from cv_bridge import CvBridge
import cv2
import numpy as np
import time
import json
from node_logger import NodeLogger

_log = NodeLogger("GateDetector", "magenta")


class GateDetectorNode(Node):

    def __init__(self):
        super().__init__('gate_detector_node')

        self.declare_parameter('camera_topic', '/camera/forward/image_raw')
        self.declare_parameter('camera_qos_reliable', True)
        self.declare_parameter('publish_debug_image', True)
        self.declare_parameter('detection_rate', 15.0)

        self.declare_parameter('magenta_hue_min', 140)
        self.declare_parameter('magenta_hue_max', 170)
        self.declare_parameter('magenta_sat_min', 60)
        self.declare_parameter('magenta_val_min', 60)

        self.declare_parameter('min_gate_area', 800)
        self.declare_parameter('gate_approach_area', 5000)
        self.declare_parameter('gate_near_area', 20000)
        self.declare_parameter('gate_pass_min_peak_area', 8000)
        self.declare_parameter('gate_pass_cooldown', 2.0)

        camera_topic = self.get_parameter('camera_topic').value
        cam_reliable = self.get_parameter('camera_qos_reliable').value
        self.publish_debug = self.get_parameter('publish_debug_image').value
        detection_rate = self.get_parameter('detection_rate').value

        self.magenta_lower = np.array([
            self.get_parameter('magenta_hue_min').value,
            self.get_parameter('magenta_sat_min').value,
            self.get_parameter('magenta_val_min').value,
        ])
        self.magenta_upper = np.array([
            self.get_parameter('magenta_hue_max').value, 255, 255
        ])

        self.min_gate_area = self.get_parameter('min_gate_area').value
        self.gate_approach_area = self.get_parameter('gate_approach_area').value
        self.gate_near_area = self.get_parameter('gate_near_area').value
        self.gate_pass_min_peak_area = self.get_parameter('gate_pass_min_peak_area').value
        self.gate_pass_cooldown = self.get_parameter('gate_pass_cooldown').value

        self.bridge = CvBridge()

        self._peak_area = 0.0
        self._gate_approaching = False
        self._last_pass_time = 0.0
        self._no_gate_frames = 0
        self._detect_period = 1.0 / max(detection_rate, 1.0)
        self._last_detect_time = 0.0

        qos_camera = QoSProfile(
            reliability=(QoSReliabilityPolicy.RELIABLE if cam_reliable
                         else QoSReliabilityPolicy.BEST_EFFORT),
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.gate_detected_pub = self.create_publisher(Bool, '/vlm/race/gate_detected', 10)
        self.gate_center_pub = self.create_publisher(Point, '/vlm/race/gate_center', 10)
        self.gate_area_pub = self.create_publisher(Float64, '/vlm/race/gate_area', 10)
        self.gate_passed_pub = self.create_publisher(Bool, '/vlm/race/gate_passed', 10)
        self.gate_info_pub = self.create_publisher(String, '/vlm/race/gate_info', 10)
        if self.publish_debug:
            self.debug_pub = self.create_publisher(Image, '/vlm/race/gate_debug_image', 10)

        self.image_sub = self.create_subscription(
            Image, camera_topic, self._image_callback, qos_camera)

        _log.info(f'Gate detector started on {camera_topic}')

    # ------------------------------------------------------------------
    def _image_callback(self, msg):
        now = time.time()
        if now - self._last_detect_time < self._detect_period:
            return
        self._last_detect_time = now

        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as e:
            _log.error(f'CvBridge: {e}')
            return

        self._detect_gate(cv_image)

    # ------------------------------------------------------------------
    def _detect_gate(self, cv_image):
        h, w = cv_image.shape[:2]
        hsv = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.magenta_lower, self.magenta_upper)

        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                       cv2.CHAIN_APPROX_SIMPLE)

        # Aggregate all magenta contours above a low per-contour
        # threshold.  The horizontal gate (Gate 3) has 4 thin posts
        # that appear as separate small contours — aggregation ensures
        # the combined area and centroid represent the whole gate.
        per_contour_min = max(100, self.min_gate_area // 4)
        gate_contours = []
        total_area = 0.0
        weighted_cx = 0.0
        weighted_cy = 0.0

        for c in contours:
            area = cv2.contourArea(c)
            if area < per_contour_min:
                continue
            gate_contours.append(c)
            M = cv2.moments(c)
            if M["m00"] > 0:
                ccx = M["m10"] / M["m00"]
                ccy = M["m01"] / M["m00"]
            else:
                rect = cv2.boundingRect(c)
                ccx = rect[0] + rect[2] / 2
                ccy = rect[1] + rect[3] / 2
            weighted_cx += ccx * area
            weighted_cy += ccy * area
            total_area += area

        gate_detected = total_area >= self.min_gate_area
        self.gate_detected_pub.publish(Bool(data=gate_detected))

        cx, cy = w / 2.0, h / 2.0

        if gate_detected:
            cx = weighted_cx / total_area
            cy = weighted_cy / total_area

            norm_x = (cx / w) - 0.5
            norm_y = (cy / h) - 0.5

            center = Point(x=norm_x, y=norm_y, z=total_area)
            self.gate_center_pub.publish(center)
            self.gate_area_pub.publish(Float64(data=total_area))

            if total_area > self._peak_area:
                self._peak_area = total_area
            if total_area > self.gate_approach_area:
                self._gate_approaching = True

            self._no_gate_frames = 0

            info = json.dumps({
                'detected': True,
                'center_x': round(norm_x, 3),
                'center_y': round(norm_y, 3),
                'area': int(total_area),
                'n_contours': len(gate_contours),
                'approaching': self._gate_approaching,
                'near': total_area > self.gate_near_area,
            })
            self.gate_info_pub.publish(String(data=info))
        else:
            self.gate_area_pub.publish(Float64(data=0.0))
            self._no_gate_frames += 1

            now = time.time()
            if (self._gate_approaching
                    and self._peak_area > self.gate_pass_min_peak_area
                    and self._no_gate_frames >= 3
                    and now - self._last_pass_time > self.gate_pass_cooldown):
                self.gate_passed_pub.publish(Bool(data=True))
                _log.info(f'Gate PASSED (peak area {self._peak_area:.0f})')
                self._last_pass_time = now

            if self._no_gate_frames >= 5:
                self._gate_approaching = False
                self._peak_area = 0.0

        if self.publish_debug:
            debug = cv_image.copy()
            if gate_detected:
                for gc in gate_contours:
                    cv2.drawContours(debug, [gc], -1, (255, 0, 255), 2)
                cv2.circle(debug, (int(cx), int(cy)), 8, (0, 255, 0), -1)
                label = f'A:{total_area:.0f} n:{len(gate_contours)}'
                if self._gate_approaching:
                    label += ' APPROACH'
                cv2.putText(debug, label, (int(cx) - 50, int(cy) - 15),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
            try:
                self.debug_pub.publish(self.bridge.cv2_to_imgmsg(debug, 'bgr8'))
            except Exception:
                pass


def main(args=None):
    rclpy.init(args=args)
    node = GateDetectorNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
