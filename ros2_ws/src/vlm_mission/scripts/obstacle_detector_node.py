#!/usr/bin/python3
"""
VLM Air - Obstacle Detector Node
Detects yellow and red gate obstacles from forward camera.
Yellow gates: fly through (center and pass)
Red gates: fly over (climb above and pass)
Publishes gate state for navigation_node to execute maneuvers.
"""

import math
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String, Float64
from geometry_msgs.msg import Vector3
from cv_bridge import CvBridge
import cv2
import numpy as np
from node_logger import NodeLogger

_log = NodeLogger("Obstacle", "magenta")


class ObstacleDetectorNode(Node):

    def __init__(self):
        super().__init__('obstacle_detector_node')

        # --- Parameters ---
        self.declare_parameter('camera_topic', '/camera/forward/image_raw')
        self.declare_parameter('camera_qos_reliable', True)
        self.declare_parameter('detect_gates', False)
        self.declare_parameter('use_clahe', False)
        self.declare_parameter('publish_debug', True)
        self.declare_parameter('min_gate_area', 1500)
        self.declare_parameter('gate_aspect_min', 0.3)
        self.declare_parameter('gate_aspect_max', 3.0)
        self.declare_parameter('gate_near_area', 25000)
        self.declare_parameter('gate_cleared_frames', 15)
        self.declare_parameter('gate_collision_area_ratio', 0.45)
        self.declare_parameter('processing_rate', 15.0)

        # Yellow HSV range
        self.declare_parameter('yellow_h_min', 18)
        self.declare_parameter('yellow_h_max', 38)
        self.declare_parameter('yellow_s_min', 80)
        self.declare_parameter('yellow_v_min', 80)
        # Red HSV ranges (two ranges because red wraps around hue 0/180)
        self.declare_parameter('red1_h_min', 0)
        self.declare_parameter('red1_h_max', 12)
        self.declare_parameter('red2_h_min', 160)
        self.declare_parameter('red2_h_max', 180)
        self.declare_parameter('red_s_min', 80)
        self.declare_parameter('red_v_min', 80)

        # Load params
        camera_topic = self.get_parameter('camera_topic').value
        cam_reliable = self.get_parameter('camera_qos_reliable').value
        v = self.get_parameter('detect_gates').value
        self.detect_gates = v if isinstance(v, bool) else (str(v).lower() == 'true')
        self.use_clahe = self.get_parameter('use_clahe').value
        self.publish_debug = self.get_parameter('publish_debug').value
        self.min_gate_area = self.get_parameter('min_gate_area').value
        self.gate_aspect_min = self.get_parameter('gate_aspect_min').value
        self.gate_aspect_max = self.get_parameter('gate_aspect_max').value
        self.gate_near_area = self.get_parameter('gate_near_area').value
        self.gate_cleared_frames = self.get_parameter('gate_cleared_frames').value
        self.gate_collision_area_ratio = self.get_parameter('gate_collision_area_ratio').value

        self.yellow_lower = np.array([
            self.get_parameter('yellow_h_min').value,
            self.get_parameter('yellow_s_min').value,
            self.get_parameter('yellow_v_min').value
        ])
        self.yellow_upper = np.array([
            self.get_parameter('yellow_h_max').value, 255, 255
        ])
        self.red_lower1 = np.array([
            self.get_parameter('red1_h_min').value,
            self.get_parameter('red_s_min').value,
            self.get_parameter('red_v_min').value
        ])
        self.red_upper1 = np.array([
            self.get_parameter('red1_h_max').value, 255, 255
        ])
        self.red_lower2 = np.array([
            self.get_parameter('red2_h_min').value,
            self.get_parameter('red_s_min').value,
            self.get_parameter('red_v_min').value
        ])
        self.red_upper2 = np.array([
            self.get_parameter('red2_h_max').value, 255, 255
        ])

        self.bridge = CvBridge()

        # Gate tracking state
        self._no_gate_count = 0
        self._last_gate_color = ""
        self._last_gate_action = ""
        self._gate_scored_this_encounter = False
        self._gate_collision_scored = False
        self._last_log_time = 0.0
        self._frame_count = 0
        self._no_image_warned = False
        proc_rate = self.get_parameter('processing_rate').value
        self._min_process_interval = 1.0 / max(1.0, proc_rate)
        self._last_process_time = 0.0

        # QoS
        cam_reliability = QoSReliabilityPolicy.RELIABLE if cam_reliable else QoSReliabilityPolicy.BEST_EFFORT
        qos_camera = QoSProfile(
            reliability=cam_reliability,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            durability=QoSDurabilityPolicy.VOLATILE
        )

        # Publishers
        self.obstacle_pub = self.create_publisher(String, '/vlm/obstacle_detected', 10)
        self.action_pub = self.create_publisher(Vector3, '/vlm/obstacle_action', 10)
        qos_gate = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5
        )
        self.gate_state_pub = self.create_publisher(String, '/vlm/gate_state', qos_gate)
        self.gate_offset_pub = self.create_publisher(Float64, '/vlm/gate_lateral_offset', qos_gate)
        if self.publish_debug:
            self.debug_pub = self.create_publisher(Image, '/vlm/obstacle_debug_image', 10)

        # Subscriber
        self.image_sub = self.create_subscription(
            Image, camera_topic, self.image_callback, qos_camera
        )

        _log.info(
            f'Obstacle Detector started on {camera_topic} '
            f'(gates={"ON" if self.detect_gates else "OFF"}, '
            f'qos={"RELIABLE" if cam_reliable else "BEST_EFFORT"}) '
            f'yellow_hsv=[{self.yellow_lower.tolist()}-{self.yellow_upper.tolist()}]'
        )

        self._watchdog_timer = self.create_timer(5.0, self._watchdog_cb)

    def _watchdog_cb(self):
        if self._frame_count == 0 and not self._no_image_warned:
            _log.warn(
                'No images received on forward camera! Check camera driver/connection.')
            self._no_image_warned = True

    def image_callback(self, msg: Image):
        self._frame_count += 1
        now_t = time.time()
        if (now_t - self._last_process_time) < self._min_process_interval:
            return
        self._last_process_time = now_t
        if self._frame_count == 1:
            _log.info(f'First forward camera frame received ({msg.width}x{msg.height})')

        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as e:
            _log.error(f'Image conversion failed: {e}')
            return

        if not self.detect_gates:
            self._publish_gate_state('none', '', 0.0)
            return

        detections = self._detect_gates(cv_image)
        img_h, img_w = cv_image.shape[:2]

        if detections:
            self._no_gate_count = 0
            best = max(detections, key=lambda d: d['area'])
            self._last_gate_color = best['color']
            self._last_gate_action = best['action']

            center_x = best['position'][0]
            lateral_offset = (center_x - img_w / 2.0) / (img_w / 2.0)
            img_area = img_w * img_h if (img_w * img_h) > 0 else 1
            area_ratio = best['area'] / img_area

            # Determine proximity phase
            if best['area'] >= self.gate_near_area:
                phase = 'passing'
            else:
                phase = 'approaching'

            self._publish_gate_state(phase, best['color'], lateral_offset)
            self._publish_action(best, img_w, phase == 'passing')

            # Collision detection: gate fills an extreme portion of the image
            if (area_ratio >= self.gate_collision_area_ratio
                    and not self._gate_collision_scored):
                self._gate_collision_scored = True
                col_msg = String()
                col_msg.data = f"{best['color']}:collision"
                self.obstacle_pub.publish(col_msg)
                _log.warn(
                    f"COLLISION detected: {best['color']} gate "
                    f"area_ratio={area_ratio:.2f} >= {self.gate_collision_area_ratio:.2f}"
                )

            now = time.time()
            if now - self._last_log_time > 1.0:
                self._last_log_time = now
                _log.info(
                    f"Gate {best['color']} {phase} area={best['area']:.0f} "
                    f"ratio={area_ratio:.2f} offset={lateral_offset:+.2f} "
                    f"action={best['action']}"
                )
        else:
            self._no_gate_count += 1
            if self._no_gate_count >= self.gate_cleared_frames:
                if self._last_gate_color:
                    _log.info(f'Gate cleared ({self._last_gate_color})')
                    self._last_gate_color = ""
                    self._last_gate_action = ""
                    self._gate_scored_this_encounter = False
                    self._gate_collision_scored = False
                self._publish_gate_state('none', '', 0.0)
                self._publish_zero_action()
            else:
                self._publish_gate_state('clearing', self._last_gate_color, 0.0)

        if self.publish_debug:
            self._draw_debug(cv_image, detections)

    def _detect_gates(self, image: np.ndarray) -> list:
        detections = []

        if self.use_clahe:
            lab = cv2.cvtColor(image, cv2.COLOR_BGR2LAB)
            l_ch, a_ch, b_ch = cv2.split(lab)
            clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
            l_ch = clahe.apply(l_ch)
            image = cv2.cvtColor(cv2.merge([l_ch, a_ch, b_ch]), cv2.COLOR_LAB2BGR)

        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)

        # Yellow
        yellow_mask = cv2.inRange(hsv, self.yellow_lower, self.yellow_upper)
        for c in self._filter_contours(yellow_mask):
            x, y, w, h = cv2.boundingRect(c)
            detections.append({
                'color': 'yellow', 'action': 'fly_through',
                'position': (x + w // 2, y + h // 2),
                'size': (w, h), 'area': cv2.contourArea(c), 'contour': c
            })

        # Red (two ranges)
        red_mask = cv2.bitwise_or(
            cv2.inRange(hsv, self.red_lower1, self.red_upper1),
            cv2.inRange(hsv, self.red_lower2, self.red_upper2)
        )
        for c in self._filter_contours(red_mask):
            x, y, w, h = cv2.boundingRect(c)
            detections.append({
                'color': 'red', 'action': 'fly_over',
                'position': (x + w // 2, y + h // 2),
                'size': (w, h), 'area': cv2.contourArea(c), 'contour': c
            })

        return detections

    def _filter_contours(self, mask: np.ndarray) -> list:
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        valid = []
        for c in contours:
            area = cv2.contourArea(c)
            if area < self.min_gate_area:
                continue
            x, y, w, h = cv2.boundingRect(c)
            if h == 0:
                continue
            ar = float(w) / h
            if self.gate_aspect_min < ar < self.gate_aspect_max:
                valid.append(c)
        return valid

    def _publish_gate_state(self, phase: str, color: str, lateral_offset: float):
        # phase: 'none', 'approaching', 'passing', 'clearing'
        msg = String()
        msg.data = f"{phase}:{color}"
        self.gate_state_pub.publish(msg)
        self.gate_offset_pub.publish(Float64(data=lateral_offset))

    def _publish_action(self, detection: dict, img_w: int, is_passing: bool):
        action = Vector3()
        if detection['action'] == 'fly_over':
            action.x = 1.0
            action.y = 0.0
        else:
            action.x = 0.0
            center_x = detection['position'][0]
            action.y = (center_x - img_w / 2.0) / (img_w / 2.0)
        # Encode gate phase+color in z: 1.0=approaching_yellow, 2.0=passing_yellow,
        # 3.0=approaching_red, 4.0=passing_red
        is_yellow = detection['color'] == 'yellow'
        if is_passing:
            action.z = 2.0 if is_yellow else 4.0
        else:
            action.z = 1.0 if is_yellow else 3.0
        self.action_pub.publish(action)

        if is_passing and not self._gate_scored_this_encounter:
            self._gate_scored_this_encounter = True
            msg = String()
            msg.data = f"{detection['color']}:{detection['action']}"
            self.obstacle_pub.publish(msg)

    def _publish_zero_action(self):
        action = Vector3()
        action.x = 0.0
        action.y = 0.0
        action.z = 0.0
        self.action_pub.publish(action)

    def _draw_debug(self, image, detections):
        debug = image.copy()
        for det in detections:
            color = (0, 255, 255) if det['color'] == 'yellow' else (0, 0, 255)
            x, y, w, h = cv2.boundingRect(det['contour'])
            cv2.rectangle(debug, (x, y), (x + w, y + h), color, 2)
            label = f"{det['color'].upper()} {det['action']} a={det['area']:.0f}"
            cv2.putText(debug, label, (x, y - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)
            cx, cy = det['position']
            cv2.circle(debug, (cx, cy), 6, color, -1)

        # Status panel
        phase = 'none'
        if detections:
            phase = 'PASSING' if max(d['area'] for d in detections) >= self.gate_near_area else 'APPROACHING'
        elif self._no_gate_count < self.gate_cleared_frames and self._last_gate_color:
            phase = 'CLEARING'
        status_color = {
            'none': (150, 150, 150), 'APPROACHING': (0, 200, 255),
            'PASSING': (0, 0, 255), 'CLEARING': (0, 255, 0)
        }.get(phase, (150, 150, 150))
        cv2.putText(debug, f"Gate: {phase}", (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, status_color, 2)

        try:
            self.debug_pub.publish(self.bridge.cv2_to_imgmsg(debug, 'bgr8'))
        except Exception:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleDetectorNode()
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
