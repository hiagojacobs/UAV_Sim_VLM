#!/usr/bin/python3
"""
VLM Air - QR Code Reader Node
Reads and decodes QR codes from drone camera for navigation and target identification.

Camera switching logic:
  - Default: downward camera (/camera/down/image_raw) for QR codes on the ground.
  - When /vlm/use_front_camera receives True: switches to forward camera
    (/camera/forward/image_raw) for scanning towers / tall buildings.
  - When /vlm/use_front_camera receives False: switches back to downward camera.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String, Bool
from cv_bridge import CvBridge
import cv2
import numpy as np
from node_logger import NodeLogger

_log = NodeLogger("QR", "cyan")

try:
    from pyzbar import pyzbar
    PYZBAR_AVAILABLE = True
except ImportError:
    PYZBAR_AVAILABLE = False
    _log.warn("pyzbar not installed. QR detection will use OpenCV.")


class QRReaderNode(Node):
    """ROS2 node for reading QR codes from camera images."""
    
    def __init__(self):
        super().__init__('qr_reader_node')
        
        # Parameters
        self.declare_parameter('camera_topic', '/camera/down/image_raw')
        self.declare_parameter('front_camera_topic', '/camera/forward/image_raw')
        self.declare_parameter('qr_output_topic', '/vlm/qr_detected')
        self.declare_parameter('detection_rate', 10.0)  # Hz
        self.declare_parameter('camera_qos_reliable', True)
        
        self.declare_parameter('publish_debug_image', True)

        self.down_camera_topic = self.get_parameter('camera_topic').value
        self.front_camera_topic = self.get_parameter('front_camera_topic').value
        qr_output_topic = self.get_parameter('qr_output_topic').value
        detection_rate = self.get_parameter('detection_rate').value
        self._min_process_interval = 1.0 / max(1.0, detection_rate)
        self._last_process_time = 0.0
        self._publish_debug = self.get_parameter('publish_debug_image').value
        
        # Active camera flag: False = down (default), True = front (tower scanning)
        self.use_front_camera = False
        
        # CV Bridge for image conversion
        self.bridge = CvBridge()
        
        # Publishers
        self.qr_pub = self.create_publisher(String, qr_output_topic, 10)
        self.debug_image_pub = self.create_publisher(Image, '/vlm/qr_debug_image', 10)
        
        cam_reliable = self.get_parameter('camera_qos_reliable').value
        cam_reliability = QoSReliabilityPolicy.RELIABLE if cam_reliable else QoSReliabilityPolicy.BEST_EFFORT
        qos_camera = QoSProfile(
            reliability=cam_reliability,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            durability=QoSDurabilityPolicy.VOLATILE
        )

        # Subscribe to BOTH cameras simultaneously; the callback checks which one is active
        self.down_image_sub = self.create_subscription(
            Image,
            self.down_camera_topic,
            self.down_image_callback,
            qos_camera
        )

        self.front_image_sub = self.create_subscription(
            Image,
            self.front_camera_topic,
            self.front_image_callback,
            qos_camera
        )

        # Subscribe to camera switching topic
        self.camera_switch_sub = self.create_subscription(
            Bool,
            '/vlm/use_front_camera',
            self.camera_switch_callback,
            10
        )
        
        # QR detector (OpenCV fallback)
        self.qr_detector = cv2.QRCodeDetector()
        
        # Last detected QR to avoid duplicates
        self.last_qr = None
        self.last_qr_time = None
        
        _log.info(
            f'QR Reader Node started. Down camera: {self.down_camera_topic}, '
            f'Front camera: {self.front_camera_topic} (active: DOWN)'
        )

    def camera_switch_callback(self, msg: Bool):
        """Switch between down and front camera for QR detection."""
        if msg.data != self.use_front_camera:
            self.use_front_camera = msg.data
            active = 'FRONT (tower scan)' if self.use_front_camera else 'DOWN (ground QR)'
            _log.info(f'Camera switched to: {active}')

    def down_image_callback(self, msg: Image):
        """Process images from the downward camera (only when active)."""
        if not self.use_front_camera:
            self._process_image(msg)

    def front_image_callback(self, msg: Image):
        """Process images from the front camera (only when active)."""
        if self.use_front_camera:
            self._process_image(msg)

    def _process_image(self, msg: Image):
        """Process incoming camera images for QR codes (rate-limited)."""
        import time as _time
        now = _time.monotonic()
        if (now - self._last_process_time) < self._min_process_interval:
            return
        self._last_process_time = now

        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as e:
            _log.error(f'Failed to convert image: {e}')
            return
        
        qr_data = self.detect_qr(cv_image)
        
        if qr_data:
            if self._publish_debug:
                self.draw_qr_overlay(cv_image, qr_data['bbox'], qr_data['data'])
            
            current_time = self.get_clock().now()
            
            if self.last_qr != qr_data['data']:
                self.publish_qr(qr_data['data'])
                self.last_qr = qr_data['data']
                self.last_qr_time = current_time
            elif self.last_qr_time:
                elapsed = (current_time - self.last_qr_time).nanoseconds / 1e9
                if elapsed > 2.0:
                    self.publish_qr(qr_data['data'])
                    self.last_qr_time = current_time
        
        if self._publish_debug:
            try:
                debug_msg = self.bridge.cv2_to_imgmsg(cv_image, 'bgr8')
                self.debug_image_pub.publish(debug_msg)
            except Exception as e:
                _log.error(f'Failed to publish debug image: {e}')
    
    def detect_qr(self, image: np.ndarray) -> dict:
        """Detect and decode QR code from image."""
        
        # Convert to grayscale for better detection
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        
        # Try pyzbar
        if PYZBAR_AVAILABLE:
            decoded = pyzbar.decode(gray)
            if decoded:
                d = decoded[0]
                return {
                    'data': d.data.decode('utf-8'),
                    'bbox': [d.rect.left, d.rect.top, d.rect.width, d.rect.height]
                }
        
        # Fallback to OpenCV QR detector
        try:
            data, bbox, _ = self.qr_detector.detectAndDecode(gray)
        except cv2.error:
            return None
        if data and bbox is not None:
            # bbox is [top-left, top-right, bottom-right, bottom-left]
            x = int(bbox[0][0][0])
            y = int(bbox[0][0][1])
            w = int(bbox[0][2][0]) - x
            h = int(bbox[0][2][1]) - y
            return {
                'data': data,
                'bbox': [x, y, w, h]
            }
        
        return None

    def draw_qr_overlay(self, image, bbox, data):
        """Draw bounding box and data on image."""
        x, y, w, h = bbox
        cv2.rectangle(image, (x, y), (x + w, y + h), (0, 255, 0), 2)
        cv2.putText(image, data, (x, y - 10), 
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
    
    def publish_qr(self, data: str):
        """Publish detected QR code data."""
        msg = String()
        msg.data = data
        self.qr_pub.publish(msg)
        
        cam_label = 'FRONT' if self.use_front_camera else 'DOWN'
        
        # Parse navigation QR
        parsed = self.parse_navigation_qr(data)
        if parsed['is_navigation']:
            _log.info(
                f'[{cam_label}] Navigation QR: Target {parsed["current_target"]}, Directions: {parsed["directions"]}'
            )
        else:
            _log.info(f'[{cam_label}] QR detected: {data}')
    
    def parse_navigation_qr(self, data: str) -> dict:
        """
        Parse VLM navigation QR code format.
        Format: "N,E,E,S,0" where:
        - First 4 chars are directions to targets 1-4
        - Last number is current target (0 if not at target)
        """
        result = {
            'raw': data,
            'is_navigation': False,
            'directions': {},
            'current_target': 0
        }
        
        parts = data.split(',')
        if len(parts) == 5:
            result['is_navigation'] = True
            result['directions'] = {
                1: parts[0],  # Direction to target 1
                2: parts[1],  # Direction to target 2
                3: parts[2],  # Direction to target 3
                4: parts[3],  # Direction to target 4
            }
            try:
                result['current_target'] = int(parts[4])
            except ValueError:
                result['current_target'] = 0
        
        return result


def main(args=None):
    rclpy.init(args=args)
    node = QRReaderNode()
    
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
