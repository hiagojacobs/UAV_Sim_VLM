#!/usr/bin/python3
"""
Petrobras Robotics Challenge - Package Handler Node (Phase 4)

Detects black 10cm cubes on base platforms, reads QR codes on their tops
to determine the destination base (letters A-E), and coordinates with
the navigation system for pickup and delivery.

Reuses QR reading patterns from vlm_mission qr_reader_node (pyzbar).
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy
from std_msgs.msg import String, Bool
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np
import time
from node_logger import NodeLogger

_log = NodeLogger("PackageHandler", "cyan")
log_info = _log.info
log_warn = _log.warn
log_error = _log.error

try:
    from pyzbar import pyzbar
    PYZBAR_AVAILABLE = True
except ImportError:
    PYZBAR_AVAILABLE = False
    _log.warn("pyzbar not installed, QR detection will use OpenCV fallback")


class PackageHandlerNode(Node):
    def __init__(self):
        super().__init__('package_handler')

        self.declare_parameter('camera_topic', '/camera/down/image_raw')
        self.declare_parameter('camera_qos_reliable', True)
        self.declare_parameter('cube_min_area', 400)
        self.declare_parameter('cube_max_area', 8000)
        self.declare_parameter('cube_black_threshold', 60)
        self.declare_parameter('gripper_enabled', False)
        self.declare_parameter('publish_debug_image', True)
        self.declare_parameter('detection_rate', 10.0)

        self.bridge = CvBridge()
        self._active = False
        self._destination = None
        self._cube_detected = False
        self.publish_debug = self.get_parameter('publish_debug_image').value
        det_rate = self.get_parameter('detection_rate').value
        self._min_frame_interval = 1.0 / max(1.0, det_rate)
        self._last_frame_time = 0.0
        self.qr_detector = cv2.QRCodeDetector()

        # Publishers
        self.package_detected_pub = self.create_publisher(Bool, '/petrobras/package/detected', 10)
        self.destination_pub = self.create_publisher(String, '/petrobras/package/destination', 10)
        self.picked_up_pub = self.create_publisher(Bool, '/petrobras/package/picked_up', 10)
        self.delivered_pub = self.create_publisher(Bool, '/petrobras/package/delivered', 10)
        self.debug_pub = self.create_publisher(Image, '/petrobras/package/debug_image', 10)

        cam_reliable = self.get_parameter('camera_qos_reliable').value
        rel = QoSReliabilityPolicy.RELIABLE if cam_reliable else QoSReliabilityPolicy.BEST_EFFORT
        qos_cam = QoSProfile(
            reliability=rel,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5,
            durability=QoSDurabilityPolicy.VOLATILE)

        cam_topic = self.get_parameter('camera_topic').value
        self.image_sub = self.create_subscription(
            Image, cam_topic, self._image_callback, qos_cam)
        self.phase_sub = self.create_subscription(
            String, '/petrobras/phase_command', self._phase_callback, 10)

        log_info(f'Package Handler ready. Camera: {cam_topic}')

    def _phase_callback(self, msg):
        cmd = msg.data.strip()
        if cmd == 'PACKAGE_DETECT:START':
            self._active = True
            self._destination = None
            self._cube_detected = False
            log_info('Package detection activated')
        elif cmd.startswith('SIGNAL:') or cmd.startswith('PIPELINE'):
            self._active = False

    def _image_callback(self, msg):
        if not self._active:
            return

        now = time.time()
        if now - self._last_frame_time < self._min_frame_interval:
            return
        self._last_frame_time = now

        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as e:
            log_error(f'Image conversion failed: {e}')
            return

        debug = cv_image.copy() if self.publish_debug else None

        cube_found, cube_roi = self._detect_cube(cv_image, debug)
        qr_data = None

        dm = Bool(); dm.data = cube_found
        self.package_detected_pub.publish(dm)

        if cube_found and cube_roi is not None and self._destination is None:
            qr_data = self._read_qr(cube_roi)
            if qr_data is None:
                qr_data = self._read_qr(cv_image)

            if qr_data:
                dest = qr_data.strip().upper()
                if len(dest) == 1 and 'A' <= dest <= 'E':
                    self._destination = dest
                    sm = String(); sm.data = dest
                    self.destination_pub.publish(sm)
                    log_info(f'Package QR: destination = {dest}')

        if self.publish_debug and debug is not None:
            h_img, w_img = debug.shape[:2]
            self._draw_package_hud(debug, w_img, h_img, cube_found, qr_data if cube_found else None)
            if cube_found and cube_roi is not None:
                self._draw_cube_roi_inset(debug, cube_roi, w_img)
            try:
                self.debug_pub.publish(self.bridge.cv2_to_imgmsg(debug, 'bgr8'))
            except Exception:
                pass

    def _detect_cube(self, image, debug):
        """Detect black cube on lighter base surface."""
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        thresh_val = self.get_parameter('cube_black_threshold').value
        _, binary = cv2.threshold(gray, thresh_val, 255, cv2.THRESH_BINARY_INV)

        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
        binary = cv2.morphologyEx(binary, cv2.MORPH_CLOSE, kernel)
        binary = cv2.morphologyEx(binary, cv2.MORPH_OPEN, kernel)

        contours, _ = cv2.findContours(binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        min_area = self.get_parameter('cube_min_area').value
        max_area = self.get_parameter('cube_max_area').value

        best = None
        best_area = 0
        for c in contours:
            area = cv2.contourArea(c)
            if area < min_area or area > max_area:
                continue
            x, y, cw, ch = cv2.boundingRect(c)
            aspect = float(cw) / ch if ch > 0 else 0
            if 0.6 < aspect < 1.6 and area > best_area:
                best = c
                best_area = area

        if best is not None:
            x, y, cw, ch = cv2.boundingRect(best)
            pad = 5
            x1 = max(0, x - pad)
            y1 = max(0, y - pad)
            x2 = min(image.shape[1], x + cw + pad)
            y2 = min(image.shape[0], y + ch + pad)
            roi = image[y1:y2, x1:x2]

            if debug is not None:
                cv2.rectangle(debug, (x, y), (x + cw, y + ch), (0, 255, 0), 2)
                cv2.putText(debug, f'Cube a={best_area:.0f}', (x, y - 5),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)

            return True, roi

        return False, None

    def _read_qr(self, image):
        """Read QR code from image using pyzbar or OpenCV fallback."""
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if len(image.shape) == 3 else image

        if PYZBAR_AVAILABLE:
            decoded = pyzbar.decode(gray)
            if decoded:
                return decoded[0].data.decode('utf-8')

        try:
            data, bbox, _ = self.qr_detector.detectAndDecode(gray)
            if data:
                return data
        except cv2.error:
            pass

        return None


    def _draw_package_hud(self, debug, w, h, cube_found, qr_data):
        """Draw status panel for package handler."""
        pad = 6
        fs = 0.45
        lh = 18
        font = cv2.FONT_HERSHEY_SIMPLEX

        det_color = (0, 255, 0) if cube_found else (100, 100, 100)

        dest_map = {'A': 'Base Terr. 1', 'B': 'Base Terr. 2', 'C': 'Base Terr. 3',
                     'D': 'Plat. Susp. 1', 'E': 'Plat. Susp. 2'}

        lines = [
            ('Package Handler: Phase 4', (0, 255, 255)),
            (f'Cube: {"DETECTED" if cube_found else "SEARCHING..."}', det_color),
        ]
        if qr_data:
            lines.append((f'QR raw: {qr_data}', (255, 255, 0)))
        if self._destination:
            dest_name = dest_map.get(self._destination, '?')
            lines.append((f'Dest: {self._destination} -> {dest_name}', (0, 255, 0)))
            lines.append((f'Gripper: {"ON" if self.get_parameter("gripper_enabled").value else "OFF"}',
                          (200, 200, 200)))
        else:
            lines.append(('Dest: scanning...', (150, 150, 150)))

        box_w = 260
        box_h = len(lines) * lh + 2 * pad
        x0 = 4
        y0 = 4

        overlay = debug.copy()
        cv2.rectangle(overlay, (x0, y0), (x0 + box_w, y0 + box_h), (30, 30, 30), -1)
        cv2.rectangle(overlay, (x0, y0), (x0 + box_w, y0 + box_h), det_color, 1)
        cv2.addWeighted(overlay, 0.82, debug, 0.18, 0, debug)

        for i, (txt, color) in enumerate(lines):
            y = y0 + pad + (i + 1) * lh - 3
            cv2.putText(debug, txt, (x0 + pad, y), font, fs, color, 1)

    def _draw_cube_roi_inset(self, debug, roi, img_w):
        """Draw the cube ROI as inset in top-right corner."""
        max_dim = 100
        rh, rw = roi.shape[:2]
        if rh < 5 or rw < 5:
            return
        scale = min(max_dim / rw, max_dim / rh)
        inset_w = int(rw * scale)
        inset_h = int(rh * scale)
        resized = cv2.resize(roi, (inset_w, inset_h))
        x0 = img_w - inset_w - 8
        y0 = 8
        debug[y0:y0 + inset_h, x0:x0 + inset_w] = resized
        cv2.rectangle(debug, (x0 - 1, y0 - 1),
                      (x0 + inset_w, y0 + inset_h), (0, 255, 255), 1)
        cv2.putText(debug, 'Cube ROI', (x0, y0 + inset_h + 14),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 255), 1)


def main(args=None):
    rclpy.init(args=args)
    node = PackageHandlerNode()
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
