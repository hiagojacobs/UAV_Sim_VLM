#!/usr/bin/python3
"""
Petrobras Robotics Challenge - Gas Display Reader Node (Phase 3)

Reads 7-segment-style digital displays on base platforms.
Display labels are 11cm x 11cm with two numeric values:
  - Upper: gas concentration percentage
  - Lower: ZERO adjustment value

Pipeline:
  1. Detect white rectangular display region in downward camera
  2. Perspective-correct the display ROI
  3. Split into upper (gas) and lower (zero) digit regions
  4. 7-segment digit recognition via contour template matching
  5. Parse numeric values and check conformity ranges
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy
from std_msgs.msg import String, Bool, Float32
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np
import time
from node_logger import NodeLogger

_log = NodeLogger("DisplayReader", "magenta")
log_info = _log.info
log_warn = _log.warn
log_error = _log.error

# 7-segment patterns: which segments are ON for each digit (0-9)
# Segments indexed: top(0), top-right(1), bot-right(2), bottom(3), bot-left(4), top-left(5), middle(6)
SEVEN_SEG = {
    0: (1, 1, 1, 1, 1, 1, 0),
    1: (0, 1, 1, 0, 0, 0, 0),
    2: (1, 1, 0, 1, 1, 0, 1),
    3: (1, 1, 1, 1, 0, 0, 1),
    4: (0, 1, 1, 0, 0, 1, 1),
    5: (1, 0, 1, 1, 0, 1, 1),
    6: (1, 0, 1, 1, 1, 1, 1),
    7: (1, 1, 1, 0, 0, 0, 0),
    8: (1, 1, 1, 1, 1, 1, 1),
    9: (1, 1, 1, 1, 0, 1, 1),
}


class DisplayReaderNode(Node):
    def __init__(self):
        super().__init__('display_reader')

        self.declare_parameter('camera_topic', '/camera/down/image_raw')
        self.declare_parameter('camera_qos_reliable', True)
        self.declare_parameter('display_min_area', 500)
        self.declare_parameter('digit_threshold', 127)
        self.declare_parameter('publish_debug_image', True)
        self.declare_parameter('detection_rate', 10.0)

        self.bridge = CvBridge()
        self._active = False
        self._reading_mode = 'gas'
        self._last_value = None
        self._gas_conformity = None
        self._zero_conformity = None
        self.publish_debug = self.get_parameter('publish_debug_image').value
        det_rate = self.get_parameter('detection_rate').value
        self._min_frame_interval = 1.0 / max(1.0, det_rate)
        self._last_frame_time = 0.0

        # Publishers
        self.gas_value_pub = self.create_publisher(Float32, '/petrobras/display/gas_value', 10)
        self.zero_value_pub = self.create_publisher(Float32, '/petrobras/display/zero_value', 10)
        self.detected_pub = self.create_publisher(Bool, '/petrobras/display/detected', 10)
        self.debug_pub = self.create_publisher(Image, '/petrobras/display/debug_image', 10)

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

        log_info(f'Display Reader ready. Camera: {cam_topic}')

    def _phase_callback(self, msg):
        cmd = msg.data.strip()
        if cmd == 'DISPLAY_READ:START':
            self._active = True
            self._reading_mode = 'gas'
            log_info('Display reading: GAS mode')
        elif cmd == 'DISPLAY_READ:ZERO':
            self._active = True
            self._reading_mode = 'zero'
            log_info('Display reading: ZERO mode')
        elif cmd.startswith('SIGNAL:'):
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
        display_roi = self._find_display(cv_image, debug)
        value = None

        if display_roi is not None:
            dm = Bool(); dm.data = True
            self.detected_pub.publish(dm)

            value = self._read_digits(display_roi, debug)
            if value is not None:
                self._last_value = value
                fm = Float32(); fm.data = float(value)
                if self._reading_mode == 'gas':
                    self.gas_value_pub.publish(fm)
                    log_info(f'Gas display value: {value}')
                else:
                    self.zero_value_pub.publish(fm)
                    log_info(f'Zero display value: {value}')
        else:
            dm = Bool(); dm.data = False
            self.detected_pub.publish(dm)

        if self.publish_debug and debug is not None:
            h_img, w_img = debug.shape[:2]
            self._draw_display_hud(debug, w_img, h_img, display_roi is not None, value)
            if display_roi is not None:
                self._draw_display_roi_inset(debug, display_roi, w_img)
            try:
                self.debug_pub.publish(self.bridge.cv2_to_imgmsg(debug, 'bgr8'))
            except Exception:
                pass

    def _find_display(self, image, debug):
        """Find the white rectangular display label in the image."""
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        _, thresh = cv2.threshold(gray, 200, 255, cv2.THRESH_BINARY)

        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
        thresh = cv2.morphologyEx(thresh, cv2.MORPH_CLOSE, kernel)

        contours, _ = cv2.findContours(thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        min_area = self.get_parameter('display_min_area').value

        best = None
        best_area = 0
        for c in contours:
            area = cv2.contourArea(c)
            if area < min_area:
                continue
            peri = cv2.arcLength(c, True)
            approx = cv2.approxPolyDP(c, 0.04 * peri, True)
            if len(approx) == 4 and area > best_area:
                best = approx
                best_area = area

        if best is None:
            return None

        pts = best.reshape(4, 2).astype(np.float32)
        # Order: top-left, top-right, bottom-right, bottom-left
        rect = self._order_points(pts)

        w_target = 200
        h_target = 200
        dst = np.array([
            [0, 0], [w_target - 1, 0],
            [w_target - 1, h_target - 1], [0, h_target - 1]
        ], dtype=np.float32)

        M = cv2.getPerspectiveTransform(rect, dst)
        warped = cv2.warpPerspective(image, M, (w_target, h_target))

        if debug is not None:
            cv2.drawContours(debug, [best], -1, (255, 0, 255), 2)

        return warped

    def _order_points(self, pts):
        """Order 4 points as: top-left, top-right, bottom-right, bottom-left."""
        s = pts.sum(axis=1)
        d = np.diff(pts, axis=1)
        tl = pts[np.argmin(s)]
        br = pts[np.argmax(s)]
        tr = pts[np.argmin(d)]
        bl = pts[np.argmax(d)]
        return np.array([tl, tr, br, bl], dtype=np.float32)

    def _read_digits(self, roi, debug):
        """Read numeric value from the perspective-corrected display ROI."""
        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        thresh_val = self.get_parameter('digit_threshold').value
        _, binary = cv2.threshold(gray, thresh_val, 255, cv2.THRESH_BINARY_INV)

        h, w = binary.shape

        if self._reading_mode == 'gas':
            digit_region = binary[10:h // 2 - 5, 10:w - 10]
        else:
            digit_region = binary[h // 2 + 5:h - 10, 10:w - 10]

        if digit_region.size == 0:
            return None

        digits = self._segment_and_recognize(digit_region)
        if not digits:
            return None

        try:
            value = float(''.join(str(d) for d in digits))
            return value
        except ValueError:
            return None

    def _segment_and_recognize(self, binary_region):
        """Segment individual digits and recognize using 7-segment matching."""
        contours, _ = cv2.findContours(binary_region, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        digit_rects = []
        for c in contours:
            x, y, cw, ch = cv2.boundingRect(c)
            if ch > binary_region.shape[0] * 0.3 and cw > 5:
                digit_rects.append((x, y, cw, ch))

        digit_rects.sort(key=lambda r: r[0])
        digits = []
        for (x, y, cw, ch) in digit_rects:
            digit_img = binary_region[y:y + ch, x:x + cw]
            d = self._recognize_digit(digit_img)
            if d is not None:
                digits.append(d)

        return digits

    def _recognize_digit(self, digit_img):
        """Recognize a single digit using 7-segment region sampling."""
        h, w = digit_img.shape
        if h < 10 or w < 5:
            return None

        # Sample 7 segment regions
        segments = [
            digit_img[0:h // 5, w // 4:3 * w // 4],           # top
            digit_img[h // 10:h // 2, 3 * w // 4:w],          # top-right
            digit_img[h // 2:9 * h // 10, 3 * w // 4:w],      # bot-right
            digit_img[4 * h // 5:h, w // 4:3 * w // 4],       # bottom
            digit_img[h // 2:9 * h // 10, 0:w // 4],           # bot-left
            digit_img[h // 10:h // 2, 0:w // 4],               # top-left
            digit_img[2 * h // 5:3 * h // 5, w // 4:3 * w // 4],  # middle
        ]

        on_threshold = 0.3
        seg_state = []
        for seg in segments:
            if seg.size == 0:
                seg_state.append(0)
                continue
            ratio = np.count_nonzero(seg) / seg.size
            seg_state.append(1 if ratio > on_threshold else 0)

        seg_tuple = tuple(seg_state)
        best_digit = None
        best_dist = 99
        for digit, pattern in SEVEN_SEG.items():
            dist = sum(a != b for a, b in zip(seg_tuple, pattern))
            if dist < best_dist:
                best_dist = dist
                best_digit = digit

        if best_dist <= 2:
            return best_digit
        return None


    def _draw_display_hud(self, debug, w, h, detected, value):
        """Draw status panel for display reader."""
        pad = 6
        fs = 0.45
        lh = 18
        font = cv2.FONT_HERSHEY_SIMPLEX

        det_color = (255, 0, 255) if detected else (100, 100, 100)
        mode_str = self._reading_mode.upper()
        status = 'DETECTED' if detected else 'SEARCHING...'

        lines = [
            (f'Display Reader: {mode_str}', (255, 0, 255)),
            (f'Status: {status}', det_color),
        ]
        if value is not None:
            lines.append((f'Value: {value:.0f}%', (0, 255, 0)))
            if self._reading_mode == 'gas':
                conf = 45 <= value <= 55
                self._gas_conformity = conf
                label = 'CONFORME' if conf else 'NAO CONFORME'
                color = (0, 255, 0) if conf else (0, 0, 255)
                lines.append((f'Gas: {label}', color))
            else:
                conf = -5 <= value <= 5
                self._zero_conformity = conf
                label = 'CONFORME' if conf else 'NAO CONFORME'
                color = (0, 255, 0) if conf else (0, 0, 255)
                lines.append((f'ZERO: {label}', color))
        elif self._last_value is not None:
            lines.append((f'Last: {self._last_value:.0f}%', (150, 150, 150)))

        box_w = 240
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

    def _draw_display_roi_inset(self, debug, roi, img_w):
        """Draw the perspective-corrected display ROI as inset in top-right."""
        inset_w = 120
        inset_h = 120
        resized = cv2.resize(roi, (inset_w, inset_h))
        x0 = img_w - inset_w - 8
        y0 = 8
        debug[y0:y0 + inset_h, x0:x0 + inset_w] = resized
        cv2.rectangle(debug, (x0 - 1, y0 - 1),
                      (x0 + inset_w, y0 + inset_h), (255, 0, 255), 1)
        cv2.putText(debug, 'Display ROI', (x0, y0 + inset_h + 14),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 0, 255), 1)


def main(args=None):
    rclpy.init(args=args)
    node = DisplayReaderNode()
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
