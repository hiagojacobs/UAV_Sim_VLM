"""
debug_overlay.py — Annotated debug image renderer.

Responsible for:
  - Rate-limiting debug image publication.
  - Rendering mission state, pose, VLM result and operator prompt on a frame.
  - Publishing the annotated image to /vlm/vlm/debug_image.

No MAVROS or mission logic — receives all data via a DebugContext dataclass.
"""

import time
from dataclasses import dataclass, field

import cv2
import numpy as np
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image

_FONT = cv2.FONT_HERSHEY_SIMPLEX
_LH   = 18    # line height (px)
_PAD  = 7     # inner padding (px)


@dataclass
class DebugContext:
    """All information needed to render one debug frame."""
    camera:            str          # "forward" | "down"
    mission_state:     str          # state machine name
    elapsed_sec:       float        # seconds since mission/race start
    pose_x:            float
    pose_y:            float
    pose_z:            float        # altitude
    drone_mode:        str
    is_armed:          bool
    battery_voltage:   float
    vlm_action:        str   = ""
    vlm_confidence:    float = 0.0
    vlm_reasoning:     str   = ""
    vlm_target_x:      int   = 0    # pixel coords of VLM target (0 = none)
    vlm_target_y:      int   = 0
    vlm_age:           float = 0.0  # seconds since last VLM result
    vlm_busy:          bool  = False
    user_prompt:       str   = ""
    prompt_ttl_rem:    float = 0.0  # seconds until prompt expires
    setpoint:          tuple = field(default_factory=lambda: (0.0, 0.0, 0.0))


class DebugOverlay:
    """Renders annotated debug frames at a configurable rate.

    Usage::

        overlay = DebugOverlay(node, rate_hz=2.0)

        # In a camera callback:
        if overlay.should_publish():
            ctx = DebugContext(...)
            overlay.render_and_publish(frame, ctx, header)
    """

    def __init__(self, node: Node, *, rate_hz: float = 2.0):
        self._node     = node
        self._interval = 1.0 / max(0.1, rate_hz)
        self._last_pub = 0.0
        self._bridge   = CvBridge()
        self._pub      = node.create_publisher(Image, "/vlm/vlm/debug_image", 1)

    # ------------------------------------------------------------------ API

    def should_publish(self) -> bool:
        return (time.monotonic() - self._last_pub) >= self._interval

    def render_and_publish(
        self,
        frame:  np.ndarray,
        ctx:    DebugContext,
        header = None,
    ) -> None:
        self._last_pub = time.monotonic()
        img = self._render(frame.copy(), ctx)
        try:
            msg = self._bridge.cv2_to_imgmsg(img, "bgr8")
            if header is not None:
                msg.header = header
            else:
                msg.header.stamp = self._node.get_clock().now().to_msg()
            self._pub.publish(msg)
        except Exception:
            pass

    # ---------------------------------------------------------------- Render

    def _render(self, img: np.ndarray, ctx: DebugContext) -> np.ndarray:
        h, w = img.shape[:2]

        # ---- Header bar ----
        header = (f"VLM  |  {ctx.mission_state}  |  "
                  f"{ctx.elapsed_sec:.0f}s  |  cam:{ctx.camera}")
        cv2.rectangle(img, (0, 0), (w, 26), (20, 20, 20), -1)
        cv2.putText(img, header, (6, 18), _FONT, 0.45, (0, 255, 255), 1)

        # ---- Status panel (top-left) ----
        mode_color = (0, 255, 0) if ctx.is_armed else (0, 0, 255)
        batt_color = self._batt_color(ctx.battery_voltage)
        sp = ctx.setpoint
        vlm_color  = (0, 200, 255) if ctx.vlm_busy else (100, 200, 100)

        lines = [
            (f"pos:  ({ctx.pose_x:.2f}, {ctx.pose_y:.2f}, {ctx.pose_z:.2f})",
             (200, 200, 200)),
            (f"sp:   ({sp[0]:.2f}, {sp[1]:.2f}, {sp[2]:.2f})",
             (180, 180, 0)),
            (f"mode: {ctx.drone_mode}  armed: {ctx.is_armed}",
             mode_color),
            (f"batt: {ctx.battery_voltage:.1f} V",
             batt_color),
            (f"vlm:  {ctx.vlm_action or '—'}  "
             f"conf:{ctx.vlm_confidence:.2f}  "
             f"age:{ctx.vlm_age:.1f}s"
             + (" [busy]" if ctx.vlm_busy else ""),
             vlm_color),
        ]
        if ctx.vlm_reasoning:
            lines.append((ctx.vlm_reasoning[:60], (160, 160, 160)))

        # Operator prompt
        if ctx.user_prompt:
            lines.append((f"[OP] {ctx.user_prompt[:55]}", (0, 165, 255)))
            lines.append((f"     expires in {ctx.prompt_ttl_rem:.0f}s",
                          (100, 130, 180)))

        box_w = max(350, w // 2)
        box_h = _PAD * 2 + _LH * len(lines) + 4
        overlay = img.copy()
        cv2.rectangle(overlay, (4, 30), (4 + box_w, 30 + box_h),
                      (20, 20, 20), -1)
        cv2.addWeighted(overlay, 0.72, img, 0.28, 0, img)

        for i, (txt, color) in enumerate(lines):
            y = 30 + _PAD + (i + 1) * _LH
            cv2.putText(img, txt, (10, y), _FONT, 0.38, color, 1)

        # ---- VLM target pixel marker ----
        if ctx.vlm_target_x > 0 and ctx.vlm_target_y > 0:
            tx, ty = int(ctx.vlm_target_x), int(ctx.vlm_target_y)
            if 0 <= tx < w and 0 <= ty < h:
                cv2.circle(img, (tx, ty), 16, (0, 255, 0), 2)
                cv2.circle(img, (tx, ty), 4,  (0, 255, 0), -1)
                cv2.putText(img, "VLM", (tx + 18, ty),
                            _FONT, 0.4, (0, 255, 0), 1)

        # ---- Image-centre crosshair ----
        cx, cy = w // 2, h // 2
        cv2.line(img, (cx - 20, cy), (cx + 20, cy), (0, 200, 0), 1)
        cv2.line(img, (cx, cy - 20), (cx, cy + 20), (0, 200, 0), 1)

        return img

    @staticmethod
    def _batt_color(voltage: float) -> tuple:
        if voltage < 1.0:
            return (120, 120, 120)
        if voltage < 14.0:
            return (0, 0, 255)
        if voltage < 14.5:
            return (0, 165, 255)
        return (0, 255, 0)
