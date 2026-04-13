"""
dual_cam.py — Dual-camera frame composer for the VLM Strategist mode.

Combines forward and down-facing camera frames side-by-side into a single
image so a single VLM call can reason about both views simultaneously.

The output image layout:

  ┌──────────────────┬────┬──────────────┐
  │  FORWARD camera  │    │  DOWN camera │
  │  (what's ahead)  │    │  (below pad) │
  └──────────────────┴────┴──────────────┘
                      4px separator
"""

import cv2
import numpy as np

_LABEL_FONT  = cv2.FONT_HERSHEY_SIMPLEX
_LABEL_SCALE = 0.55
_LABEL_THICK = 2
_FWD_COLOUR  = (0, 255, 255)   # cyan  — forward
_DWN_COLOUR  = (0, 255, 0)     # green — down
_SEP_COLOUR  = (80, 80, 80)    # dark grey separator
_SEP_W       = 4               # separator width in pixels
_PANEL_H     = 240             # fixed panel height after resize


def compose_dual_frame(
    forward: np.ndarray,
    down: np.ndarray,
    *,
    max_total_width: int = 1280,
) -> np.ndarray:
    """Combine forward and down frames side-by-side with text labels.

    Both panels are scaled to ``_PANEL_H`` rows.  The composed image is
    further down-scaled if its total width exceeds ``max_total_width``.

    Args:
        forward:         BGR uint8 frame from the forward-facing camera.
        down:            BGR uint8 frame from the down-facing camera.
        max_total_width: Maximum pixel width of the composed output.

    Returns:
        uint8 BGR ndarray ready for JPEG encoding by ``encode_image()``.
    """
    fwd = _resize_to_height(forward, _PANEL_H)
    dwn = _resize_to_height(down,    _PANEL_H)

    _put_label(fwd, "FORWARD", _FWD_COLOUR)
    _put_label(dwn, "DOWN",    _DWN_COLOUR)

    sep = np.full((_PANEL_H, _SEP_W, 3), _SEP_COLOUR, dtype=np.uint8)
    composed = np.hstack([fwd, sep, dwn])

    if composed.shape[1] > max_total_width:
        scale = max_total_width / composed.shape[1]
        new_w = max(1, int(composed.shape[1] * scale))
        new_h = max(1, int(composed.shape[0] * scale))
        composed = cv2.resize(composed, (new_w, new_h),
                              interpolation=cv2.INTER_AREA)

    return composed


# ---------------------------------------------------------------------------
# Internal helpers
# ---------------------------------------------------------------------------

def _resize_to_height(img: np.ndarray, target_h: int) -> np.ndarray:
    h, w = img.shape[:2]
    if h == 0 or w == 0:
        return np.zeros((target_h, target_h, 3), dtype=np.uint8)
    new_w = max(1, int(w * target_h / h))
    return cv2.resize(img, (new_w, target_h), interpolation=cv2.INTER_AREA)


def _put_label(img: np.ndarray, text: str, colour: tuple) -> None:
    cv2.putText(img, text, (6, 22), _LABEL_FONT, _LABEL_SCALE,
                (0, 0, 0), _LABEL_THICK + 2, cv2.LINE_AA)
    cv2.putText(img, text, (6, 22), _LABEL_FONT, _LABEL_SCALE,
                colour, _LABEL_THICK, cv2.LINE_AA)


# ---------------------------------------------------------------------------
# ROI cropping helpers — smaller images → faster VLM inference
# ---------------------------------------------------------------------------

def crop_gate_roi(
    frame: np.ndarray,
    center_x_norm: float,
    center_y_norm: float,
    gate_area: float,
    *,
    margin: float = 1.5,
    min_size: int = 160,
) -> np.ndarray:
    """Crop around the gate location detected by CV.

    Args:
        frame:         Full BGR frame (forward camera).
        center_x_norm: Gate centre X in normalised coords (-0.5 … +0.5).
        center_y_norm: Gate centre Y in normalised coords (-0.5 … +0.5).
        gate_area:     Gate bounding-box area in pixels².
        margin:        Multiplier applied to the estimated gate side length.
        min_size:      Minimum crop side in pixels.

    Returns:
        Cropped BGR frame centred on the gate.
    """
    h, w = frame.shape[:2]
    cx = int((center_x_norm + 0.5) * w)
    cy = int((center_y_norm + 0.5) * h)

    side = max(min_size, int(gate_area ** 0.5 * margin))
    half = side // 2

    x1 = max(0, cx - half)
    y1 = max(0, cy - half)
    x2 = min(w, cx + half)
    y2 = min(h, cy + half)

    if x2 - x1 < min_size:
        x1 = max(0, (cx - min_size // 2))
        x2 = min(w, x1 + min_size)
    if y2 - y1 < min_size:
        y1 = max(0, (cy - min_size // 2))
        y2 = min(h, y1 + min_size)

    return frame[y1:y2, x1:x2].copy()


def crop_bottom_half(frame: np.ndarray) -> np.ndarray:
    """Return the bottom half of a frame (line recovery: line is near drone)."""
    h = frame.shape[0]
    return frame[h // 2:, :].copy()
