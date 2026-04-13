#!/usr/bin/env python3
"""
Offline test for line detection algorithm.
Generates synthetic images matching the VLM simulation:
  - Street: 2m wide, white/light gray
  - Dashed center line: 0.1m wide, 0.5m long, 0.5m gap, black
  - Dark ground on sides
  - Camera: 1280x960, FOV=1.74 rad, altitude ~0.9m
Then runs the morphological-closing + pure-pursuit detection pipeline
and saves annotated results.
"""

import cv2
import numpy as np
import math
import os
import sys

IMG_W, IMG_H = 1280, 960
FOV_RAD = 1.74
ALTITUDE = 0.9

STREET_W = 2.0       # meters
DASH_W = 0.1          # meters
DASH_L = 0.5          # meters
DASH_GAP = 0.5        # meters
EDGE_W = 0.04         # meters

GROUND_COLOR = 80
STREET_COLOR = 220
DASH_COLOR = 25
EDGE_COLOR = 100

GND_HALF_W = ALTITUDE * math.tan(FOV_RAD / 2)
GND_HALF_H = GND_HALF_W * IMG_H / IMG_W
PX_PER_M = IMG_W / (2 * GND_HALF_W)


def m_to_px_x(mx):
    return int(IMG_W / 2 + mx * PX_PER_M)

def m_to_px_y(my):
    return int(IMG_H / 2 - my * PX_PER_M)

def draw_street_h(img, cy_m, cx_m=0.0, length_m=6.0):
    """Draw a horizontal street segment (runs along X axis)."""
    half_w = STREET_W / 2
    x1 = m_to_px_x(cx_m - length_m / 2)
    x2 = m_to_px_x(cx_m + length_m / 2)
    y1 = m_to_px_y(cy_m + half_w)
    y2 = m_to_px_y(cy_m - half_w)
    cv2.rectangle(img, (x1, y1), (x2, y2), STREET_COLOR, -1)
    # Edges
    ey1t = m_to_px_y(cy_m + half_w + EDGE_W)
    ey1b = m_to_px_y(cy_m + half_w)
    cv2.rectangle(img, (x1, ey1t), (x2, ey1b), EDGE_COLOR, -1)
    ey2t = m_to_px_y(cy_m - half_w)
    ey2b = m_to_px_y(cy_m - half_w - EDGE_W)
    cv2.rectangle(img, (x1, ey2t), (x2, ey2b), EDGE_COLOR, -1)
    # Dashes along X
    dash_start = cx_m - length_m / 2 + 0.25
    mx = dash_start
    while mx + DASH_L <= cx_m + length_m / 2:
        dx1 = m_to_px_x(mx)
        dx2 = m_to_px_x(mx + DASH_L)
        dy1 = m_to_px_y(cy_m + DASH_W / 2)
        dy2 = m_to_px_y(cy_m - DASH_W / 2)
        cv2.rectangle(img, (dx1, dy1), (dx2, dy2), DASH_COLOR, -1)
        mx += DASH_L + DASH_GAP

def draw_street_v(img, cx_m, cy_m=0.0, length_m=6.0):
    """Draw a vertical street segment (runs along Y axis)."""
    half_w = STREET_W / 2
    x1 = m_to_px_x(cx_m - half_w)
    x2 = m_to_px_x(cx_m + half_w)
    y1 = m_to_px_y(cy_m + length_m / 2)
    y2 = m_to_px_y(cy_m - length_m / 2)
    cv2.rectangle(img, (x1, y1), (x2, y2), STREET_COLOR, -1)
    # Edges
    ex1l = m_to_px_x(cx_m - half_w - EDGE_W)
    ex1r = m_to_px_x(cx_m - half_w)
    cv2.rectangle(img, (ex1l, y1), (ex1r, y2), EDGE_COLOR, -1)
    ex2l = m_to_px_x(cx_m + half_w)
    ex2r = m_to_px_x(cx_m + half_w + EDGE_W)
    cv2.rectangle(img, (ex2l, y1), (ex2r, y2), EDGE_COLOR, -1)
    # Dashes along Y
    dash_start = cy_m - length_m / 2 + 0.25
    my = dash_start
    while my + DASH_L <= cy_m + length_m / 2:
        dy1 = m_to_px_y(my + DASH_L)
        dy2 = m_to_px_y(my)
        dx1 = m_to_px_x(cx_m - DASH_W / 2)
        dx2 = m_to_px_x(cx_m + DASH_W / 2)
        cv2.rectangle(img, (dx1, dy1), (dx2, dy2), DASH_COLOR, -1)
        my += DASH_L + DASH_GAP


def generate_straight_street():
    """Camera centered over a straight street, drone slightly off-center."""
    img = np.full((IMG_H, IMG_W), GROUND_COLOR, dtype=np.uint8)
    draw_street_v(img, cx_m=0.15, cy_m=0.0, length_m=4.0)
    return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)


def generate_crossroad():
    """Camera centered over a crossroad intersection.
    The drone approaches from below (south), so the vertical street
    has dashes visible and the horizontal street crosses."""
    img = np.full((IMG_H, IMG_W), GROUND_COLOR, dtype=np.uint8)
    # Vertical street (the one we're following) - shift down so dashes enter ROI
    draw_street_v(img, cx_m=0.0, cy_m=-0.5, length_m=5.0)
    # Horizontal street (crosses at y=0)
    draw_street_h(img, cy_m=0.0, cx_m=0.0, length_m=4.0)
    return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)


def add_shadow(img, cx_frac=0.5, cy_frac=0.5, r_frac=0.15, intensity=0.45):
    """Simulate drone body shadow as a dark ellipse with realistic intensity."""
    h, w = img.shape[:2]
    cx = int(w * cx_frac)
    cy = int(h * cy_frac)
    rx = int(w * r_frac)
    ry = int(h * r_frac * 0.7)
    shadow_mask = np.zeros((h, w), dtype=np.float32)
    cv2.ellipse(shadow_mask, (cx, cy), (rx, ry), 0, 0, 360, 1.0, -1)
    shadow_mask = cv2.GaussianBlur(shadow_mask, (31, 31), 10)
    result = img.astype(np.float32)
    for c in range(3):
        result[:, :, c] *= (1.0 - shadow_mask * intensity)
    return np.clip(result, 0, 255).astype(np.uint8)


def add_propeller_shadows(img, cx_frac=0.5, cy_frac=0.5):
    """Simulate X500 propeller blade shadows (4 rotors in X config).
    Each rotor casts 2 thin blade shadows from its position.
    At 0.9m altitude, the shadows are spread and blurred."""
    h, w = img.shape[:2]
    cx = int(w * cx_frac)
    cy = int(h * cy_frac)
    arm_len_px = int(0.25 * PX_PER_M)
    blade_len_px = int(0.13 * PX_PER_M)

    arm_angles = [45, 135, 225, 315]
    overlay = img.copy()

    for arm_deg in arm_angles:
        arm_rad = math.radians(arm_deg)
        motor_x = cx + int(arm_len_px * math.cos(arm_rad))
        motor_y = cy + int(arm_len_px * math.sin(arm_rad))

        for blade_offset in [25, 115]:
            b_rad = math.radians(arm_deg + blade_offset)
            bx1 = motor_x - int(blade_len_px * math.cos(b_rad))
            by1 = motor_y - int(blade_len_px * math.sin(b_rad))
            bx2 = motor_x + int(blade_len_px * math.cos(b_rad))
            by2 = motor_y + int(blade_len_px * math.sin(b_rad))
            cv2.line(overlay, (bx1, by1), (bx2, by2), (30, 30, 30), 3)

    overlay = cv2.GaussianBlur(overlay, (5, 5), 1)
    return cv2.addWeighted(img, 0.6, overlay, 0.4, 0)


def run_detection(cv_image, params):
    """Run the morphological-closing + pure-pursuit detection pipeline."""
    h, w = cv_image.shape[:2]
    roi_top_frac = params.get('roi_top_frac', 0.6)
    roi_top = int(h * roi_top_frac)
    roi = cv_image[roi_top:h, :]
    roi_h = h - roi_top

    gray_raw = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
    gray = gray_raw.copy()

    blur_k = params.get('blur_kernel', 5)
    if blur_k >= 1:
        k = blur_k if blur_k % 2 == 1 else blur_k + 1
        gray = cv2.GaussianBlur(gray, (k, k), 0)

    black_thresh = params.get('black_threshold', 90)
    _, binary = cv2.threshold(gray, black_thresh, 255, cv2.THRESH_BINARY_INV)

    # Small square closing (noise)
    morph_k = params.get('morph_closing', 3)
    if morph_k >= 1:
        ks = morph_k if morph_k % 2 == 1 else morph_k + 1
        binary = cv2.morphologyEx(binary, cv2.MORPH_CLOSE, np.ones((ks, ks), np.uint8))

    # Tall vertical closing to bridge dashes
    dash_h = params.get('dash_close_h', 40)
    dash_w = params.get('dash_close_w', 3)
    if dash_h > 1:
        kh = dash_h if dash_h % 2 == 1 else dash_h + 1
        kw = dash_w if dash_w % 2 == 1 else dash_w + 1
        dash_kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (kw, kh))
        binary_closed = cv2.morphologyEx(binary, cv2.MORPH_CLOSE, dash_kernel)
    else:
        binary_closed = binary.copy()

    # Per-row scanning on closed binary
    band_frac = params.get('nav_band_frac', 0.60)
    band_half = int(w * band_frac / 2)
    img_cx = w // 2
    x_min = max(0, img_cx - band_half)
    x_max = min(w, img_cx + band_half)
    min_width = params.get('min_width', 3)
    max_width = params.get('max_width', 80)
    shadow_max = params.get('shadow_max_gray', 60)
    min_contrast = params.get('min_contrast', 50)

    row_centers = []
    for y in range(roi_h - 1, int(roi_h * 0.3), -4):
        row = binary_closed[y, x_min:x_max]
        black_idx = np.where(row > 0)[0]
        if len(black_idx) < 3:
            continue
        gaps = np.diff(black_idx)
        split_at = np.where(gaps > 3)[0]
        runs = []
        start = 0
        for sp in split_at:
            left = int(black_idx[start]) + x_min
            right = int(black_idx[sp]) + x_min
            runs.append((left, right))
            start = sp + 1
        runs.append((int(black_idx[start]) + x_min, int(black_idx[-1]) + x_min))

        best_run = None
        best_dist = float('inf')
        for left_b, right_b in runs:
            sw = right_b - left_b
            if sw < min_width or sw > max_width:
                continue
            run_mean = float(np.mean(gray_raw[y, left_b:right_b + 1]))
            if run_mean > shadow_max:
                continue
            margin = max(10, sw)
            l_start = max(0, left_b - margin)
            r_end = min(w, right_b + 1 + margin)
            left_strip = gray_raw[y, l_start:left_b]
            right_strip = gray_raw[y, right_b + 1:r_end]
            surround_samples = []
            if len(left_strip) > 2:
                surround_samples.append(float(np.mean(left_strip)))
            if len(right_strip) > 2:
                surround_samples.append(float(np.mean(right_strip)))
            if surround_samples:
                surround_mean = sum(surround_samples) / len(surround_samples)
                if surround_mean - run_mean < min_contrast:
                    continue
            rc = (left_b + right_b) * 0.5
            dist = abs(rc - img_cx)
            if dist < best_dist:
                best_dist = dist
                best_run = (left_b, right_b)

        if best_run is not None:
            left_b, right_b = best_run
            cx = (float(left_b) + float(right_b)) * 0.5
            row_centers.append((cx, y))

    # fitLine + pure pursuit
    line_detected = len(row_centers) >= 8
    line_offset = 0.0
    line_angle = 0.0
    target_x = None
    target_y = None
    fit_params = None

    if line_detected:
        pts = np.array(row_centers, dtype=np.float32)
        vx_f, vy_f, x0_f, y0_f = cv2.fitLine(pts, cv2.DIST_L2, 0, 0.01, 0.01)
        vx_f = float(vx_f[0]); vy_f = float(vy_f[0])
        x0_f = float(x0_f[0]); y0_f = float(y0_f[0])
        if vy_f > 0:
            vx_f, vy_f = -vx_f, -vy_f
        fit_params = (vx_f, vy_f, x0_f, y0_f)

        line_angle = math.atan2(vx_f, -vy_f)
        line_angle = max(-0.5, min(0.5, line_angle))

        lookahead_frac = params.get('lookahead_fraction', 0.35)
        la_y = roi_h * lookahead_frac
        if abs(vy_f) > 1e-6:
            t_param = (la_y - y0_f) / vy_f
        else:
            t_param = 0.0
        target_x = x0_f + vx_f * t_param
        target_x = max(0.0, min(float(w), target_x))
        target_y = la_y
        line_offset = (target_x - (w / 2.0)) / (w / 2.0) if w > 0 else 0.0

    return {
        'detected': line_detected,
        'offset': line_offset,
        'angle': line_angle,
        'row_centers': row_centers,
        'binary': binary,
        'binary_closed': binary_closed,
        'roi_top': roi_top,
        'roi_h': roi_h,
        'target_x': target_x,
        'target_y': target_y,
        'fit_params': fit_params,
    }


def draw_results(img, result, label=""):
    """Draw detection results on a copy of the image."""
    out = img.copy()
    h, w = out.shape[:2]
    roi_top = result['roi_top']
    roi_h = result['roi_h']
    img_cx = w // 2

    # Binary overlay
    bin_closed = result['binary_closed']
    mask = np.zeros((roi_h, w, 3), dtype=np.uint8)
    mask[bin_closed > 0] = (0, 0, 180)
    out[roi_top:h, :] = cv2.addWeighted(out[roi_top:h, :], 0.8, mask, 0.2, 0)

    # ROI line
    cv2.line(out, (0, roi_top), (w, roi_top), (100, 100, 100), 1)

    # Row center points
    for (cx, y) in result['row_centers']:
        cv2.circle(out, (int(cx), y + roi_top), 2, (0, 255, 0), -1)

    # Fitted line
    if result['fit_params'] is not None:
        vx, vy, x0, y0 = result['fit_params']
        if abs(vy) > 1e-6:
            t_top = (0 - y0) / vy
            t_bot = (roi_h - y0) / vy
            lx1 = int(x0 + vx * t_top)
            lx2 = int(x0 + vx * t_bot)
            cv2.line(out, (lx1, roi_top), (lx2, h), (255, 0, 255), 2)

    # Target point
    if result['target_x'] is not None:
        tgt_x = int(result['target_x'])
        tgt_y = int(result['target_y']) + roi_top
        cv2.circle(out, (tgt_x, tgt_y), 8, (0, 255, 255), 2)
        cv2.arrowedLine(out, (img_cx, tgt_y), (tgt_x, tgt_y),
                       (0, 255, 255), 2, tipLength=0.2)

    # Center vertical
    cv2.line(out, (img_cx, 0), (img_cx, h), (255, 255, 255), 1)

    # Status text
    det_str = "DETECTED" if result['detected'] else "NOT DETECTED"
    color = (0, 255, 0) if result['detected'] else (0, 0, 255)
    cv2.putText(out, f'{label} | {det_str} | off={result["offset"]:+.3f} | '
                f'ang={result["angle"]:+.3f} | pts={len(result["row_centers"])}',
               (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)

    return out


def main():
    out_dir = os.path.join(os.path.dirname(__file__), '..', 'test_output')
    os.makedirs(out_dir, exist_ok=True)

    params = {
        'roi_top_frac': 0.6,
        'blur_kernel': 5,
        'black_threshold': 90,
        'morph_closing': 3,
        'dash_close_h': 40,
        'dash_close_w': 3,
        'lookahead_fraction': 0.35,
        'nav_band_frac': 0.60,
        'min_width': 3,
        'max_width': 80,
        'shadow_max_gray': 60,
        'min_contrast': 50,
    }

    print("=" * 60)
    print("VLM Line Detection Test - Morphological Closing + Pure Pursuit")
    print("=" * 60)

    # Test 1: Normal street
    print("\n--- Test 1: Straight Street (drone slightly off center) ---")
    img_street = generate_straight_street()
    cv2.imwrite(os.path.join(out_dir, '01_street_input.png'), img_street)
    r1 = run_detection(img_street, params)
    print(f"  Detected: {r1['detected']}, Points: {len(r1['row_centers'])}")
    print(f"  Offset: {r1['offset']:+.4f}, Angle: {r1['angle']:+.4f}")
    out1 = draw_results(img_street, r1, "STREET")
    cv2.imwrite(os.path.join(out_dir, '01_street_result.png'), out1)
    cv2.imwrite(os.path.join(out_dir, '01_street_binary.png'), r1['binary'])
    cv2.imwrite(os.path.join(out_dir, '01_street_closed.png'), r1['binary_closed'])

    # Test 2: Crossroad
    print("\n--- Test 2: Crossroad Intersection ---")
    img_cross = generate_crossroad()
    cv2.imwrite(os.path.join(out_dir, '02_crossroad_input.png'), img_cross)
    r2 = run_detection(img_cross, params)
    print(f"  Detected: {r2['detected']}, Points: {len(r2['row_centers'])}")
    print(f"  Offset: {r2['offset']:+.4f}, Angle: {r2['angle']:+.4f}")
    out2 = draw_results(img_cross, r2, "CROSSROAD")
    cv2.imwrite(os.path.join(out_dir, '02_crossroad_result.png'), out2)
    cv2.imwrite(os.path.join(out_dir, '02_crossroad_binary.png'), r2['binary'])
    cv2.imwrite(os.path.join(out_dir, '02_crossroad_closed.png'), r2['binary_closed'])

    # Test 3: Street with strong drone body shadow
    print("\n--- Test 3: Street with Strong Drone Shadow ---")
    img_shadow = add_shadow(img_street, cx_frac=0.52, cy_frac=0.55, r_frac=0.15, intensity=0.55)
    cv2.imwrite(os.path.join(out_dir, '03_shadow_input.png'), img_shadow)
    r3 = run_detection(img_shadow, params)
    print(f"  Detected: {r3['detected']}, Points: {len(r3['row_centers'])}")
    print(f"  Offset: {r3['offset']:+.4f}, Angle: {r3['angle']:+.4f}")
    out3 = draw_results(img_shadow, r3, "BODY SHADOW")
    cv2.imwrite(os.path.join(out_dir, '03_shadow_result.png'), out3)
    cv2.imwrite(os.path.join(out_dir, '03_shadow_binary.png'), r3['binary'])
    cv2.imwrite(os.path.join(out_dir, '03_shadow_closed.png'), r3['binary_closed'])

    # Test 3b: Shadow directly on the dashed line
    print("\n--- Test 3b: Shadow centered ON the dashed line ---")
    img_street_centered = generate_straight_street()
    img_shadow_on = add_shadow(img_street_centered, cx_frac=0.47, cy_frac=0.65, r_frac=0.14, intensity=0.5)
    cv2.imwrite(os.path.join(out_dir, '03b_shadow_on_line_input.png'), img_shadow_on)
    r3b = run_detection(img_shadow_on, params)
    print(f"  Detected: {r3b['detected']}, Points: {len(r3b['row_centers'])}")
    print(f"  Offset: {r3b['offset']:+.4f}, Angle: {r3b['angle']:+.4f}")
    out3b = draw_results(img_shadow_on, r3b, "SHADOW ON LINE")
    cv2.imwrite(os.path.join(out_dir, '03b_shadow_on_line_result.png'), out3b)

    # Test 3c: Street with propeller shadows
    print("\n--- Test 3c: Street with Propeller Shadows ---")
    img_prop = add_propeller_shadows(img_street, cx_frac=0.50, cy_frac=0.52)
    cv2.imwrite(os.path.join(out_dir, '03c_propeller_input.png'), img_prop)
    r3c = run_detection(img_prop, params)
    print(f"  Detected: {r3c['detected']}, Points: {len(r3c['row_centers'])}")
    print(f"  Offset: {r3c['offset']:+.4f}, Angle: {r3c['angle']:+.4f}")
    out3c = draw_results(img_prop, r3c, "PROPELLERS")
    cv2.imwrite(os.path.join(out_dir, '03c_propeller_result.png'), out3c)

    # Test 3d: Body shadow + propeller shadows combined
    print("\n--- Test 3d: Body Shadow + Propeller Shadows ---")
    img_combined = add_shadow(img_street, cx_frac=0.50, cy_frac=0.55, r_frac=0.13, intensity=0.5)
    img_combined = add_propeller_shadows(img_combined, cx_frac=0.50, cy_frac=0.52)
    cv2.imwrite(os.path.join(out_dir, '03d_combined_input.png'), img_combined)
    r3d = run_detection(img_combined, params)
    print(f"  Detected: {r3d['detected']}, Points: {len(r3d['row_centers'])}")
    print(f"  Offset: {r3d['offset']:+.4f}, Angle: {r3d['angle']:+.4f}")
    out3d = draw_results(img_combined, r3d, "BODY+PROPELLERS")
    cv2.imwrite(os.path.join(out_dir, '03d_combined_result.png'), out3d)

    # Test 4: Street - drone further off center
    print("\n--- Test 4: Street - drone far off center ---")
    img_off = np.full((IMG_H, IMG_W), GROUND_COLOR, dtype=np.uint8)
    draw_street_v(img_off, cx_m=0.5, cy_m=0.0, length_m=4.0)
    img_off = cv2.cvtColor(img_off, cv2.COLOR_GRAY2BGR)
    cv2.imwrite(os.path.join(out_dir, '04_offcenter_input.png'), img_off)
    r4 = run_detection(img_off, params)
    print(f"  Detected: {r4['detected']}, Points: {len(r4['row_centers'])}")
    print(f"  Offset: {r4['offset']:+.4f}, Angle: {r4['angle']:+.4f}")
    out4 = draw_results(img_off, r4, "OFF-CENTER")
    cv2.imwrite(os.path.join(out_dir, '04_offcenter_result.png'), out4)

    # Test 5: No dash visible (between dashes - should fail or persist)
    print("\n--- Test 5: Gap between dashes (no dash visible) ---")
    img_gap = np.full((IMG_H, IMG_W), GROUND_COLOR, dtype=np.uint8)
    # Street visible but dashes are outside the view
    half_w = STREET_W / 2
    x1 = m_to_px_x(-half_w + 0.15)
    x2 = m_to_px_x(half_w + 0.15)
    img_gap[:, x1:x2] = STREET_COLOR
    img_gap = cv2.cvtColor(img_gap, cv2.COLOR_GRAY2BGR)
    cv2.imwrite(os.path.join(out_dir, '05_nodash_input.png'), img_gap)
    r5 = run_detection(img_gap, params)
    print(f"  Detected: {r5['detected']}, Points: {len(r5['row_centers'])}")
    print(f"  Offset: {r5['offset']:+.4f}, Angle: {r5['angle']:+.4f}")
    out5 = draw_results(img_gap, r5, "NO-DASH (street only)")
    cv2.imwrite(os.path.join(out_dir, '05_nodash_result.png'), out5)

    # Test 6: Approaching crossroad (dashes visible before intersection)
    print("\n--- Test 6: Approaching crossroad (dashes before intersection) ---")
    img_approach = np.full((IMG_H, IMG_W), GROUND_COLOR, dtype=np.uint8)
    draw_street_v(img_approach, cx_m=0.1, cy_m=-1.5, length_m=5.0)
    draw_street_h(img_approach, cy_m=0.5, cx_m=0.0, length_m=4.0)
    img_approach = cv2.cvtColor(img_approach, cv2.COLOR_GRAY2BGR)
    cv2.imwrite(os.path.join(out_dir, '06_approach_input.png'), img_approach)
    r6 = run_detection(img_approach, params)
    print(f"  Detected: {r6['detected']}, Points: {len(r6['row_centers'])}")
    print(f"  Offset: {r6['offset']:+.4f}, Angle: {r6['angle']:+.4f}")
    out6 = draw_results(img_approach, r6, "APPROACH CROSSROAD")
    cv2.imwrite(os.path.join(out_dir, '06_approach_result.png'), out6)
    cv2.imwrite(os.path.join(out_dir, '06_approach_closed.png'), r6['binary_closed'])

    # Test 7: Angled street (drone rotated ~10 degrees)
    print("\n--- Test 7: Street at angle (simulating drone yaw drift) ---")
    img_angled = np.full((IMG_H, IMG_W), GROUND_COLOR, dtype=np.uint8)
    draw_street_v(img_angled, cx_m=0.0, cy_m=0.0, length_m=5.0)
    img_angled = cv2.cvtColor(img_angled, cv2.COLOR_GRAY2BGR)
    M = cv2.getRotationMatrix2D((IMG_W // 2, IMG_H // 2), 10, 1.0)
    img_angled = cv2.warpAffine(img_angled, M, (IMG_W, IMG_H),
                                borderValue=(GROUND_COLOR, GROUND_COLOR, GROUND_COLOR))
    cv2.imwrite(os.path.join(out_dir, '07_angled_input.png'), img_angled)
    r7 = run_detection(img_angled, params)
    print(f"  Detected: {r7['detected']}, Points: {len(r7['row_centers'])}")
    print(f"  Offset: {r7['offset']:+.4f}, Angle: {r7['angle']:+.4f}")
    out7 = draw_results(img_angled, r7, "ANGLED 10deg")
    cv2.imwrite(os.path.join(out_dir, '07_angled_result.png'), out7)
    cv2.imwrite(os.path.join(out_dir, '07_angled_closed.png'), r7['binary_closed'])

    print(f"\n✓ Results saved to: {os.path.abspath(out_dir)}")
    print("  Files: 01-07 _input.png, _result.png, _binary.png, _closed.png")


if __name__ == '__main__':
    main()
