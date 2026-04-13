#!/usr/bin/env python3
"""
VLM Air - QR Code Generator for Navigation
Generates QR codes with navigation data for each crossroad in the arena.
Option A: Aligned with mission defaults (landing_pad -10.5,-6; delivery_marker_t1 6,10.5).

QR Format: "DIR_T1,DIR_T2,DIR_T3,DIR_T4,TARGET"
- DIR_T1-4: N/E/S/W direction to reach each target
- TARGET: 0 if not a target, 1-4 if at that target position

Arena Layout (mission defaults):
    H (T4) at (-10.5, -6)     T1 (Delivery) at (6, 10.5)
    T2 (Tower) at (9, 6)      T3 (Building) at (9, -6)

    NW -------- N -------- NE -------- (N) -------- T1
    |           |           |                       
    W -------- C -------- E                        
    |           |           |                       
    SW -------- S -------- SE (T3: Building)       
    |
    H (T4)
"""

import os
import sys

try:
    import qrcode
    from PIL import Image
    HAS_QRCODE = True
except ImportError:
    HAS_QRCODE = False
    print("Warning: qrcode and pillow not installed.")
    print("Install with: pip install qrcode[pil] pillow")

# Arena configuration (Option A: mission defaults H=-10.5,-6; T1=6,10.5)
# Grid positions + T1 at delivery point (6, 10.5)
CROSSROADS = {
    'SW': {'pos': (-6, -6), 'target': 0},
    'S':  {'pos': (0, -6),  'target': 0},
    'SE': {'pos': (6, -6),  'target': 0},   # Crossroad SE (building is east at (9,-6))
    'W':  {'pos': (-6, 0),  'target': 0},
    'C':  {'pos': (0, 0),   'target': 0},
    'E':  {'pos': (6, 0),   'target': 0},
    'NW': {'pos': (-6, 6),  'target': 0},
    'N':  {'pos': (0, 6),   'target': 0},
    'NE': {'pos': (6, 6),   'target': 0},   # From NE go N to T1, E to T2
    'T1': {'pos': (6, 9.0), 'target': 1},   # Target 1: QR on approach path, 1.5m south of delivery marker at (6, 10.5)
    'T2': {'pos': (8, 6),   'target': 2},   # Target 2: QR on approach path, 1m west of tower at (9, 6)
    'T3': {'pos': (8, -6),  'target': 3},   # Target 3: QR on approach path, 1m west of building at (9, -6)
    'T4': {'pos': (-9.5, -6), 'target': 4}, # Target 4: QR on approach path to landing pad at (-10.5, -6)
}

# Navigation: first step direction to reach each target (N/E/S/W)
NAVIGATION = {
    # Row Y=6
    'NW': {1: 'E', 2: 'E', 3: 'S', 4: 'S'},
    'N':  {1: 'E', 2: 'E', 3: 'S', 4: 'W'},
    'NE': {1: 'N', 2: 'E', 3: 'S', 4: 'W'},   # T1 North to (6,10.5); T2 East to (9,6)
    # Row Y=0
    'W':  {1: 'E', 2: 'N', 3: 'E', 4: 'W'},
    'C':  {1: 'N', 2: 'E', 3: 'S', 4: 'W'},
    'E':  {1: 'N', 2: 'N', 3: 'S', 4: 'W'},
    # Row Y=-6
    'SW': {1: 'E', 2: 'N', 3: 'E', 4: 'W'},
    'S':  {1: 'N', 2: 'N', 3: 'E', 4: 'W'},
    'SE': {1: 'N', 2: 'N', 3: 'E', 4: 'W'},   # T3 east (building at 9,-6); T1 North; T4 West to H
    # T1 at (6, 10.5): after delivery, directions to T2/T3/T4
    'T1': {1: 'N', 2: 'S', 3: 'S', 4: 'S'},
    # T2 at (9, 6): after tower inspection, go W back to grid
    'T2': {1: 'W', 2: 'W', 3: 'W', 4: 'W'},
    # T3 at (9, -6): after building inspection, go W back to grid
    'T3': {1: 'W', 2: 'W', 3: 'W', 4: 'W'},
    # T4 at (-9.5, -6): near landing pad, go E back to grid
    'T4': {1: 'E', 2: 'E', 3: 'E', 4: 'E'},
}


def get_qr_data(crossroad_name: str) -> str:
    """Generate QR data string for a crossroad."""
    nav = NAVIGATION[crossroad_name]
    crossroad = CROSSROADS[crossroad_name]
    
    # Format: "DIR_T1,DIR_T2,DIR_T3,DIR_T4,TARGET"
    data = f"{nav[1]},{nav[2]},{nav[3]},{nav[4]},{crossroad['target']}"
    return data


def generate_qr_image(data: str, filename: str, size: int = 400):
    """Generate QR code image in RGB mode for Gazebo PBR texture compatibility."""
    if not HAS_QRCODE:
        print(f"  Skipped: {filename} (qrcode library not available)")
        return False
    
    qr = qrcode.QRCode(
        version=1,
        error_correction=qrcode.constants.ERROR_CORRECT_H,
        box_size=10,
        border=2,
    )
    qr.add_data(data)
    qr.make(fit=True)
    
    img = qr.make_image(fill_color="black", back_color="white")
    img = img.convert('RGB')
    img = img.resize((size, size), Image.Resampling.NEAREST)
    img.save(filename)
    return True


def generate_all_qr_codes(output_dir: str):
    """Generate QR codes for all crossroads."""
    os.makedirs(output_dir, exist_ok=True)
    
    print("=" * 50)
    print("VLM Air - QR Code Generator")
    print("=" * 50)
    print()
    
    # Generate QR for each crossroad
    for name, crossroad in CROSSROADS.items():
        data = get_qr_data(name)
        filename = os.path.join(output_dir, f"qr_{name.lower()}.png")
        
        print(f"Crossroad {name}:")
        print(f"  Position: {crossroad['pos']}")
        print(f"  Target: {crossroad['target']}")
        print(f"  QR Data: {data}")
        
        if generate_qr_image(data, filename):
            print(f"  Saved: {filename}")
        print()
    
    # Generate navigation reference
    print("Navigation Reference:")
    print("-" * 40)
    for name in CROSSROADS:
        data = get_qr_data(name)
        target = CROSSROADS[name]['target']
        target_str = f" [TARGET {target}]" if target > 0 else ""
        print(f"  {name}: \"{data}\"{target_str}")
    
    print()
    print("QR Data Format: DIR_T1,DIR_T2,DIR_T3,DIR_T4,TARGET")
    print("  DIR_T1: Direction to Target 1 (Delivery)")
    print("  DIR_T2: Direction to Target 2 (Tower)")
    print("  DIR_T3: Direction to Target 3 (Building)")
    print("  DIR_T4: Direction to Target 4 (Landing)")
    print("  TARGET: 0=not target, 1-4=at that target")


TOWER_QR_CODES = {
    'tower_a': 'INSUL_A',
    'tower_b': 'INSUL_B',
    'tower_c': 'INSUL_C',
}

BUILDING_QR_CODES = {
    'bldg_n': 'VICTIM:Adult:Floor1',
    'bldg_e': 'VICTIM:Child:Floor2',
    'bldg_s': 'INFO:Emergency_Exit',
    'bldg_w': 'VICTIM:Adult:Floor3',
}


def generate_inspection_qr_codes(output_dir: str):
    """Generate QR codes for tower insulators and building faces."""
    os.makedirs(output_dir, exist_ok=True)
    print("=" * 50)
    print("VLM Air - Inspection QR Codes")
    print("=" * 50)
    print()

    for name, data in TOWER_QR_CODES.items():
        filename = os.path.join(output_dir, f"qr_{name}.png")
        print(f"Tower QR {name}: \"{data}\"")
        if generate_qr_image(data, filename, size=200):
            print(f"  Saved: {filename}")
        print()

    for name, data in BUILDING_QR_CODES.items():
        filename = os.path.join(output_dir, f"qr_{name}.png")
        is_victim = data.startswith("VICTIM:")
        label = "VICTIM" if is_victim else "INFO (no score)"
        print(f"Building QR {name}: \"{data}\" [{label}]")
        if generate_qr_image(data, filename, size=200):
            print(f"  Saved: {filename}")
        print()


def create_qr_texture_for_gazebo(qr_image_path: str, output_path: str):
    """Create a texture suitable for Gazebo from QR image."""
    if not HAS_QRCODE:
        return False
    
    try:
        img = Image.open(qr_image_path)
        # Add padding for better visibility
        padded = Image.new('RGB', (256, 256), 'white')
        # Center the QR code
        offset = ((256 - img.size[0]) // 2, (256 - img.size[1]) // 2)
        padded.paste(img, offset)
        padded.save(output_path)
        return True
    except Exception as e:
        print(f"Error creating texture: {e}")
        return False


if __name__ == "__main__":
    script_dir = os.path.dirname(os.path.abspath(__file__))
    pkg_dir = os.path.dirname(script_dir)
    output_dir = os.path.join(pkg_dir, "models", "qr_marker", "textures")
    
    generate_all_qr_codes(output_dir)
    print()
    generate_inspection_qr_codes(output_dir)
    
    print()
    print("=" * 50)
    print("To use these QR codes in Gazebo:")
    print("1. Update model.sdf to use texture materials")
    print("2. Reference the PNG files as textures")
    print("=" * 50)
