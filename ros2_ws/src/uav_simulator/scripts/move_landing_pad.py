#!/usr/bin/env python3
import time
import math
import subprocess
import sys

def set_delivery_marker_pose(x, y, z, world_name="vlm_moving_landing"):
    # Command for GZ Sim to set pose (same API as move_cone.py)
    cmd = [
        "gz", "service", "-s", f"/world/{world_name}/set_pose",
        "--reqtype", "gz.msgs.Pose",
        "--reptype", "gz.msgs.Boolean",
        "--timeout", "3000",
        "--req", f"name: 'delivery_marker', position: {{x: {x}, y: {y}, z: {z}}}"
    ]
    try:
        result = subprocess.run(cmd, check=True, capture_output=True, text=True)
        return True
    except subprocess.CalledProcessError as e:
        err = (e.stderr or e.stdout or "").strip()
        print(f"Error setting pose: {err}")
        return False
    except FileNotFoundError:
        print("Error: 'gz' not found. Is Gazebo installed and in PATH?")
        return False

def wait_for_gazebo(world_name, max_wait_sec=60):
    """Wait until the Gazebo world service is available."""
    step = 2.0
    elapsed = 0
    while elapsed < max_wait_sec:
        if set_delivery_marker_pose(2.0, 0.0, 0.005, world_name):
            return True
        print(f"Waiting for Gazebo world '{world_name}'... ({elapsed:.0f}s)")
        time.sleep(step)
        elapsed += step
    return False

def main():
    world_name = (sys.argv[1] if len(sys.argv) > 1 else "vlm_moving_landing").strip()
    
    print("=" * 40)
    print("VLM - Moving Delivery Marker Controller")
    print("=" * 40)
    print(f"World name: {world_name}")
    print("(Start simulation with: gz sim vlm_moving_landing.sdf or launch_vlm.sh ... moving)")
    print()
    
    if not wait_for_gazebo(world_name):
        print(f"Failed to reach Gazebo world '{world_name}' after 60s.")
        print("Ensure Gazebo is running with that world (e.g. vlm_moving_landing.sdf).")
        sys.exit(1)
    
    print("Gazebo ready. Starting movement loop.")
    
    # Configuration: figure-8 (Lissajous 1:2) centered at (base_x, 0)
    base_x = 2.0
    base_z = 0.005
    amp_x  = 1.0   # ±1.0 m forward/back
    amp_y  = 0.8   # ±0.8 m left/right  (within camera FOV at 1m altitude: covers ±1.2m)
    period = 20.0  # seconds for one full figure-8 (slow)

    print(f"Starting movement loop for 'delivery_marker'...")
    print(f"Pattern: Figure-8  amp_x={amp_x}m  amp_y={amp_y}m  period={period}s")

    start_time = time.time()
    omega = 2 * math.pi / period   # rad/s base frequency

    try:
        while True:
            elapsed = time.time() - start_time
            # Lissajous figure-8: x uses 2ω, y uses ω
            curr_x = base_x + amp_x * math.sin(2 * omega * elapsed)
            curr_y =          amp_y * math.sin(    omega * elapsed)

            set_delivery_marker_pose(curr_x, curr_y, base_z, world_name)

            # 10 Hz update rate
            time.sleep(0.1)
    except KeyboardInterrupt:
        print("\nStopping movement controller.")

if __name__ == "__main__":
    main()
