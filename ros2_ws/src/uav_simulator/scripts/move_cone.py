#!/usr/bin/env python3
import time
import random
import subprocess
import sys

def set_cone_pose(x, y, z):
    # Command for GZ Sim (Ignition) to set pose
    world_name = "vlm_challenge"
    cmd = [
        "gz", "service", "-s", f"/world/{world_name}/set_pose",
        "--reqtype", "gz.msgs.Pose",
        "--reptype", "gz.msgs.Boolean",
        "--timeout", "3000",
        "--req", f"name: 'traffic_cone', position: {{x: {x}, y: {y}, z: {z}}}"
    ]
    print(f"Moving cone to Y={y:.2f} (Gate is at X=2.0)...")
    try:
        subprocess.run(cmd, check=True, capture_output=True)
        return True
    except subprocess.CalledProcessError as e:
        print(f"Error setting pose: {e.stderr.decode()}")
        return False

def main():
    print("=" * 40)
    print("VLM Challenge - Dynamic Obstacle Control")
    print("=" * 40)
    
    # Gate is at X=2.0. Cone should stay on top (Z=1.0)
    gate_x = 2.0
    cone_z = 1.0
    
    # Wait for simulation
    time.sleep(5)
    
    # Perform 3 random movements along the Y axis
    for i in range(1, 4):
        print(f"Movement {i}/3...")
        
        # Gate width is 1.5m, so Y range [-0.6, 0.6]
        rand_y = random.uniform(-0.6, 0.6)
        
        success = set_cone_pose(gate_x, rand_y, cone_z)
        
        if i < 3:
            time.sleep(5)
            
    print("All movements completed.")

if __name__ == "__main__":
    main()
