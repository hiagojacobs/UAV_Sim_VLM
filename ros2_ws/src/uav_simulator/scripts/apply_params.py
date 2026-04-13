#!/usr/bin/env python3
import asyncio
import yaml
import sys
from mavsdk import System

import os

# ANSI colors
GREEN = "\033[92m"
YELLOW = "\033[93m"
RED = "\033[91m"
RESET = "\033[0m"

def log_info(text):
    print(f"{GREEN}[Config] {text}{RESET}")

def log_warn(text):
    print(f"{YELLOW}[Config] Warning: {text}{RESET}")

def log_error(text):
    print(f"{RED}[Config] Error: {text}{RESET}")

async def run():
    SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
    config_name = "vlm_drone.yaml"
    for i, arg in enumerate(sys.argv):
        if arg == "--config" and i + 1 < len(sys.argv):
            config_name = sys.argv[i + 1]
            break
    if not config_name.endswith('.yaml'):
        config_name += '.yaml'
    CONFIG_FILE = os.path.join(os.path.dirname(SCRIPT_DIR), "config", config_name)

    # Connect to the drone - Use 14541 to avoid conflict with MAVROS on 14540
    # PX4 SITL usually sends to both 14540 and 14541
    drone = System()
    log_info("Waiting for drone to connect on port 14541...")
    try:
        await asyncio.wait_for(drone.connect(system_address="udpin://0.0.0.0:14541"), timeout=5)
    except asyncio.TimeoutError:
        log_warn("MAVSDK connection timeout on 14541, trying 14540...")
        await drone.connect(system_address="udpin://0.0.0.0:14540")

    log_info("Waiting for drone discovery...")
    async for state in drone.core.connection_state():
        if state.is_connected:
            log_info(f"Drone discovered!")
            break

    # Load parameters from YAML
    try:
        with open(CONFIG_FILE, "r") as f:
            params = yaml.safe_load(f)
    except FileNotFoundError:
        log_error(f"Config file not found at {CONFIG_FILE}")
        sys.exit(1)

    log_info("Applying parameters...")
    
    # Iterate and set parameters
    # Note: YAML structure is flattened Key: Value
    count = 0
    for param_name, param_value in params.items():
        if isinstance(param_value, (int, float)):
            try:
                # First attempt based on python type
                if isinstance(param_value, int):
                    await drone.param.set_param_int(param_name, param_value)
                else:
                    await drone.param.set_param_float(param_name, float(param_value))
                log_info(f"Set {param_name} = {param_value}")
                count += 1
            except Exception as e:
                # First attempt failed, try casting to the other type
                log_warn(f"Failed to set {param_name} as {type(param_value).__name__}, trying alternative type...")
                try:
                    if isinstance(param_value, int):
                         # Try as float
                         await drone.param.set_param_float(param_name, float(param_value))
                    else:
                         # Try as int
                         await drone.param.set_param_int(param_name, int(param_value))
                    log_info(f"Set {param_name} = {param_value} (converted)")
                    count += 1
                except Exception as e2:
                    log_error(f"Failed to set {param_name}: {e2}")
    
    log_info(f"Successfully set {count} parameters.")
    
    # Set EKF origin for GPS-denied operation in SITL
    try:
        import subprocess
        # Find px4-commander relative to PX4_DIR (current working directory)
        commander_path = "build/px4_sitl_default/bin/px4-commander"
        if not os.path.exists(commander_path):
             # Try absolute path if we can find it
             px4_dir = os.getcwd()
             commander_path = os.path.join(px4_dir, "build/px4_sitl_default/bin/px4-commander")
        
        if os.path.exists(commander_path):
            log_info(f"Setting EKF origin to (0,0,0) using {commander_path}...")
            res = subprocess.run([commander_path, "set_ekf_origin", "0", "0", "0"], 
                           capture_output=True, text=True)
            if res.stdout or res.stderr:
                log_info(f"Commander output: {res.stdout.strip()} {res.stderr.strip()}")
        else:
            log_warn(f"px4-commander not found at {commander_path}. EKF origin not set.")
    except Exception as e:
        log_warn(f"Could not set EKF origin via shell: {e}")

    log_info(f"Drone configured with {config_name}")

if __name__ == "__main__":
    loop = asyncio.get_event_loop()
    loop.run_until_complete(run())
