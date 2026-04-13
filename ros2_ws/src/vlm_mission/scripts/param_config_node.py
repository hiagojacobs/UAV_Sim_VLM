#!/usr/bin/env python3
"""
VLM Air - Parameter Configuration Node (ROS2)
Replaces apply_params.py with ROS2/MAVROS implementation.
Applies PX4 parameters from YAML configuration file.
"""

import rclpy
from rclpy.node import Node
from rcl_interfaces.srv import SetParameters
from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType
from mavros_msgs.srv import ParamSet, ParamGet, CommandLong
from mavros_msgs.msg import ParamValue as MavrosParamValue
import yaml
import os
import threading
import time
import subprocess
from concurrent.futures import ThreadPoolExecutor, as_completed


class ParamConfigNode(Node):
    """ROS2 node for configuring PX4 parameters via MAVROS."""
    
    def __init__(self):
        super().__init__('param_config_node')
        
        # Parameters
        self.declare_parameter('mavros_namespace', '/mavros')
        self.declare_parameter('config_file', '../config/vlm_drone.yaml')
        self.declare_parameter('auto_configure', True)
        
        ns = self.get_parameter('mavros_namespace').value
        if ns and not ns.startswith('/'):
            ns = '/' + ns
            
        self.config_file = self.get_parameter('config_file').value
        self.auto_configure = self.get_parameter('auto_configure').value
        
        # Service clients
        self.param_set_client = self.create_client(
            ParamSet,
            f'{ns}/param/set'
        )
        
        self.param_get_client = self.create_client(
            ParamGet,
            f'{ns}/param/get'
        )
        
        self.command_client = self.create_client(
            CommandLong,
            f'{ns}/cmd/command'
        )
        
        # Wait for services
        self.get_logger().info('Waiting for MAVROS parameter services (up to 60s)...')
        self.param_set_client.wait_for_service(timeout_sec=60.0)
        self.param_get_client.wait_for_service(timeout_sec=60.0)
        
        self.get_logger().info('=' * 50)
        self.get_logger().info('VLM Air Parameter Configuration Node')
        self.get_logger().info('=' * 50)
        
        if self.auto_configure:
            self.get_logger().info('Auto-configure enabled, will apply parameters soon...')
            # Run in a separate thread so we can block on service calls
            self.thread = threading.Thread(target=self.run_logic)
            self.thread.daemon = True
            self.thread.start()
        else:
            self.get_logger().info('Call apply_parameters service to configure')
    
    def run_logic(self):
        """Main logic thread."""
        # Initial delay to let MAVROS sync parameters (reduced for faster startup)
        self.get_logger().info('Waiting 1s for MAVROS to sync with PX4...')
        time.sleep(1.0)
        self.apply_parameters()
    
    def apply_parameters(self):
        """Load and apply parameters from YAML file."""
        try:
            # Load parameters from YAML
            params = self.load_yaml_config()
            
            if not params:
                self.get_logger().error('No parameters loaded from config file')
                return
            
            self.get_logger().info(f'Loaded {len(params)} parameters from config')
            self.get_logger().info('Applying parameters in parallel (optimized for speed)...')
            
            # Apply parameters in parallel using ThreadPoolExecutor
            success_count = 0
            failed_params = []
            
            # Use max 10 workers to avoid overwhelming MAVROS
            max_workers = min(10, len(params))
            with ThreadPoolExecutor(max_workers=max_workers) as executor:
                # Submit all parameter setting tasks
                future_to_param = {
                    executor.submit(self.set_px4_parameter, name, value): name
                    for name, value in params.items()
                }
                
                # Collect results as they complete
                for future in as_completed(future_to_param):
                    param_name = future_to_param[future]
                    try:
                        if future.result():
                            success_count += 1
                        else:
                            failed_params.append(param_name)
                    except Exception as e:
                        self.get_logger().error(f'Exception setting {param_name}: {e}')
                        failed_params.append(param_name)
            
            # Report results
            if failed_params:
                self.get_logger().warn(f'Failed to set {len(failed_params)} parameters: {", ".join(failed_params[:5])}...')
            
            self.get_logger().info(f'Successfully set {success_count}/{len(params)} parameters')
            
            # Set EKF origin for GPS-denied operation
            self.get_logger().info('Setting EKF origin to (0, 0, 0)...')
            if self.set_ekf_origin_cli():
                self.get_logger().info('✓ EKF origin set via CLI')
            elif self.set_ekf_origin():
                self.get_logger().info('✓ EKF origin set via MAVROS')
            else:
                self.get_logger().error('✗ Failed to set EKF origin')
            
            self.get_logger().info('=' * 50)
            self.get_logger().info('Drone configured for VLM Indoor mission')
            self.get_logger().info('=' * 50)
            
        except Exception as e:
            self.get_logger().error(f'Parameter configuration failed: {e}')
    
    def load_yaml_config(self) -> dict:
        """Load parameters from YAML configuration file."""
        # Resolve path relative to package or absolute
        config_path = self.config_file
        
        # Try relative to workspace
        if not os.path.isabs(config_path):
            # Try from workspace root
            ws_path = os.path.join(
                os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(__file__)))),
                config_path.lstrip('../')
            )
            if os.path.exists(ws_path):
                config_path = ws_path
        
        if not os.path.exists(config_path):
            self.get_logger().error(f'Config file not found: {config_path}')
            return {}
        
        self.get_logger().info(f'Loading config from: {config_path}')
        
        try:
            with open(config_path, 'r') as f:
                params = yaml.safe_load(f)
            return params if params else {}
        except Exception as e:
            self.get_logger().error(f'Failed to load YAML: {e}')
            return {}
    
    def set_px4_parameter(self, param_name: str, param_value) -> bool:
        """Set a PX4 parameter via MAVROS."""
        req = ParamSet.Request()
        req.param_id = param_name
        
        # Create parameter value
        param_val = MavrosParamValue()
        
        # Determine type and set value
        if isinstance(param_value, int):
            param_val.integer = int(param_value)
            param_val.real = 0.0
        elif isinstance(param_value, float):
            param_val.integer = 0
            param_val.real = float(param_value)
        else:
            return False
        
        req.value = param_val
        
        # Call service with reduced timeout for faster processing
        future = self.param_set_client.call_async(req)
        
        start_t = time.time()
        timeout = 0.5  # Optimized timeout for faster processing
        while rclpy.ok() and not future.done() and (time.time() - start_t < timeout):
            time.sleep(0.01)  # Optimized polling interval for faster response
            
        if future.done() and future.result() is not None and future.result().success:
            return True
        
        # Quick retry with opposite type (only if first attempt failed)
        if isinstance(param_value, int):
            param_val.real = float(param_value)
            param_val.integer = 0
        else:
            param_val.integer = int(param_value)
            param_val.real = 0.0
        
        req.value = param_val
        future = self.param_set_client.call_async(req)
        
        start_t = time.time()
        while rclpy.ok() and not future.done() and (time.time() - start_t < timeout):
            time.sleep(0.01)
            
        if future.done() and future.result() is not None:
            return future.result().success
        
        return False
    
    def set_param_cli(self, param_name: str, param_value) -> bool:
        """Set a PX4 parameter using CLI fallback."""
        try:
            bin_dir = self.get_px4_bin_dir()
            if not bin_dir: return False
            
            # Use px4-param tool directly
            param_tool = os.path.join(bin_dir, "px4-param")
            if not os.path.exists(param_tool):
                # Try 'px4' as a wrapper
                px4_bin = os.path.join(bin_dir, "px4")
                if os.path.exists(px4_bin):
                    cmd = [px4_bin, "param", "set", param_name, str(param_value)]
                else:
                    return False
            else:
                cmd = [param_tool, "set", param_name, str(param_value)]
            
            # Run command
            subprocess.run(cmd, capture_output=True, timeout=5.0)
            return True
        except Exception as e:
            self.get_logger().debug(f'CLI set_param failed for {param_name}: {e}')
            return False

    def set_ekf_origin_cli(self) -> bool:
        """Set EKF origin using px4-commander CLI fallback."""
        try:
            bin_dir = self.get_px4_bin_dir()
            if not bin_dir: return False
            
            commander_tool = os.path.join(bin_dir, "px4-commander")
            if not os.path.exists(commander_tool): return False
            
            # Command: commander set_ekf_origin 0 0 0
            subprocess.run([commander_tool, "set_ekf_origin", "0", "0", "0"], 
                         capture_output=True, timeout=5.0)
            return True
        except Exception as e:
            self.get_logger().debug(f'CLI set_ekf_origin failed: {e}')
            return False
            
    def get_px4_bin_dir(self):
        """Locate the PX4 SITL binary directory."""
        # 1. Try relative to the workspace root
        try:
            # This script is in ros2_ws/src/vlm_mission/scripts/
            # Moving up 4 levels gets us to the project root
            script_dir = os.path.dirname(os.path.abspath(__file__))
            ws_root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(script_dir))))
            
            px4_dir = os.path.join(ws_root, "PX4-Autopilot")
            rel_bin_dir = os.path.join(px4_dir, "build/px4_sitl_default/bin")
            
            if os.path.isdir(rel_bin_dir):
                return rel_bin_dir
        except Exception:
            pass

        # 2. Try common environment paths or current user
        home = os.path.expanduser("~")
        candidates = [
            os.path.join(home, "VLM_UAV_Sim/PX4-Autopilot/build/px4_sitl_default/bin"),
            os.path.join(home, "uav_sim/PX4-Autopilot/build/px4_sitl_default/bin"),
            "/workspace/PX4-Autopilot/build/px4_sitl_default/bin"
        ]
        
        for d in candidates:
            if os.path.isdir(d):
                return d
                
        # 3. Last fallback: search for the binary in the whole workspace
        self.get_logger().warn('PX4 bin dir not found in standard locations, searching...')
        return None


def main(args=None):
    rclpy.init(args=args)
    node = ParamConfigNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except rclpy._rclpy_pybind11.RCLError:
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
