#!/usr/bin/env python3
"""
VLM Air - Waypoint Mission Node (ROS2)
Replaces test_mission.py with ROS2/MAVROS implementation.
Tests waypoint navigation through the arena.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from mavros_msgs.srv import CommandBool, SetMode, WaypointPush, WaypointClear
from mavros_msgs.msg import State, WaypointList, Waypoint
from sensor_msgs.msg import NavSatFix
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool
import time
import math
import threading


class WaypointMissionNode(Node):
    """ROS2 node for testing waypoint navigation using MAVROS."""
    
    def __init__(self):
        super().__init__('waypoint_mission_node')
        
        # Parameters
        self.declare_parameter('mavros_namespace', '/mavros')
        self.declare_parameter('mission_altitude', 2.0)
        self.declare_parameter('auto_start', False)
        
        ns = self.get_parameter('mavros_namespace').value
        if ns and not ns.startswith('/'):
            ns = '/' + ns
            
        self.mission_altitude = self.get_parameter('mission_altitude').value
        self.auto_start = self.get_parameter('auto_start').value
        
        # State variables
        self.current_state = State()
        self.current_pose = PoseStamped()
        self.home_position = None
        self.mission_running = False
        
        # Arena waypoints (NED coordinates relative to home/landing pad)
        # Landing pad is at (-6, -6) in world coordinates
        self.waypoints_ned = {
            'start': {'n': 0, 'e': 0, 'alt': 1.5},      # Landing pad
            'center': {'n': 6, 'e': 6, 'alt': 1.5},      # Center crossroad
            'delivery': {'n': 12, 'e': 12, 'alt': 1.5},  # Delivery marker (NE)
            'tower': {'n': 12, 'e': 0, 'alt': 2.0},      # Electrical tower (NW)
            'building': {'n': 0, 'e': 12, 'alt': 2.0},   # Tall building (SE)
        }
        
        # QoS Profile for MAVROS
        qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10
        )
        
        # Subscribers
        self.state_sub = self.create_subscription(
            State,
            f'{ns}/state',
            self.state_callback,
            qos_profile
        )
        
        self.pose_sub = self.create_subscription(
            PoseStamped,
            f'{ns}/local_position/pose',
            self.pose_callback,
            qos_profile
        )
        
        self.global_pos_sub = self.create_subscription(
            NavSatFix,
            f'{ns}/global_position/global',
            self.global_pos_callback,
            qos_profile
        )
        
        self.waypoint_sub = self.create_subscription(
            WaypointList,
            f'{ns}/mission/waypoints',
            self.waypoint_callback,
            qos_profile
        )
        
        self.start_sub = self.create_subscription(
            Bool,
            '/vlm/mission_start',
            self.start_callback,
            10
        )
        
        # Service clients
        self.arming_client = self.create_client(
            CommandBool,
            f'{ns}/cmd/arming'
        )
        
        self.set_mode_client = self.create_client(
            SetMode,
            f'{ns}/set_mode'
        )
        
        self.waypoint_push_client = self.create_client(
            WaypointPush,
            f'{ns}/mission/push'
        )
        
        self.waypoint_clear_client = self.create_client(
            WaypointClear,
            f'{ns}/mission/clear'
        )
        
        # Wait for services
        self.get_logger().info('Waiting for MAVROS services...')
        self.arming_client.wait_for_service(timeout_sec=10.0)
        self.set_mode_client.wait_for_service(timeout_sec=10.0)
        self.waypoint_push_client.wait_for_service(timeout_sec=10.0)
        
        self.get_logger().info('=' * 50)
        self.get_logger().info('VLM Air Waypoint Mission Node - Ready')
        self.get_logger().info('=' * 50)
        
        if self.auto_start:
            self.get_logger().info('Auto-start enabled, beginning mission in 5 seconds...')
            self.timer = self.create_timer(5.0, self.auto_start_mission)
        else:
            self.get_logger().info('Publish to /vlm/mission_start to begin mission')
    
    def wait_for_future(self, future, timeout=10.0):
        """Helper to wait for a future to complete in a thread-safe way."""
        start_t = time.time()
        while rclpy.ok() and not future.done() and (time.time() - start_t < timeout):
            time.sleep(0.1)
        return future.done()
    
    def state_callback(self, msg: State):
        """Update current FCU state."""
        self.current_state = msg
    
    def pose_callback(self, msg: PoseStamped):
        """Update current pose."""
        self.current_pose = msg
    
    def global_pos_callback(self, msg: NavSatFix):
        """Update global position and set home if not set."""
        # status.status >= 0 means we have at least a basic fix
        if self.home_position is None and msg.status.status >= 0:
            if not math.isnan(msg.latitude) and not math.isnan(msg.longitude):
                self.home_position = {
                    'lat': msg.latitude,
                    'lon': msg.longitude,
                    'alt': msg.altitude
                }
                self.get_logger().info(f'Home position acquired via GPS: ({msg.latitude:.6f}, {msg.longitude:.6f})')
    
    def waypoint_callback(self, msg: WaypointList):
        """Monitor waypoint progress."""
        if self.mission_running and len(msg.waypoints) > 0:
            current_wp = msg.current_seq
            total_wp = len(msg.waypoints)
            self.get_logger().info(
                f'Mission progress: {current_wp}/{total_wp}',
                throttle_duration_sec=2.0
            )
    
    def start_callback(self, msg: Bool):
        """Handle mission start command."""
        if msg.data and not self.mission_running:
            self.get_logger().info('Mission start command received!')
            # Run in a separate thread
            self.mission_thread = threading.Thread(target=self.run_mission)
            self.mission_thread.daemon = True
            self.mission_thread.start()
    
    def auto_start_mission(self):
        """Auto-start the mission (called by timer)."""
        self.timer.cancel()
        if not self.mission_running:
            self.mission_thread = threading.Thread(target=self.run_mission)
            self.mission_thread.daemon = True
            self.mission_thread.start()
    
    def run_mission(self):
        """Execute the complete waypoint mission."""
        self.mission_running = True
        
        try:
            # Wait for connection
            self.get_logger().info('Waiting for FCU connection...')
            timeout = 60.0
            start_time = time.time()
            while rclpy.ok() and not self.current_state.connected:
                if time.time() - start_time > timeout:
                    self.get_logger().error('Connection timeout!')
                    return
                time.sleep(0.5)
            
            self.get_logger().info('✓ FCU connected!')
            
            # Wait for home position (with fallback for GPS-denied)
            self.get_logger().info('Waiting for home position (GPS)...')
            start_time = time.time()
            gps_timeout = 15.0 # Wait 15s for GPS before fallback
            while rclpy.ok() and self.home_position is None:
                if time.time() - start_time > gps_timeout:
                    self.get_logger().warn('GPS home timeout! Using SITL default origin fallback...')
                    # Default PX4 SITL origin (Zürich)
                    self.home_position = {
                        'lat': 47.397742,
                        'lon': 8.545594,
                        'alt': 488.0
                    }
                    break
                time.sleep(0.5)
            
            self.get_logger().info(f"✓ Home position set at: {self.home_position['lat']:.6f}, {self.home_position['lon']:.6f}")
            
            # Create and upload mission
            self.get_logger().info('Creating mission plan...')
            waypoints = self.create_mission_waypoints()
            
            self.get_logger().info(f'Uploading {len(waypoints)} waypoints...')
            if not self.upload_mission(waypoints):
                self.get_logger().error('✗ Mission upload failed!')
                return
            
            self.get_logger().info('✓ Mission uploaded!')
            
            # Arm vehicle
            self.get_logger().info('Arming vehicle...')
            if not self.arm_vehicle():
                self.get_logger().error('✗ Arming failed!')
                return
            
            self.get_logger().info('✓ Vehicle armed!')
            time.sleep(1.0)
            
            # Set AUTO.MISSION mode
            self.get_logger().info('Setting AUTO.MISSION mode...')
            if not self.set_mode('AUTO.MISSION'):
                self.get_logger().error('✗ Mode change failed!')
                return
            
            self.get_logger().info('✓ Mission started!')
            
            # Monitor mission progress
            self.get_logger().info('Mission in progress...')
            self.wait_for_mission_complete()
            
            self.get_logger().info('✓ Mission complete!')
            
            # Return to launch
            self.get_logger().info('Returning to launch...')
            self.set_mode('AUTO.RTL')
            
            # Wait for landing
            self.wait_for_landing()
            
            self.get_logger().info('✓ Landed!')
            self.get_logger().info('=' * 50)
            self.get_logger().info('Navigation test completed!')
            self.get_logger().info('=' * 50)
            
        except Exception as e:
            self.get_logger().error(f'Mission failed with exception: {e}')
        finally:
            self.mission_running = False
    
    def create_mission_waypoints(self) -> list:
        """Create mission waypoints from NED coordinates."""
        waypoints = []
        
        # Mission sequence: Start -> Center -> Delivery -> Center -> Home
        sequence = [
            ('center', 'Flying to center crossroad'),
            ('delivery', 'Flying to delivery zone'),
            ('center', 'Returning through center'),
        ]
        
        for i, (wp_name, description) in enumerate(sequence):
            ned = self.waypoints_ned[wp_name]
            
            # Convert NED to lat/lon (simplified - assumes flat earth)
            # For simulation, we can use simple offset calculation
            lat, lon = self.ned_to_latlon(ned['n'], ned['e'])
            
            wp = Waypoint()
            wp.frame = Waypoint.FRAME_GLOBAL_REL_ALT
            wp.command = 16  # MAV_CMD_NAV_WAYPOINT
            wp.is_current = (i == 0)
            wp.autocontinue = True
            wp.param1 = 0.0  # Hold time
            wp.param2 = 2.0  # Acceptance radius
            wp.param3 = 0.0  # Pass through
            wp.param4 = float('nan')  # Yaw
            wp.x_lat = lat
            wp.y_long = lon
            wp.z_alt = ned['alt']
            
            waypoints.append(wp)
            self.get_logger().info(f'  WP{i}: {wp_name} - {description}')
        
        return waypoints
    
    def ned_to_latlon(self, north: float, east: float) -> tuple:
        """Convert NED coordinates to lat/lon relative to home."""
        if self.home_position is None:
            return (0.0, 0.0)
        
        # Earth radius in meters
        R = 6378137.0
        
        # Convert NED to lat/lon offset
        d_lat = north / R
        d_lon = east / (R * math.cos(math.pi * self.home_position['lat'] / 180.0))
        
        # Convert to degrees
        lat = self.home_position['lat'] + (d_lat * 180.0 / math.pi)
        lon = self.home_position['lon'] + (d_lon * 180.0 / math.pi)
        
        return (lat, lon)
    
    def upload_mission(self, waypoints: list) -> bool:
        """Upload mission waypoints to FCU."""
        # Clear existing mission
        clear_req = WaypointClear.Request()
        future = self.waypoint_clear_client.call_async(clear_req)
        self.wait_for_future(future)
        
        # Upload new mission
        req = WaypointPush.Request()
        req.start_index = 0
        req.waypoints = waypoints
        
        future = self.waypoint_push_client.call_async(req)
        if self.wait_for_future(future):
            return future.result().success
        return False
    
    def arm_vehicle(self) -> bool:
        """Arm the vehicle."""
        req = CommandBool.Request()
        req.value = True
        
        future = self.arming_client.call_async(req)
        if self.wait_for_future(future):
            return future.result().success
        return False
    
    def set_mode(self, mode: str) -> bool:
        """Set flight mode."""
        req = SetMode.Request()
        req.custom_mode = mode
        
        future = self.set_mode_client.call_async(req)
        if self.wait_for_future(future):
            return future.result().mode_sent
        return False
    
    def wait_for_mission_complete(self, timeout: float = 120.0):
        """Wait for mission to complete."""
        start_time = time.time()
        
        while rclpy.ok() and time.time() - start_time < timeout:
            # Check if mode changed (mission complete or aborted)
            if self.current_state.mode != 'AUTO.MISSION':
                return True
            
            time.sleep(0.5)
        
        self.get_logger().warn('Mission timeout reached')
        return False
    
    def wait_for_landing(self, timeout: float = 60.0):
        """Wait until drone has landed."""
        start_time = time.time()
        
        while rclpy.ok() and time.time() - start_time < timeout:
            altitude = abs(self.current_pose.pose.position.z)
            
            if altitude < 0.2:  # Consider landed when below 20cm
                return True
            
            time.sleep(0.5)
        
        return False


def main(args=None):
    rclpy.init(args=args)
    node = WaypointMissionNode()
    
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
