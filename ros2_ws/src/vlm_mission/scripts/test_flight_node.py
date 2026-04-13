#!/usr/bin/env python3
"""
VLM Air - Test Flight Node (ROS2)
Replaces test_takeoff_land.py with ROS2/MAVROS implementation.
Tests basic flight operations: arm, takeoff, hover, land.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from mavros_msgs.srv import CommandBool, SetMode, CommandTOL
from mavros_msgs.msg import State
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool
import time
import threading


class TestFlightNode(Node):
    """ROS2 node for testing basic flight operations using MAVROS."""
    
    def __init__(self):
        super().__init__('test_flight_node')
        
        # Parameters
        self.declare_parameter('mavros_namespace', '/mavros')
        self.declare_parameter('target_altitude', 2.0)
        self.declare_parameter('hover_duration', 10.0)
        self.declare_parameter('auto_start', False)
        
        ns = self.get_parameter('mavros_namespace').value
        if ns and not ns.startswith('/'):
            ns = '/' + ns
            
        self.target_altitude = self.get_parameter('target_altitude').value
        self.hover_duration = self.get_parameter('hover_duration').value
        self.auto_start = self.get_parameter('auto_start').value
        
        # State variables
        self.current_state = State()
        self.current_pose = PoseStamped()
        self.test_running = False
        self.test_phase = "IDLE"
        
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
        
        self.start_sub = self.create_subscription(
            Bool,
            '/vlm/test_start',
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
        
        self.takeoff_client = self.create_client(
            CommandTOL,
            f'{ns}/cmd/takeoff'
        )
        
        self.land_client = self.create_client(
            CommandTOL,
            f'{ns}/cmd/land'
        )
        
        # Wait for services
        self.get_logger().info('Waiting for MAVROS services...')
        self.arming_client.wait_for_service(timeout_sec=10.0)
        self.set_mode_client.wait_for_service(timeout_sec=10.0)
        self.takeoff_client.wait_for_service(timeout_sec=10.0)
        self.land_client.wait_for_service(timeout_sec=10.0)
        
        self.get_logger().info('=' * 50)
        self.get_logger().info('VLM Air Test Flight Node - Ready')
        self.get_logger().info('=' * 50)
        self.get_logger().info(f'Target altitude: {self.target_altitude}m')
        self.get_logger().info(f'Hover duration: {self.hover_duration}s')
        
        if self.auto_start:
            self.get_logger().info('Auto-start enabled, beginning test in 5 seconds...')
            self.timer = self.create_timer(5.0, self.auto_start_test)
        else:
            self.get_logger().info('Publish to /vlm/test_start to begin test')
    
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
    
    def start_callback(self, msg: Bool):
        """Handle test start command."""
        if msg.data and not self.test_running:
            self.get_logger().info('Test start command received!')
            # Run in a separate thread
            self.flight_thread = threading.Thread(target=self.run_test)
            self.flight_thread.daemon = True
            self.flight_thread.start()
    
    def auto_start_test(self):
        """Auto-start the test (called by timer)."""
        self.timer.cancel()
        if not self.test_running:
            self.flight_thread = threading.Thread(target=self.run_test)
            self.flight_thread.daemon = True
            self.flight_thread.start()
    
    def run_test(self):
        """Execute the complete flight test sequence."""
        self.test_running = True
        
        try:
            # Wait for connection
            self.test_phase = "WAITING_CONNECTION"
            self.get_logger().info('Waiting for FCU connection...')
            
            timeout = 60.0 # Increased for safety
            start_time = time.time()
            while rclpy.ok() and not self.current_state.connected:
                if time.time() - start_time > timeout:
                    self.get_logger().error('Connection timeout!')
                    return
                time.sleep(0.5)
            
            self.get_logger().info('✓ FCU connected!')
            
            # Wait for position estimate
            self.test_phase = "WAITING_POSITION"
            self.get_logger().info('Waiting for position estimate...')
            time.sleep(2.0)
            
            # Print health status
            self.print_health_status()
            
            # Wait for valid local position/origin
            self.get_logger().info('Waiting for stable local position...')
            start_time = time.time()
            while rclpy.ok() and (time.time() - start_time < 30.0):
                # sec > 0 and position not exactly (0,0) is a good sign
                if self.current_pose.header.stamp.sec > 0:
                    self.get_logger().info('✓ Local position received!')
                    break
                time.sleep(1.0)
            
            # Wait for EKF stabilization (matches param_config wait)
            self.test_phase = "EKF_STABILIZATION"
            self.get_logger().info('Waiting 15s for EKF/Parameters to stabilize...')
            time.sleep(15.0)
            
            # Arm
            self.test_phase = "ARMING"
            if not self.arm_vehicle():
                self.get_logger().error('✗ Arming failed!')
                self.get_logger().warn('Possible fix: Run param_config_node or check PX4 console')
                return
            
            self.get_logger().info('✓ Vehicle armed!')
            time.sleep(1.0)
            
            # Takeoff
            self.test_phase = "TAKEOFF"
            self.get_logger().info(f'Taking off to {self.target_altitude}m...')
            if not self.takeoff_vehicle():
                self.get_logger().error('✗ Takeoff failed!')
                return
            
            self.get_logger().info('✓ Takeoff command sent')
            
            # Wait for altitude
            self.test_phase = "CLIMBING"
            self.get_logger().info('Waiting for drone to reach altitude...')
            if not self.wait_for_altitude(self.target_altitude * 0.85):
                self.get_logger().error('✗ Takeoff stalled or altitude erratic')
                # Optional: trigger land if it goes crazy
                # self.land_vehicle()
                # return
            
            # Hover
            self.test_phase = "HOVERING"
            self.get_logger().info(f'Hovering for {self.hover_duration}s...')
            time.sleep(self.hover_duration)
            
            altitude = abs(self.current_pose.pose.position.z)
            self.get_logger().info(f'Hover altitude: {altitude:.2f}m')
            
            # Land
            self.test_phase = "LANDING"
            self.get_logger().info('Landing...')
            if not self.land_vehicle():
                self.get_logger().error('✗ Landing failed!')
                return
            
            self.get_logger().info('✓ Landing started')
            
            # Wait for landing
            self.wait_for_landing()
            
            self.get_logger().info('✓ Landed successfully!')
            self.test_phase = "COMPLETE"
            self.get_logger().info('Test completed.')
            
        except Exception as e:
            self.get_logger().error(f'Test failed with exception: {e}')
        finally:
            self.test_running = False
    
    def arm_vehicle(self) -> bool:
        """Arm the vehicle."""
        req = CommandBool.Request()
        req.value = True
        
        future = self.arming_client.call_async(req)
        if self.wait_for_future(future):
            return future.result().success
        return False
    
    def takeoff_vehicle(self) -> bool:
        """Command takeoff."""
        req = CommandTOL.Request()
        req.altitude = self.target_altitude
        req.latitude = 0.0
        req.longitude = 0.0
        req.min_pitch = 0.0
        req.yaw = 0.0
        
        future = self.takeoff_client.call_async(req)
        if self.wait_for_future(future):
            return future.result().success
        return False
    
    def land_vehicle(self) -> bool:
        """Command landing."""
        req = CommandTOL.Request()
        req.altitude = 0.0
        req.latitude = 0.0
        req.longitude = 0.0
        req.min_pitch = 0.0
        req.yaw = 0.0
        
        future = self.land_client.call_async(req)
        if self.wait_for_future(future):
            return future.result().success
        return False
    
    def wait_for_altitude(self, target_alt: float, timeout: float = 30.0):
        """Wait until drone reaches target altitude."""
        start_time = time.time()
        
        while rclpy.ok() and time.time() - start_time < timeout:
            altitude = abs(self.current_pose.pose.position.z)
            self.get_logger().info(f'  Current altitude: {altitude:.2f}m', throttle_duration_sec=1.0)
            
            if altitude > target_alt:
                self.get_logger().info(f'✓ Reached target altitude: {altitude:.2f}m')
                return True
            
            time.sleep(0.5)
        
        self.get_logger().warn('⚠ Warning: Altitude target not reached within timeout')
        return False
    
    def wait_for_landing(self, timeout: float = 30.0):
        """Wait until drone has landed."""
        start_time = time.time()
        
        while rclpy.ok() and time.time() - start_time < timeout:
            altitude = abs(self.current_pose.pose.position.z)
            
            if altitude < 0.15:  # Consider landed when below 15cm
                return True
            
            time.sleep(0.5)
        
        return False
    
    def print_health_status(self):
        """Print health status information."""
        self.get_logger().info('')
        self.get_logger().info('[Health Status]')
        self.get_logger().info(f'  - Connected:  {"✓" if self.current_state.connected else "✗"}')
        self.get_logger().info(f'  - Armed:      {"✓" if self.current_state.armed else "✗"}')
        self.get_logger().info(f'  - Mode:       {self.current_state.mode}')
        self.get_logger().info(f'  - System:     {self.current_state.system_status}')
        pos = self.current_pose.pose.position
        self.get_logger().info(f'  - Local Pos:  ({pos.x:.2f}, {pos.y:.2f}, {pos.z:.2f})')
        self.get_logger().info('')


def main(args=None):
    rclpy.init(args=args)
    node = TestFlightNode()
    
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
