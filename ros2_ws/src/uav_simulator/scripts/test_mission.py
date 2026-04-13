#!/usr/bin/env python3
"""
VLM Air Simulation - Vision Navigation Test
Performs: Takeoff -> Line Following -> QR Reading -> Dynamic Navigation
"""

import asyncio
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from mavsdk import System
from mavsdk.offboard import OffboardError, VelocityBodyYawspeed, PositionNedYaw
import threading
from pyzbar import pyzbar

class VisionProcessor(Node):
    def __init__(self):
        super().__init__('vision_processor')
        self.bridge = CvBridge()
        self.image_sub = self.create_subscription(Image, '/camera/down/image_raw', self.image_callback, 10)
        self.latest_image = None
        self.latest_debug_view = None
        self.line_offset = 0.0
        self.line_detected = False
        self.last_valid_offset = 0.0
        self.lost_frames = 0
        self.MAX_LOST_FRAMES = 15 # Handle dashed lines
        self.qr_data = None

    def image_callback(self, msg):
        try:
            # =============================
            # ROS Image → OpenCV
            # =============================
            cv_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
            self.latest_image = cv_image

            h, w = cv_image.shape[:2]
            debug_view = cv_image.copy()

            # =============================
            # ROI (lower part of image)
            # =============================
            roi_top = int(h * 0.6)
            roi = cv_image[roi_top:h, :]
            gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)

            # =============================
            # Black dashed line detection
            # =============================
            _, binary = cv2.threshold(
                gray, 90, 255, cv2.THRESH_BINARY_INV
            )

            contours, _ = cv2.findContours(
                binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
            )

            centers_x = []

            for cnt in contours:
                area = cv2.contourArea(cnt)
                if area < 40:
                    continue

                x, y, wc, hc = cv2.boundingRect(cnt)

                # Vertical dashed segments
                if hc > wc and hc > 15:
                    cx = x + wc // 2
                    centers_x.append(cx)

                    # Draw valid segment
                    cv2.rectangle(
                        debug_view,
                        (x, y + roi_top),
                        (x + wc, y + hc + roi_top),
                        (0, 255, 0),
                        1
                    )

            # =============================
            # Offset computation
            # =============================
            if centers_x:
                avg_cx = int(np.mean(centers_x))
                offset = (avg_cx - w // 2) / (w // 2)

                # Smooth offset
                alpha = 0.6
                self.line_offset = (
                    alpha * offset +
                    (1 - alpha) * self.last_valid_offset
                )

                self.last_valid_offset = self.line_offset
                self.line_detected = True
                self.lost_frames = 0

                # Draw center line
                cv2.line(
                    debug_view,
                    (avg_cx, roi_top),
                    (avg_cx, h),
                    (255, 0, 0),
                    2
                )
            else:
                self.lost_frames += 1
                if self.lost_frames < self.MAX_LOST_FRAMES:
                    self.line_offset = self.last_valid_offset
                    self.line_detected = True
                else:
                    self.line_offset = 0.0
                    self.line_detected = False

            # =============================
            # QR Detection (pyzbar)
            # =============================
            barcodes = pyzbar.decode(cv_image)
            for barcode in barcodes:
                (x_qr, y_qr, w_qr, h_qr) = barcode.rect
                cv2.rectangle(debug_view, (x_qr, y_qr), (x_qr + w_qr, y_qr + h_qr), (255, 0, 0), 2)
                
                qr_info = barcode.data.decode("utf-8")
                self.qr_data = qr_info
                
                cv2.putText(debug_view, f"QR: {qr_info}", (x_qr, y_qr - 10),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 0), 2)
                print(f"!!! QR DATA DETECTED (pyzbar): {qr_info}")

            # =============================
            # Visual feedback
            # =============================
            status_color = (0, 255, 0) if self.line_detected else (0, 0, 255)
            cv2.putText(
                debug_view,
                f"Offset: {self.line_offset:.2f}",
                (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.8,
                status_color,
                2
            )

            # Small binary preview
            mini = cv2.cvtColor(binary, cv2.COLOR_GRAY2BGR)
            mini = cv2.resize(mini, (w // 3, h // 3))
            debug_view[0:h // 3, w - w // 3:w] = mini
            cv2.putText(
                debug_view,
                "Black Mask",
                (w - w // 3 + 5, 20),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (0, 255, 255),
                1
            )

            self.latest_debug_view = debug_view

        except Exception as e:
            print(f"[IMAGE CALLBACK ERROR] {e}")


async def run_mission():
    print("=" * 50)
    print("VLM Air - Vision Navigation Test")
    print("=" * 50)

    rclpy.init()
    node = VisionProcessor()
    node.latest_debug_view = None
    ros_thread = threading.Thread(target=lambda: rclpy.spin(node), daemon=True)
    ros_thread.start()

    drone = System()
    print("Connecting to drone...")
    await drone.connect(system_address="udpin://0.0.0.0:14540")

    async for state in drone.core.connection_state():
        if state.is_connected:
            print("✓ Connected!")
            break

    print("Waiting for position fix...")
    async for health in drone.telemetry.health():
        if health.is_local_position_ok and health.is_armable:
            print("✓ Ready!")
            break

    print("Stabilizing EKF (10s)...")
    await asyncio.sleep(10)

    print("Taking off...")
    await drone.action.set_takeoff_altitude(2.0)
    await drone.action.arm()
    await drone.action.takeoff()
    await asyncio.sleep(20)

    try:
        # Start breathing offboard commands
        await drone.offboard.set_velocity_body(VelocityBodyYawspeed(0, 0, 0, 0))
        await drone.offboard.start()

        # Start Offboard to move forward to the line
        print("Moving forward to line...")
        # Move forward for 5 seconds (50 iterations at 0.1s each)
        for _ in range(50):
            await drone.offboard.set_velocity_body(VelocityBodyYawspeed(1.0, 0, 0, 0))
            await asyncio.sleep(0.1)
            
            # Keep Vision Debug window responsive during movement
            if node.latest_debug_view is not None:
                cv2.imshow("VLM Vision Debug", node.latest_debug_view)
            cv2.waitKey(1)

    except OffboardError as error:
        print(f"Offboard failed: {error._result.result}")
        return

    print("Starting Offboard - Line Following...")

    mission_active = True
    qr_handled = False
    qr_cooldown = 0
    nav_state = "FOLLOW_LINE" # FOLLOW_LINE, GO_TO_TARGET
    nav_target = None # (N, E, D, Yaw)
    
    # --- MISSION CONFIGURATION ---
    ASSIGNED_TARGET = 1  # 1, 2, 3, or 4
    # -----------------------------
    
    print(f"Mission in progress. Assigned Target: {ASSIGNED_TARGET}")
    
    iteration = 0
    while mission_active:
        forward_vel = 0.2
        # Smooth yaw rate: lower gain for better stability, or P-control
        yaw_rate = -node.line_offset * 30.0
        
        if iteration % 20 == 0:
            async for pos in drone.telemetry.position():
                current_alt = pos.relative_altitude_m
                break
            
            async for p_check in drone.telemetry.position_velocity_ned():
                cn = p_check.position.north_m
                ce = p_check.position.east_m
                print(f"  [Status] N:{cn:.1f} E:{ce:.1f} Alt: {current_alt:.2f}m | Offset: {node.line_offset:.2f}")
                
                # Active Altitude correction for Velocity mode
                if current_alt < 1.8: down_vel = -0.2
                elif current_alt > 2.2: down_vel = 0.2
                else: down_vel = 0.0
                break
        
        if node.qr_data and not qr_handled and qr_cooldown <= 0:
            print(f"!!! QR Detected: {node.qr_data}")
            # Format: D1,D2,D3,D4,T (e.g., "N,E,E,S,0" or "S,W,N,W,3")
            parts = node.qr_data.split(',')
            
            if len(parts) >= 5:
                # Check 5th element for destination arrival
                try:
                    current_location_id = int(parts[4].strip())
                    if current_location_id == ASSIGNED_TARGET:
                        print(f"!!! TARGET {ASSIGNED_TARGET} REACHED !!!")
                        mission_active = False # Trigger landing
                        break
                except ValueError:
                    pass

                # If not at destination, get direction for our assigned target
                instruction = parts[ASSIGNED_TARGET - 1].strip()
                print(f"Instruction for Target {ASSIGNED_TARGET}: {instruction}")
                
                # Get current position for coordinated jump
                async for pos_nav in drone.telemetry.position_velocity_ned():
                    curr_n = pos_nav.position.north_m
                    curr_e = pos_nav.position.east_m
                    
                    # Mapping N,S,E,W to MAVSDK NED axes:
                    # N: +North (+X), S: -North (-X), E: +East (+Y), W: -East (-Y)
                    move_dist = 4.5 # Jump over intersection
                    if instruction == 'N': nav_target = (curr_n + move_dist, curr_e, -2.0, 0.0)
                    elif instruction == 'S': nav_target = (curr_n - move_dist, curr_e, -2.0, 180.0)
                    elif instruction == 'E': nav_target = (curr_n, curr_e + move_dist, -2.0, 90.0)
                    elif instruction == 'W': nav_target = (curr_n, curr_e - move_dist, -2.0, 270.0)
                    else:
                        print(f"Unknown instruction '{instruction}', skipping.")
                        nav_target = None
                    break
                
                if nav_target:
                    print(f"Transitioning to GO_TO_TARGET: {nav_target}")
                    nav_state = "GO_TO_TARGET"
                    qr_handled = True
                    qr_cooldown = 100 # ~5s cooldown
            
        if nav_state == "FOLLOW_LINE":
            if qr_cooldown > 0: qr_cooldown -= 1
            await drone.offboard.set_velocity_body(VelocityBodyYawspeed(forward_vel, 0, down_vel, yaw_rate))
        elif nav_state == "GO_TO_TARGET":
            await drone.offboard.set_position_ned(PositionNedYaw(nav_target[0], nav_target[1], nav_target[2], nav_target[3]))
            
            # Check if reached
            async for p in drone.telemetry.position_velocity_ned():
                dist = np.sqrt((p.position.north_m - nav_target[0])**2 + (p.position.east_m - nav_target[1])**2)
                if dist < 0.6:
                    print("Jump target reached. Resuming line following...")
                    nav_state = "FOLLOW_LINE"
                    node.line_offset = 0.0
                    node.qr_data = None
                    qr_handled = False
                break
        
        # Display GUI in main thread
        if node.latest_debug_view is not None:
            cv2.imshow("VLM Vision Debug", node.latest_debug_view)
        else:
            # Show a placeholder if no image received yet
            placeholder = np.zeros((480, 640, 3), dtype=np.uint8)
            cv2.putText(placeholder, "Waiting for camera...", (150, 240),
                        cv2.FONT_HERSHEY_SIMPLEX, 1, (255, 255, 255), 2)
            cv2.imshow("VLM Vision Debug", placeholder)
        
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

        await asyncio.sleep(0.05) # Faster control loop
        iteration += 1

    print("Mission complete. Landing...")
    await drone.offboard.stop()
    await drone.action.land()
    
    cv2.destroyAllWindows()
    rclpy.shutdown()

if __name__ == "__main__":
    asyncio.run(run_mission())
