#!/usr/bin/python3
"""
VLM Challenge 1 - Cone Detector Node
Detects orange traffic cones via HSV color filtering on camera image.
Extracts 3D position from PointCloud2 when available, otherwise estimates
from pixel position and known altitude.
Publishes cone detection status and 3D position for challenge_node.
"""

import struct
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from sensor_msgs.msg import Image, PointCloud2
from std_msgs.msg import Bool
from geometry_msgs.msg import Point, PoseStamped
from cv_bridge import CvBridge
import cv2
import numpy as np
from node_logger import NodeLogger

_log = NodeLogger("ConeDetector", "orange")


class ConeDetectorNode(Node):

    def __init__(self):
        super().__init__('cone_detector_node')

        # --- Parameters ---
        self.declare_parameter('camera_topic', '/camera/forward/image_raw')
        self.declare_parameter('pointcloud_topic', '/camera/depth/points')
        self.declare_parameter('camera_qos_reliable', True)
        self.declare_parameter('publish_debug_image', True)
        self.declare_parameter('detection_rate', 10.0)
        # HSV range for orange traffic cone
        self.declare_parameter('cone_hue_min', 5)
        self.declare_parameter('cone_hue_max', 15)
        self.declare_parameter('cone_sat_min', 100)
        self.declare_parameter('cone_val_min', 100)
        self.declare_parameter('min_contour_radius', 10)
        # Depth estimation fallback
        self.declare_parameter('use_depth_estimation', True)
        self.declare_parameter('known_cone_height', 0.28)
        self.declare_parameter('camera_fov_horizontal', 1.047)

        camera_topic = self.get_parameter('camera_topic').value
        pointcloud_topic = self.get_parameter('pointcloud_topic').value
        cam_reliable = self.get_parameter('camera_qos_reliable').value
        self.publish_debug = self.get_parameter('publish_debug_image').value
        self.detection_rate = self.get_parameter('detection_rate').value
        self.cone_hue_min = self.get_parameter('cone_hue_min').value
        self.cone_hue_max = self.get_parameter('cone_hue_max').value
        self.cone_sat_min = self.get_parameter('cone_sat_min').value
        self.cone_val_min = self.get_parameter('cone_val_min').value
        self.min_contour_radius = self.get_parameter('min_contour_radius').value
        self.use_depth_estimation = self.get_parameter('use_depth_estimation').value
        self.known_cone_height = self.get_parameter('known_cone_height').value
        self.camera_fov_h = self.get_parameter('camera_fov_horizontal').value

        self.bridge = CvBridge()
        self.latest_pointcloud = None
        self.latest_pose = None
        self._last_process_time = 0.0
        self._process_interval = 1.0 / max(1.0, self.detection_rate)
        self._frames_processed = 0
        self._frames_detected = 0
        self._last_cone_position = None  # (x, y, z) for debug overlay

        # QoS
        if cam_reliable:
            cam_qos = QoSProfile(
                reliability=QoSReliabilityPolicy.RELIABLE,
                history=QoSHistoryPolicy.KEEP_LAST, depth=1)
        else:
            cam_qos = QoSProfile(
                reliability=QoSReliabilityPolicy.BEST_EFFORT,
                history=QoSHistoryPolicy.KEEP_LAST, depth=1)

        best_effort_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST, depth=1)

        # Subscribers
        self.create_subscription(Image, camera_topic, self.image_callback, cam_qos)
        self.create_subscription(PointCloud2, pointcloud_topic, self.pointcloud_callback, best_effort_qos)
        self.create_subscription(PoseStamped, '/mavros/local_position/pose', self.pose_callback, best_effort_qos)

        # Publishers
        self.detected_pub = self.create_publisher(Bool, '/vlm/challenge/cone_detected', 10)
        self.position_pub = self.create_publisher(Point, '/vlm/challenge/cone_position', 10)
        self.bearing_pub = self.create_publisher(Point, '/vlm/challenge/cone_bearing', 10)
        if self.publish_debug:
            self.debug_pub = self.create_publisher(Image, '/vlm/challenge/cone_debug_image', 1)

        _log.info(f'Cone detector started: camera={camera_topic}, '
                  f'HSV=[{self.cone_hue_min}-{self.cone_hue_max}], '
                  f'min_radius={self.min_contour_radius}')

    def pointcloud_callback(self, msg: PointCloud2):
        self.latest_pointcloud = msg

    def pose_callback(self, msg: PoseStamped):
        self.latest_pose = msg

    def get_xyz_from_pointcloud(self, u, v):
        """Extract 3D coordinates from PointCloud2 at pixel (u, v)."""
        pc = self.latest_pointcloud
        if pc is None:
            return None

        width = pc.width
        height = pc.height
        if u < 0 or v < 0 or u >= width or v >= height:
            return None

        point_step = pc.point_step
        row_step = pc.row_step
        index = v * row_step + u * point_step

        if index + 16 > len(pc.data):
            return None

        data = pc.data[index:index + 16]
        X, Y, Z, _ = struct.unpack('ffff', data)

        if np.isfinite(X) and np.isfinite(Y) and np.isfinite(Z):
            return (X, Y, Z)
        return None

    def estimate_position_from_pixel(self, cx, cy, img_w, img_h, pixel_height=0):
        """Estimate 3D position from pixel coordinates using drone pose and camera geometry.
        Uses angular size of the detected blob to estimate forward distance (works
        regardless of whether the cone is above or below the camera). Falls back to
        depression-angle method when the cone is clearly below the camera."""
        if self.latest_pose is None:
            return None

        drone_z = self.latest_pose.pose.position.z
        if not math.isfinite(drone_z) or drone_z < 0.1:
            return None

        fov_h = self.camera_fov_h
        fov_v = fov_h * (img_h / img_w)
        focal_px = (img_h / 2.0) / math.tan(fov_v / 2.0)

        forward_dist = None

        # Method 1: angular size (primary - works at any relative height)
        if pixel_height > 3:
            angular_size = 2.0 * math.atan2(pixel_height / 2.0, focal_px)
            if angular_size > 0.001:
                forward_dist = self.known_cone_height / (2.0 * math.tan(angular_size / 2.0))

        # Method 2: depression angle fallback (when cone is clearly below drone)
        if forward_dist is None:
            cone_z = self.known_cone_height / 2.0
            delta_z = drone_z - cone_z
            if delta_z > 0.1:
                offset_y = (cy - img_h / 2.0) / (img_h / 2.0)
                depress_angle = offset_y * (fov_v / 2.0)
                if depress_angle > 0.02:
                    forward_dist = delta_z / math.tan(depress_angle)

        if forward_dist is None or forward_dist < 0.2 or forward_dist > 20.0:
            return None

        # Pixel X: lateral offset angle
        offset_x = (cx - img_w / 2.0) / (img_w / 2.0)
        lateral_angle = offset_x * (fov_h / 2.0)
        lateral_dist = forward_dist * math.tan(lateral_angle)

        # Vertical angle to estimate cone world Z
        offset_y_norm = (cy - img_h / 2.0) / (img_h / 2.0)
        vert_angle = offset_y_norm * (fov_v / 2.0)
        cone_world_z = drone_z - forward_dist * math.tan(vert_angle)

        # Get drone yaw to rotate body-frame distances into world frame
        q = self.latest_pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny, cosy)

        dx = self.latest_pose.pose.position.x
        dy = self.latest_pose.pose.position.y

        # In ENU: X=East, Y=North. Left in camera image = North = +Y.
        # offset_x: cone left in image -> cx < center -> offset_x < 0 -> lateral_dist < 0.
        # We want left in image -> +Y, so use minus on lateral for Y.
        est_x = dx + forward_dist * math.cos(yaw) - lateral_dist * math.sin(yaw)
        est_y = dy + forward_dist * math.sin(yaw) - lateral_dist * math.cos(yaw)

        return (est_x, est_y, max(0.0, cone_world_z))

    def image_callback(self, msg: Image):
        import time
        now = time.time()
        if now - self._last_process_time < self._process_interval:
            return
        self._last_process_time = now

        try:
            frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as e:
            _log.error(f'cv_bridge error: {e}')
            return

        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        lower = np.array([self.cone_hue_min, self.cone_sat_min, self.cone_val_min])
        upper = np.array([self.cone_hue_max, 255, 255])
        mask = cv2.inRange(hsv, lower, upper)

        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        self._frames_processed += 1
        detected = False
        cone_position = None
        orange_pixels = int(cv2.countNonZero(mask))

        if contours:
            c = max(contours, key=cv2.contourArea)
            area = cv2.contourArea(c)
            (cx, cy), radius = cv2.minEnclosingCircle(c)
            center = (int(cx), int(cy))
            radius = int(radius)

            if radius >= self.min_contour_radius:
                detected = True
                self._frames_detected += 1

                img_h, img_w = frame.shape[:2]
                bearing_x = (cx - img_w / 2.0) / (img_w / 2.0)
                bearing_y = (cy - img_h / 2.0) / (img_h / 2.0)
                self.bearing_pub.publish(
                    Point(x=float(bearing_x), y=float(bearing_y), z=float(radius)))

                coords = self.get_xyz_from_pointcloud(center[0], center[1])
                if coords is None and self.use_depth_estimation:
                    _, _, _, bh = cv2.boundingRect(c)
                    coords = self.estimate_position_from_pixel(cx, cy, img_w, img_h, pixel_height=bh)

                if coords is not None:
                    cone_position = Point(x=float(coords[0]), y=float(coords[1]), z=float(coords[2]))
                    self._last_cone_position = (coords[0], coords[1], coords[2])
                    self.position_pub.publish(cone_position)
                    _log.info(f'Cone at ({coords[0]:.2f}, {coords[1]:.2f}, {coords[2]:.2f}) '
                              f'r={radius}px area={area:.0f}', throttle=1.0)
                else:
                    _log.info(f'Cone visible (r={radius}px area={area:.0f} '
                              f'px=({center[0]},{center[1]})) but position estimation failed',
                              throttle=2.0)

                if self.publish_debug:
                    cv2.circle(frame, center, radius, (0, 255, 0), 2)
                    cv2.circle(frame, center, 5, (0, 0, 255), -1)
                    if cone_position is not None:
                        label = f'({cone_position.x:.2f}, {cone_position.y:.2f}, {cone_position.z:.2f})'
                        cv2.putText(frame, label, (center[0] + 10, center[1] - 10),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
                    else:
                        cv2.putText(frame, 'NO 3D', (center[0] + 10, center[1] - 10),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1)
            else:
                _log.info(f'Orange blob too small: r={radius}px (min={self.min_contour_radius}) '
                          f'area={area:.0f} orange_px={orange_pixels}', throttle=3.0)
                if self.publish_debug:
                    cv2.circle(frame, center, radius, (0, 165, 255), 1)
        else:
            _log.info(f'No orange detected: HSV[{self.cone_hue_min}-{self.cone_hue_max}] '
                      f'orange_px={orange_pixels} '
                      f'(det={self._frames_detected}/{self._frames_processed})', throttle=5.0)

        det_msg = Bool(data=detected)
        self.detected_pub.publish(det_msg)

        # Debug overlay with HSV info, detection stats, cone coordinates and drone altitude
        if self.publish_debug:
            try:
                h_img, w_img = frame.shape[:2]
                bar_h = 58
                cv2.rectangle(frame, (0, 0), (w_img, bar_h), (30, 30, 30), -1)
                stats = (f'HSV[{self.cone_hue_min}-{self.cone_hue_max}] '
                         f'OrangePx={orange_pixels} '
                         f'Det={self._frames_detected}/{self._frames_processed}')
                color = (0, 255, 0) if detected else (0, 0, 255)
                cv2.putText(frame, stats, (4, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1)
                if self._last_cone_position is not None:
                    x, y, z = self._last_cone_position
                    coord_text = f'Cone (x={x:.2f}, y={y:.2f}, z={z:.2f})'
                    if not detected:
                        coord_text += ' [last]'
                    cv2.putText(frame, coord_text, (4, 34), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
                else:
                    cv2.putText(frame, 'Cone --', (4, 34), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (128, 128, 128), 1)
                if self.latest_pose is not None:
                    alt = self.latest_pose.pose.position.z
                    alt_text = f'Drone alt={alt:.2f}m'
                    cv2.putText(frame, alt_text, (4, 52), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)
                else:
                    cv2.putText(frame, 'Drone alt=--', (4, 52), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (128, 128, 128), 1)
                self.debug_pub.publish(self.bridge.cv2_to_imgmsg(frame, 'bgr8'))
            except Exception:
                pass


def main(args=None):
    rclpy.init(args=args)
    node = ConeDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
