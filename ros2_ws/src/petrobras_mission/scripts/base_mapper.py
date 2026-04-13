#!/usr/bin/python3
"""
Petrobras Robotics Challenge - Base Mapper Node

Implements Phase 1 autonomous mapping:
  - Generates a serpentine search pattern covering the 8x8m arena
  - Receives base detection centroids from arena_vision
  - Projects pixel detections to world coordinates (pinhole camera model)
  - Clusters detections and confirms base positions
  - Publishes a JSON base map for the mission manager

Per competition rules, base positions are unknown a priori.
This node discovers them autonomously during the mapping phase.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from std_msgs.msg import String, Bool
from geometry_msgs.msg import PoseStamped
import math
import json
import time
import os
from pathlib import Path
from node_logger import NodeLogger

_log = NodeLogger("BaseMapper", "magenta")
log_info = _log.info
log_warn = _log.warn
log_error = _log.error


class BaseCluster:
    """Accumulates detections at a world position using running average."""

    def __init__(self, x, y):
        self.x = x
        self.y = y
        self.count = 1
        self._sum_x = x
        self._sum_y = y
        self.last_seen = time.time()
        self.confirmed = False

    def add_detection(self, x, y):
        self.count += 1
        self._sum_x += x
        self._sum_y += y
        self.x = self._sum_x / self.count
        self.y = self._sum_y / self.count
        self.last_seen = time.time()

    def to_dict(self):
        return {
            'x': round(self.x, 2),
            'y': round(self.y, 2),
            'count': self.count,
            'confirmed': self.confirmed,
        }


class BaseMapperNode(Node):
    def __init__(self):
        super().__init__('base_mapper')

        # Camera model
        self.declare_parameter('camera_hfov_rad', 1.3962)
        self.declare_parameter('camera_axis_flip_u', False)
        self.declare_parameter('camera_axis_flip_v', True)

        # Clustering
        self.declare_parameter('merge_radius', 0.8)
        self.declare_parameter('min_detections_to_confirm', 10)
        self.declare_parameter('expected_base_count', 5)
        self.declare_parameter('mapping_timeout', 180.0)

        # Search pattern
        self.declare_parameter('search_altitude', 2.5)
        self.declare_parameter('search_lane_spacing', 2.0)
        self.declare_parameter('arena_x_min', -3.5)
        self.declare_parameter('arena_x_max', 3.5)
        self.declare_parameter('arena_y_min', -3.5)
        self.declare_parameter('arena_y_max', 3.5)

        # Coastal base (known start position, excluded from mapping results)
        self.declare_parameter('coastal_base_x', -3.0)
        self.declare_parameter('coastal_base_y', -3.25)

        # Persistence: save/load map to share across phases and sessions
        default_map_path = os.path.expanduser('~/petrobras_logs/base_map.json')
        self.declare_parameter('map_file_path', default_map_path)

        self.declare_parameter('mavros_namespace', '/mavros')
        self.declare_parameter('pose_qos_reliable', False)

        ns = self.get_parameter('mavros_namespace').value
        if ns and not ns.startswith('/'):
            ns = '/' + ns

        self._clusters: list[BaseCluster] = []
        self._search_waypoints: list[tuple] = []
        self._current_wp_idx = 0
        self._mapping_active = False
        self._mapping_complete = False
        self._mapping_start_time: float | None = None

        self._pose_x = 0.0
        self._pose_y = 0.0
        self._pose_z = 0.0
        self._current_yaw = 0.0

        # Publishers
        self.base_map_pub = self.create_publisher(
            String, '/petrobras/base_map', 10)
        self.mapping_complete_pub = self.create_publisher(
            Bool, '/petrobras/mapping/complete', 10)
        self.mapping_status_pub = self.create_publisher(
            String, '/petrobras/mapping/status', 10)
        self.nav_command_pub = self.create_publisher(
            String, '/petrobras/nav_command', 10)

        # Subscribers
        pose_reliable = self.get_parameter('pose_qos_reliable').value
        pose_rel = (QoSReliabilityPolicy.RELIABLE if pose_reliable
                    else QoSReliabilityPolicy.BEST_EFFORT)
        qos_pose = QoSProfile(
            reliability=pose_rel,
            history=QoSHistoryPolicy.KEEP_LAST, depth=10)

        self.create_subscription(
            PoseStamped, f'{ns}/local_position/pose', self._pose_cb, qos_pose)
        self.create_subscription(
            String, '/petrobras/vision/base_centroid', self._centroid_cb, 10)
        self.create_subscription(
            String, '/petrobras/phase_command', self._phase_command_cb, 10)
        self.create_subscription(
            Bool, '/petrobras/nav/reached_waypoint', self._waypoint_reached_cb, 10)

        self.create_timer(1.0, self._status_loop)

        self._republish_existing_map()
        log_info('Base Mapper ready')

    # ── Pose ─────────────────────────────────────────────────────────────

    def _pose_cb(self, msg):
        p = msg.pose.position
        if math.isfinite(p.x):
            self._pose_x = p.x
        if math.isfinite(p.y):
            self._pose_y = p.y
        if math.isfinite(p.z):
            self._pose_z = p.z
        q = msg.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self._current_yaw = math.atan2(siny, cosy)

    # ── Phase command ────────────────────────────────────────────────────

    def _phase_command_cb(self, msg):
        cmd = msg.data.strip()
        if cmd == 'MAPPING:START':
            if not self._mapping_active and not self._mapping_complete:
                self._start_mapping()
        elif cmd == 'MAPPING:STOP':
            self._finalize_mapping()

    # ── Search pattern generation ────────────────────────────────────────

    def _generate_search_waypoints(self):
        """Serpentine / lawn-mower pattern covering the arena."""
        x_min = self.get_parameter('arena_x_min').value
        x_max = self.get_parameter('arena_x_max').value
        y_min = self.get_parameter('arena_y_min').value
        y_max = self.get_parameter('arena_y_max').value
        alt = self.get_parameter('search_altitude').value
        spacing = self.get_parameter('search_lane_spacing').value

        waypoints = []
        x = x_min
        forward = True
        while x <= x_max + 0.01:
            if forward:
                waypoints.append((x, y_min, alt))
                waypoints.append((x, y_max, alt))
            else:
                waypoints.append((x, y_max, alt))
                waypoints.append((x, y_min, alt))
            forward = not forward
            x += spacing

        self._search_waypoints = waypoints
        log_info(f'Search pattern: {len(waypoints)} waypoints, '
                 f'spacing={spacing}m, alt={alt}m')

    # ── Mapping lifecycle ────────────────────────────────────────────────

    def _start_mapping(self):
        log_info('Starting autonomous base mapping')
        self._mapping_active = True
        self._mapping_complete = False
        self._mapping_start_time = time.time()
        self._clusters = []
        self._generate_search_waypoints()
        self._current_wp_idx = 0
        self._send_next_waypoint()

    def _send_next_waypoint(self):
        if self._current_wp_idx >= len(self._search_waypoints):
            log_info('Search pattern complete')
            self._finalize_mapping()
            return
        wp = self._search_waypoints[self._current_wp_idx]
        m = String()
        m.data = f'GOTO:{wp[0]:.2f},{wp[1]:.2f},{wp[2]:.2f}'
        self.nav_command_pub.publish(m)
        log_info(f'Search WP {self._current_wp_idx + 1}/'
                 f'{len(self._search_waypoints)}: '
                 f'({wp[0]:.1f}, {wp[1]:.1f}, {wp[2]:.1f})')

    def _waypoint_reached_cb(self, msg):
        if not msg.data or not self._mapping_active:
            return
        self._current_wp_idx += 1
        self._send_next_waypoint()

    def _finalize_mapping(self):
        self._mapping_active = False
        self._mapping_complete = True

        confirmed = self._confirmed_clusters()
        map_data = self._publish_map()
        self._save_map_to_file(map_data)

        m = Bool()
        m.data = True
        self.mapping_complete_pub.publish(m)

        log_info(f'Mapping complete: {len(confirmed)} bases confirmed '
                 f'out of {len(self._clusters)} clusters')
        for i, c in enumerate(confirmed):
            log_info(f'  Base {i + 1}: ({c.x:.2f}, {c.y:.2f}) '
                     f'detections={c.count}')

    # ── Detection processing ─────────────────────────────────────────────

    def _centroid_cb(self, msg):
        """Receive base centroids from arena_vision and project to world."""
        if not self._mapping_active or self._pose_z < 0.5:
            return

        try:
            for det in msg.data.strip().split(';'):
                parts = det.split(',')
                if len(parts) < 5:
                    continue
                cx = float(parts[0])
                cy = float(parts[1])
                img_w = int(parts[3])
                img_h = int(parts[4])

                wx, wy = self._project_to_world(cx, cy, img_w, img_h)

                x_lo = self.get_parameter('arena_x_min').value - 1.0
                x_hi = self.get_parameter('arena_x_max').value + 1.0
                y_lo = self.get_parameter('arena_y_min').value - 1.0
                y_hi = self.get_parameter('arena_y_max').value + 1.0
                if x_lo <= wx <= x_hi and y_lo <= wy <= y_hi:
                    self._add_detection(wx, wy)
        except (ValueError, IndexError) as e:
            log_warn(f'Centroid parse error: {e}')

    def _project_to_world(self, cx, cy, img_w, img_h):
        """Pinhole projection from image pixel to world coordinates.

        Assumes a nadir (straight-down) camera.
        Uses camera_axis_flip_u / _v to handle different camera mountings.
        """
        hfov = self.get_parameter('camera_hfov_rad').value
        h = self._pose_z

        if h < 0.3:
            return self._pose_x, self._pose_y

        half_w = h * math.tan(hfov / 2.0)
        aspect = float(img_h) / float(img_w)
        half_h = half_w * aspect

        nx = (cx - img_w / 2.0) / (img_w / 2.0)
        ny = (cy - img_h / 2.0) / (img_h / 2.0)

        if self.get_parameter('camera_axis_flip_u').value:
            nx = -nx
        if self.get_parameter('camera_axis_flip_v').value:
            ny = -ny

        offset_lateral = nx * half_w
        offset_forward = ny * half_h

        yaw = self._current_yaw
        cos_y = math.cos(yaw)
        sin_y = math.sin(yaw)

        world_x = self._pose_x + offset_forward * cos_y + offset_lateral * sin_y
        world_y = self._pose_y + offset_forward * sin_y - offset_lateral * cos_y

        return world_x, world_y

    # ── Clustering ───────────────────────────────────────────────────────

    def _add_detection(self, wx, wy):
        merge_r = self.get_parameter('merge_radius').value
        min_det = self.get_parameter('min_detections_to_confirm').value

        coastal_x = self.get_parameter('coastal_base_x').value
        coastal_y = self.get_parameter('coastal_base_y').value
        if math.hypot(wx - coastal_x, wy - coastal_y) < 1.5:
            return

        best_cluster = None
        best_dist = float('inf')
        for c in self._clusters:
            d = math.hypot(c.x - wx, c.y - wy)
            if d < best_dist:
                best_dist = d
                best_cluster = c

        if best_cluster and best_dist < merge_r:
            best_cluster.add_detection(wx, wy)
            if best_cluster.count >= min_det and not best_cluster.confirmed:
                best_cluster.confirmed = True
                n = len(self._confirmed_clusters())
                log_info(f'BASE CONFIRMED at ({best_cluster.x:.2f}, '
                         f'{best_cluster.y:.2f}) [{n} total]')
        else:
            self._clusters.append(BaseCluster(wx, wy))

    def _confirmed_clusters(self):
        min_det = self.get_parameter('min_detections_to_confirm').value
        return [c for c in self._clusters if c.count >= min_det]

    # ── Publishing ───────────────────────────────────────────────────────

    def _publish_map(self):
        confirmed = self._confirmed_clusters()
        map_data = {
            'bases': [c.to_dict() for c in confirmed],
            'total_clusters': len(self._clusters),
            'confirmed': len(confirmed),
            'complete': self._mapping_complete,
        }
        m = String()
        m.data = json.dumps(map_data)
        self.base_map_pub.publish(m)
        return map_data

    def _save_map_to_file(self, map_data: dict):
        """Persist the base map to a JSON file for cross-phase/session sharing."""
        fpath = os.path.expanduser(self.get_parameter('map_file_path').value)
        try:
            Path(fpath).parent.mkdir(parents=True, exist_ok=True)
            map_data['timestamp'] = time.strftime('%Y-%m-%dT%H:%M:%S')
            with open(fpath, 'w') as f:
                json.dump(map_data, f, indent=2)
            log_info(f'Base map saved to {fpath}')
        except OSError as e:
            log_error(f'Failed to save map file: {e}')

    def _republish_existing_map(self):
        """On startup, if a map file exists from a previous session, publish it
        so other phases can immediately use the discovered positions."""
        fpath = os.path.expanduser(self.get_parameter('map_file_path').value)
        if not os.path.isfile(fpath):
            return
        try:
            with open(fpath, 'r') as f:
                data = json.load(f)
            bases = data.get('bases', [])
            if not bases:
                return
            m = String()
            m.data = json.dumps(data)
            self.base_map_pub.publish(m)
            log_info(f'Loaded existing map from {fpath}: '
                     f'{len(bases)} bases')
        except (json.JSONDecodeError, OSError) as e:
            log_warn(f'Could not load map file: {e}')

    def _status_loop(self):
        if not self._mapping_active:
            return

        confirmed = self._confirmed_clusters()
        expected = self.get_parameter('expected_base_count').value
        total_wps = max(1, len(self._search_waypoints))
        progress = self._current_wp_idx / total_wps

        m = String()
        m.data = json.dumps({
            'active': True,
            'progress': round(progress, 2),
            'waypoint': f'{self._current_wp_idx}/{total_wps}',
            'clusters': len(self._clusters),
            'confirmed': len(confirmed),
            'expected': expected,
        })
        self.mapping_status_pub.publish(m)

        self._publish_map()

        timeout = self.get_parameter('mapping_timeout').value
        if (self._mapping_start_time
                and time.time() - self._mapping_start_time > timeout):
            log_warn('Mapping timeout reached')
            self._finalize_mapping()


def main(args=None):
    rclpy.init(args=args)
    node = BaseMapperNode()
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
