"""
mavros_ctrl.py — MAVROS communication layer.

Responsible for:
  - All ROS pub/sub/service-client objects related to the FCU.
  - Tracking drone state (mode, armed, pose, battery, RC channels).
  - Publishing position setpoints at a configurable rate.
  - Arm / disarm / mode-switch helpers.
  - EKF GPS origin broadcast.

The node reference is only used to create ROS entities; no mission logic lives
here.
"""

import math
import time
from typing import Optional

from geometry_msgs.msg import PoseStamped, Quaternion
from geographic_msgs.msg import GeoPointStamped
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import BatteryState

try:
    from mavros_msgs.msg import RCIn, State
    from mavros_msgs.srv import CommandBool, SetMode
    _MAVROS_OK = True
except ImportError:
    _MAVROS_OK = False

_IDENTITY_QUAT = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
_BE_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    history=QoSHistoryPolicy.KEEP_LAST, depth=10)
_REL_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.RELIABLE,
    history=QoSHistoryPolicy.KEEP_LAST, depth=10)


class MavrosController:
    """Encapsulates every interaction with the PX4 flight controller via MAVROS.

    Exposes clean properties and methods to the mission state machine; the
    state machine never touches ROS pub/sub objects directly.
    """

    def __init__(
        self,
        node: Node,
        *,
        namespace:    str  = "/mavros",
        frame_id:     str  = "map",
        rc_safety:    bool = False,
        rc_land_ch:   int  = 7,
        rc_pwm_thr:   int  = 1500,
        use_mavros:   bool = True,
    ):
        self._node      = node
        self._ns        = namespace
        self._frame_id  = frame_id
        self._rc_safety = rc_safety
        self._rc_land_ch = rc_land_ch
        self._rc_pwm_thr = rc_pwm_thr

        # ---- Tracked state ----
        self._drone_state: "State | None" = None
        self._current_pose = PoseStamped()
        self._pose_x = self._pose_y = self._pose_z = 0.0
        self._last_pose_time: float = 0.0
        self._last_valid_quat = _IDENTITY_QUAT
        self._battery_voltage: float = 0.0
        self._rc_channels: list = []
        self._takeoff_yaw: float = 0.0

        # ---- Setpoint state ----
        self._target = PoseStamped()
        self._setpoint_timer = None
        self._desired_yaw: Optional[float] = None   # None → use current orientation

        # ---- Publishers ----
        self._setpoint_pub = node.create_publisher(
            PoseStamped, f"{namespace}/setpoint_position/local", 10)
        self._gp_origin_pub = node.create_publisher(
            GeoPointStamped, f"{namespace}/global_position/set_gp_origin", 10)

        # ---- Subscribers ----
        if _MAVROS_OK:
            node.create_subscription(
                State, f"{namespace}/state", self._state_cb, _BE_QOS)
        node.create_subscription(
            PoseStamped, f"{namespace}/local_position/pose",
            self._pose_cb, _BE_QOS)
        node.create_subscription(
            BatteryState, f"{namespace}/battery", self._battery_cb, _BE_QOS)
        if rc_safety and _MAVROS_OK:
            node.create_subscription(
                RCIn, f"{namespace}/rc/in", self._rc_in_cb, _BE_QOS)

        # ---- Service clients ----
        self._arm_client  = None
        self._mode_client = None
        if use_mavros and _MAVROS_OK:
            self._arm_client  = node.create_client(
                CommandBool, f"{namespace}/cmd/arming")
            self._mode_client = node.create_client(
                SetMode, f"{namespace}/set_mode")

    # ---------------------------------------------------------------- Properties

    @property
    def is_connected(self) -> bool:
        return self._drone_state is not None and self._drone_state.connected

    @property
    def is_armed(self) -> bool:
        return self._drone_state is not None and self._drone_state.armed

    @property
    def mode(self) -> str:
        return getattr(self._drone_state, "mode", "") if self._drone_state else ""

    @property
    def pose_x(self) -> float: return self._pose_x
    @property
    def pose_y(self) -> float: return self._pose_y
    @property
    def pose_z(self) -> float: return self._pose_z

    @property
    def yaw(self) -> float:
        """Current heading in radians (ENU frame)."""
        q = self._current_pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny, cosy)

    @property
    def battery_voltage(self) -> float:
        return self._battery_voltage

    @property
    def pose_age(self) -> float:
        """Seconds since the last local_position/pose message."""
        if self._last_pose_time == 0.0:
            return float("inf")
        return time.time() - self._last_pose_time

    @property
    def rc_land_triggered(self) -> bool:
        if not self._rc_safety or not self._rc_channels:
            return False
        idx = self._rc_land_ch - 1
        return (0 <= idx < len(self._rc_channels)
                and self._rc_channels[idx] > self._rc_pwm_thr)

    @property
    def valid_orientation(self) -> Quaternion:
        q = self._current_pose.pose.orientation
        x = getattr(q, "x", 0.0) or 0.0
        y = getattr(q, "y", 0.0) or 0.0
        z = getattr(q, "z", 0.0) or 0.0
        w = getattr(q, "w", 1.0) or 1.0
        if not all(math.isfinite(v) for v in (x, y, z, w)):
            return self._last_valid_quat
        if x*x + y*y + z*z + w*w < 0.01:
            return self._last_valid_quat
        self._last_valid_quat = q
        return q

    @property
    def has_valid_position(self) -> bool:
        p = self._current_pose.pose.position
        return math.isfinite(getattr(p, "x", float("nan"))) or \
               self._current_pose.header.stamp.sec > 0

    # ---------------------------------------------------------- Control methods

    def arm(self) -> None:
        if self._arm_client and self._arm_client.service_is_ready():
            self._arm_client.call_async(CommandBool.Request(value=True))

    def disarm(self) -> None:
        if self._arm_client and self._arm_client.service_is_ready():
            self._arm_client.call_async(CommandBool.Request(value=False))

    def set_mode(self, mode: str) -> None:
        if self._mode_client and self._mode_client.service_is_ready():
            self._mode_client.call_async(SetMode.Request(custom_mode=mode))

    def save_takeoff_yaw(self) -> None:
        """Call once at arm time to record the heading for takeoff setpoint."""
        self._takeoff_yaw = self.yaw

    def set_heading(self, yaw_rad: Optional[float] = None) -> None:
        """Override the yaw in every published setpoint.

        When ``yaw_rad`` is set, ``publish_setpoint`` will use this heading
        instead of the drone's current orientation.  Pass ``None`` to revert
        to the default behaviour (hold current heading).

        Args:
            yaw_rad: Desired heading in radians (ENU frame, 0 = east).
                     ``None`` cancels the override.
        """
        self._desired_yaw = yaw_rad

    # ---------------------------------------------------------- Setpoint API

    def set_hold_setpoint(self) -> None:
        """Setpoint = current position (hold in place)."""
        p = self._current_pose.pose.position
        x = float(getattr(p, "x", 0.0) or 0.0)
        y = float(getattr(p, "y", 0.0) or 0.0)
        z = float(getattr(p, "z", 0.0) or 0.0)
        if not all(math.isfinite(v) for v in (x, y, z)):
            x, y, z = 0.0, 0.0, 0.0
        self._set_target(x, y, z)

    def set_takeoff_setpoint(self, altitude: float) -> None:
        """Setpoint = (current XY, target altitude) with saved takeoff yaw."""
        p = self._current_pose.pose.position
        x = float(getattr(p, "x", 0.0) or 0.0)
        y = float(getattr(p, "y", 0.0) or 0.0)
        if not all(math.isfinite(v) for v in (x, y)):
            x, y = 0.0, 0.0
        yaw = self._takeoff_yaw
        self._target.header.frame_id = self._frame_id
        self._target.pose.position.x = x
        self._target.pose.position.y = y
        self._target.pose.position.z = float(max(0.5, altitude))
        self._target.pose.orientation = Quaternion(
            x=0.0, y=0.0,
            z=float(math.sin(yaw / 2.0)),
            w=float(math.cos(yaw / 2.0)))
        self._node.get_logger().info(
            f"Takeoff setpoint: ({x:.2f}, {y:.2f}, {altitude:.2f} m)")

    def set_position_setpoint(self, x: float, y: float, z: float) -> None:
        """Setpoint = explicit (x, y, z) in the map frame."""
        self._set_target(x, y, z)

    def stream_setpoints(self) -> None:
        """Start a 20 Hz timer that keeps publishing the current setpoint."""
        if self._setpoint_timer is None:
            self._setpoint_timer = self._node.create_timer(
                0.05, self.publish_setpoint)

    def stop_stream(self) -> None:
        """Cancel the setpoint streaming timer."""
        if self._setpoint_timer is not None:
            self._node.destroy_timer(self._setpoint_timer)
            self._setpoint_timer = None

    def publish_setpoint(self) -> None:
        """Publish the current target setpoint once (safe to call at any rate)."""
        if not self._target.header.frame_id:
            return
        p = self._target.pose.position
        if not (math.isfinite(p.x) and math.isfinite(p.y) and math.isfinite(p.z)):
            return
        MAX = 1e6
        p.x = max(-MAX, min(MAX, float(p.x)))
        p.y = max(-MAX, min(MAX, float(p.y)))
        p.z = max(-MAX, min(MAX, float(p.z)))
        if self._desired_yaw is not None:
            yaw = self._desired_yaw
            self._target.pose.orientation = Quaternion(
                x=0.0, y=0.0,
                z=float(math.sin(yaw / 2.0)),
                w=float(math.cos(yaw / 2.0)),
            )
        else:
            self._target.pose.orientation = self.valid_orientation
        self._target.header.stamp = self._node.get_clock().now().to_msg()
        self._setpoint_pub.publish(self._target)

    # ---------------------------------------------------------- EKF origin

    def send_ekf_origin(
        self, *, lat: float, lon: float, alt: float, count: int = 10
    ) -> None:
        """Broadcast a GPS global origin for n seconds (1 msg/s)."""
        self._ekf_lat, self._ekf_lon, self._ekf_alt = lat, lon, alt
        self._ekf_remaining = count
        self._ekf_timer = self._node.create_timer(1.0, self._ekf_tick)

    def _ekf_tick(self) -> None:
        msg = GeoPointStamped()
        msg.header.stamp    = self._node.get_clock().now().to_msg()
        msg.position.latitude  = float(self._ekf_lat)
        msg.position.longitude = float(self._ekf_lon)
        msg.position.altitude  = float(self._ekf_alt)
        self._gp_origin_pub.publish(msg)
        self._ekf_remaining -= 1
        if self._ekf_remaining <= 0:
            self._node.destroy_timer(self._ekf_timer)

    # ---------------------------------------------------------- Internal

    def _set_target(self, x: float, y: float, z: float) -> None:
        self._target.header.frame_id  = self._frame_id
        self._target.pose.position.x  = float(x)
        self._target.pose.position.y  = float(y)
        self._target.pose.position.z  = float(z)
        self._target.pose.orientation = self.valid_orientation

    # ---------------------------------------------------------- Callbacks

    def _state_cb(self, msg) -> None:
        self._drone_state = msg

    def _pose_cb(self, msg: PoseStamped) -> None:
        self._current_pose  = msg
        self._last_pose_time = time.time()
        try:
            p = msg.pose.position
            if math.isfinite(p.x): self._pose_x = float(p.x)
            if math.isfinite(p.y): self._pose_y = float(p.y)
            if math.isfinite(p.z): self._pose_z = float(p.z)
        except (AttributeError, TypeError):
            pass

    def _battery_cb(self, msg: BatteryState) -> None:
        v = msg.voltage
        self._battery_voltage = float(v) if math.isfinite(v) else 0.0

    def _rc_in_cb(self, msg) -> None:
        self._rc_channels = list(msg.channels)
