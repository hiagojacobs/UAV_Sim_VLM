#!/usr/bin/python3
"""
vlm_preplanner_node.py — VLM Pre-race Arena Scanner (Idea 5: Pre-planner).

The drone performs an autonomous 360° slow rotation at a configurable scan
altitude while the VLM analyses each forward-camera frame.  After completing
the full rotation, a text-only Ollama call synthesises all observations into
a structured RacePlan that is published as JSON on /vlm/vlm/race_plan.

State machine:
  IDLE → WAIT_FCU → WAIT_POS → EKF_STAB → ARMING → ARM_STABILITY
       → STREAM_OFFBOARD → SWITCH_OFFBOARD → CLIMBING → SCANNING
       → SYNTHESIZING → PLAN_READY → RETURNING_HOME → LANDING → IDLE

SCANNING sub-phases (within a single state):
  'rotating'  — publish yaw setpoint for the next heading, wait for alignment
  'observing' — launch VLM daemon thread for the current heading
  'wait_vlm'  — block further steps until VLM thread completes

The race plan is also saved to /tmp/vlm_race_plan.json for offline use.
"""

import json
import math
import threading
import time
from enum import Enum, auto
from typing import List, Optional

import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String

from vlm_copilot.mavros_ctrl  import MavrosController
from vlm_copilot.node_logger  import NodeLogger
from vlm_copilot.race_plan    import (GateObservation, RacePlan,
                                   build_scan_prompt, synthesise_plan)
from vlm_copilot.vlm_client   import call_ollama_raw, encode_image

_log = NodeLogger("PrePlanner", "orange")


# ---------------------------------------------------------------------------
# Pre-planner states
# ---------------------------------------------------------------------------

class PrePlanState(Enum):
    IDLE             = auto()
    WAIT_FCU         = auto()
    WAIT_POS         = auto()
    EKF_STAB         = auto()
    ARMING           = auto()
    ARM_STABILITY    = auto()
    STREAM_OFFBOARD  = auto()
    SWITCH_OFFBOARD  = auto()
    CLIMBING         = auto()
    SCANNING         = auto()
    SYNTHESIZING     = auto()
    PLAN_READY       = auto()
    RETURNING_HOME   = auto()
    LANDING          = auto()


# ---------------------------------------------------------------------------
# Node
# ---------------------------------------------------------------------------

class VlmPrePlannerNode(Node):

    def __init__(self):
        super().__init__('vlm_preplanner_node')
        self._declare_params()

        # ---- Infrastructure ----
        self._mavros = MavrosController(
            self,
            namespace  = self._p('mavros_namespace'),
            frame_id   = self._p('setpoint_frame_id'),
            rc_safety  = False,
            use_mavros = True,
        )

        # ---- Camera subscription ----
        cam_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST, depth=1)
        self._cam_lock    = threading.Lock()
        self._fwd_frame   = None
        self._bridge      = CvBridge()
        self.create_subscription(
            Image, self._p('camera_topic'), self._cam_cb, cam_qos)

        # ---- Publishers ----
        self._plan_pub    = self.create_publisher(String, '/vlm/vlm/race_plan',   10)
        self._status_pub  = self.create_publisher(Bool,   '/vlm/vlm/preplan_active', 10)
        self._step_pub    = self.create_publisher(String, '/vlm/vlm/scan_status', 10)

        # ---- State machine ----
        self.state          = PrePlanState.IDLE
        self._state_t       = self.get_clock().now()
        self._home_xy       = None               # (x, y) saved at arm time

        # ---- Scan bookkeeping ----
        self._n_steps            = self._p('scan_steps')   # e.g. 8 → 45° each
        self._scan_step          = 0
        self._scan_phase         = 'rotating'              # 'rotating'|'observing'|'wait_vlm'
        self._scan_start_yaw     = 0.0                     # yaw at scan entry
        self._scan_observations: List[GateObservation] = []
        self._scan_rotate_deadline = 0.0
        self._scan_vlm_done      = False
        self._scan_vlm_obs: Optional[GateObservation] = None

        # ---- Synthesis bookkeeping ----
        self._synth_done     = False
        self._synth_plan: Optional[RacePlan] = None
        self._synth_thread   = None

        # ---- 10 Hz state machine timer ----
        self.create_timer(0.1, self._loop)

        _log.info(
            f"VLM Pre-planner ready  "
            f"model={self._p('vlm_model')}  "
            f"scan_steps={self._n_steps}  "
            f"scan_alt={self._p('scan_altitude'):.1f} m"
        )

        if self._p('auto_start'):
            self._go(PrePlanState.WAIT_FCU)

    # ====================================================================
    # Parameters
    # ====================================================================

    def _declare_params(self):
        p = self.declare_parameter
        p('mavros_namespace',          '/mavros')
        p('setpoint_frame_id',         'map')
        p('auto_start',                True)
        p('scan_altitude',             2.5)          # metres AGL for scan orbit
        p('ekf_stabilization_seconds', 12.0)
        p('pose_timeout_seconds',      5.0)
        p('landed_altitude_threshold', 0.15)
        p('scan_steps',                8)            # number of rotation stops (360/n degrees each)
        p('scan_yaw_tolerance_deg',    6.0)          # degrees — acceptable alignment error
        p('scan_yaw_timeout_sec',      8.0)          # max wait per rotation step
        p('vlm_model',                 'llama3.2-vision:11b')
        p('ollama_url',                'http://localhost:11434')
        p('vlm_timeout_sec',           45.0)
        p('vlm_image_quality',         75)
        p('vlm_image_max_width',       640)
        p('camera_topic',              '/camera/forward/image_raw')
        p('plan_hold_sec',             15.0)         # seconds to stay in PLAN_READY before landing
        p('save_plan_path',            '/tmp/vlm_race_plan.json')

    def _p(self, name):
        return self.get_parameter(name).value

    # ====================================================================
    # Camera callback
    # ====================================================================

    def _cam_cb(self, msg: Image):
        try:
            frame = self._bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception:
            return
        with self._cam_lock:
            self._fwd_frame = frame

    # ====================================================================
    # State machine — 10 Hz
    # ====================================================================

    def _loop(self):
        self._status_pub.publish(Bool(data=(self.state != PrePlanState.IDLE)))

        duration = (self.get_clock().now() - self._state_t).nanoseconds / 1e9

        # Safety: abort on prolonged pose loss during flight
        if self.state not in (PrePlanState.IDLE, PrePlanState.WAIT_FCU,
                               PrePlanState.WAIT_POS, PrePlanState.EKF_STAB,
                               PrePlanState.ARMING, PrePlanState.LANDING):
            if self._mavros.pose_age > self._p('pose_timeout_seconds'):
                _log.error(
                    "[Pre-planner] Pose timeout — emergency land", throttle=5.0)
                self._go(PrePlanState.LANDING)
                return

        match self.state:
            case PrePlanState.IDLE:             self._s_idle(duration)
            case PrePlanState.WAIT_FCU:         self._s_wait_fcu(duration)
            case PrePlanState.WAIT_POS:         self._s_wait_pos(duration)
            case PrePlanState.EKF_STAB:         self._s_ekf_stab(duration)
            case PrePlanState.ARMING:           self._s_arming(duration)
            case PrePlanState.ARM_STABILITY:    self._s_arm_stability(duration)
            case PrePlanState.STREAM_OFFBOARD:  self._s_stream_offboard(duration)
            case PrePlanState.SWITCH_OFFBOARD:  self._s_switch_offboard(duration)
            case PrePlanState.CLIMBING:         self._s_climbing(duration)
            case PrePlanState.SCANNING:         self._s_scanning(duration)
            case PrePlanState.SYNTHESIZING:     self._s_synthesizing(duration)
            case PrePlanState.PLAN_READY:       self._s_plan_ready(duration)
            case PrePlanState.RETURNING_HOME:   self._s_returning_home(duration)
            case PrePlanState.LANDING:          self._s_landing(duration)

    # ====================================================================
    # State handlers
    # ====================================================================

    def _s_idle(self, _dt):
        pass

    def _s_wait_fcu(self, _dt):
        if self._mavros.is_connected:
            _log.info("[Pre-planner] FCU connected")
            self._go(PrePlanState.WAIT_POS)

    def _s_wait_pos(self, _dt):
        if self._mavros.has_valid_position:
            _log.info("[Pre-planner] Position valid")
            self._go(PrePlanState.EKF_STAB)

    def _s_ekf_stab(self, dt):
        self._mavros.set_hold_setpoint()
        if dt >= self._p('ekf_stabilization_seconds'):
            _log.info("[Pre-planner] EKF stabilised — arming")
            self._go(PrePlanState.ARMING)

    def _s_arming(self, _dt):
        self._mavros.set_hold_setpoint()
        self._mavros.arm()
        if self._mavros.is_armed:
            self._mavros.save_takeoff_yaw()
            self._home_xy = (self._mavros.pose_x, self._mavros.pose_y)
            _log.info(
                f"[Pre-planner] Armed  home=({self._home_xy[0]:.2f},{self._home_xy[1]:.2f})")
            self._go(PrePlanState.ARM_STABILITY)

    def _s_arm_stability(self, dt):
        self._mavros.set_hold_setpoint()
        if dt >= 1.5:
            self._go(PrePlanState.STREAM_OFFBOARD)

    def _s_stream_offboard(self, dt):
        self._mavros.set_takeoff_setpoint(self._p('scan_altitude'))
        self._mavros.stream_setpoints()
        if dt >= 2.0:
            self._go(PrePlanState.SWITCH_OFFBOARD)

    def _s_switch_offboard(self, dt):
        self._mavros.set_takeoff_setpoint(self._p('scan_altitude'))
        if self._mavros.mode != 'OFFBOARD':
            self._mavros.set_mode('OFFBOARD')
        if self._mavros.mode == 'OFFBOARD' and dt >= 0.5:
            _log.info("[Pre-planner] OFFBOARD — climbing")
            self._go(PrePlanState.CLIMBING)

    def _s_climbing(self, dt):
        self._mavros.set_takeoff_setpoint(self._p('scan_altitude'))
        target_z = self._p('scan_altitude')
        if abs(self._mavros.pose_z - target_z) < 0.25 and dt >= 3.0:
            _log.info(
                f"[Pre-planner] Scan altitude reached ({self._mavros.pose_z:.2f} m) — starting scan")
            self._scan_start_yaw = self._mavros.yaw
            self._scan_step      = 0
            self._scan_phase     = 'rotating'
            self._scan_observations.clear()
            self._mavros.set_heading(self._scan_start_yaw)
            self._go(PrePlanState.SCANNING)

    def _s_scanning(self, _dt):
        total    = self._n_steps
        step_rad = (2.0 * math.pi) / total

        if self._scan_phase == 'rotating':
            target_yaw = self._scan_start_yaw + self._scan_step * step_rad
            self._mavros.set_heading(target_yaw)
            yaw_err = abs(_angle_diff(self._mavros.yaw, target_yaw))

            if self._scan_rotate_deadline == 0.0:
                self._scan_rotate_deadline = (
                    time.monotonic() + self._p('scan_yaw_timeout_sec'))

            heading_deg = math.degrees(target_yaw) % 360.0
            self._pub_scan_status(
                f"Step {self._scan_step+1}/{total}  "
                f"rotating → {heading_deg:.0f}°  err={math.degrees(yaw_err):.1f}°")

            aligned  = yaw_err < math.radians(self._p('scan_yaw_tolerance_deg'))
            timed_out = time.monotonic() > self._scan_rotate_deadline

            if aligned or timed_out:
                if timed_out and not aligned:
                    _log.warn(
                        f"[Scan] Step {self._scan_step} yaw timeout — proceeding anyway")
                self._scan_rotate_deadline = 0.0
                self._scan_phase = 'observing'

        elif self._scan_phase == 'observing':
            heading_deg = math.degrees(
                self._scan_start_yaw + self._scan_step * step_rad) % 360.0
            self._pub_scan_status(
                f"Step {self._scan_step+1}/{total}  "
                f"heading={heading_deg:.0f}° — calling VLM")
            with self._cam_lock:
                frame = self._fwd_frame
            if frame is None:
                return
            frame = frame.copy()

            self._scan_vlm_done = False
            self._scan_vlm_obs  = None
            step   = self._scan_step
            alt    = self._mavros.pose_z
            prompt = build_scan_prompt(
                step=step + 1,
                total_steps=total,
                alt=alt,
                heading_deg=heading_deg,
            )
            threading.Thread(
                target=self._vlm_scan_worker,
                args=(frame, prompt, step, heading_deg),
                daemon=True,
            ).start()
            self._scan_phase = 'wait_vlm'

        elif self._scan_phase == 'wait_vlm':
            self._pub_scan_status(
                f"Step {self._scan_step+1}/{self._n_steps}  waiting for VLM…")

            if not self._scan_vlm_done:
                return

            if self._scan_vlm_obs is not None:
                self._scan_observations.append(self._scan_vlm_obs)
                _log.info(
                    f"[Scan] step={self._scan_step+1}  "
                    f"gate={self._scan_vlm_obs.gate_visible}  "
                    f"type={self._scan_vlm_obs.gate_type}  "
                    f"notes={self._scan_vlm_obs.notes}")

            self._scan_step += 1
            if self._scan_step >= self._n_steps:
                _log.info(
                    f"[Pre-planner] Scan complete — "
                    f"{len(self._scan_observations)} observations captured")
                self._go(PrePlanState.SYNTHESIZING)
            else:
                self._scan_phase = 'rotating'

    def _s_synthesizing(self, dt):
        if not self._synth_thread or not self._synth_thread.is_alive():
            if self._synth_done:
                plan = self._synth_plan
                plan_json = plan.to_json() if plan else "{}"
                _log.info(
                    f"[Pre-planner] Synthesis done — "
                    f"direction={getattr(plan, 'track_direction', '?')}  "
                    f"gates={len(getattr(plan, 'gates_detected', []))}")
                self._plan_pub.publish(String(data=plan_json))
                try:
                    with open(self._p('save_plan_path'), 'w') as f:
                        f.write(plan_json)
                    _log.info(
                        f"[Pre-planner] Plan saved → {self._p('save_plan_path')}")
                except OSError as exc:
                    _log.warn(f"[Pre-planner] Could not save plan: {exc}")
                self._go(PrePlanState.PLAN_READY)
            else:
                self._pub_scan_status("Synthesising observations — calling VLM (text-only)…")
                self._synth_done = False
                self._synth_plan  = None
                self._synth_thread = threading.Thread(
                    target=self._synthesis_worker,
                    daemon=True,
                )
                self._synth_thread.start()

    def _s_plan_ready(self, dt):
        # Republish plan every 5 s while waiting
        if int(dt * 10) % 50 == 0:
            plan = self._synth_plan
            if plan:
                self._plan_pub.publish(String(data=plan.to_json()))
        self._pub_scan_status("PLAN READY — returning home before landing")
        if dt >= self._p('plan_hold_sec'):
            self._go(PrePlanState.RETURNING_HOME)

    def _s_returning_home(self, dt):
        if self._home_xy is None:
            self._go(PrePlanState.LANDING)
            return
        hx, hy = self._home_xy
        self._mavros.set_position_setpoint(
            hx, hy, self._p('scan_altitude'))
        dist = math.hypot(self._mavros.pose_x - hx,
                          self._mavros.pose_y - hy)
        if dist < 0.5 and dt >= 2.0:
            _log.info("[Pre-planner] Over home — initiating land")
            self._go(PrePlanState.LANDING)

    def _s_landing(self, dt):
        self._mavros.set_mode('AUTO.LAND')
        if (self._mavros.pose_z < self._p('landed_altitude_threshold')
                and dt >= 3.0):
            _log.info("[Pre-planner] Landed — mission complete")
            self._mavros.disarm()
            self._mavros.stop_stream()
            self._go(PrePlanState.IDLE)

    # ====================================================================
    # VLM worker threads
    # ====================================================================

    def _vlm_scan_worker(
        self,
        frame,
        prompt: str,
        step: int,
        heading_deg: float,
    ):
        """Run one VLM scan call and store the GateObservation."""
        log = _log
        obs = None
        try:
            image_b64 = encode_image(
                frame,
                max_width=self._p('vlm_image_max_width'),
                quality=self._p('vlm_image_quality'),
            )
            data = call_ollama_raw(
                url       = self._p('ollama_url'),
                model     = self._p('vlm_model'),
                prompt    = prompt,
                image_b64 = image_b64,
                timeout   = self._p('vlm_timeout_sec'),
            )
            obs = GateObservation(
                scan_step            = step,
                heading_deg          = heading_deg,
                gate_visible         = bool(data.get('gate_visible', False)),
                gate_type            = str(data.get('gate_type', 'none')),
                gate_bearing_rel_deg = float(data.get('gate_bearing_rel_deg', 0.0)),
                gate_distance_est_m  = float(data.get('gate_distance_est_m', 0.0)),
                track_direction_hint = str(data.get('track_direction_hint', 'unknown')),
                confidence           = float(max(0.0, min(1.0, data.get('confidence', 0.0)))),
                notes                = str(data.get('notes', ''))[:200],
            )
        except Exception as exc:
            log.warn(f"[Scan VLM] step={step} error: {exc}")
            obs = GateObservation(
                scan_step=step, heading_deg=heading_deg, gate_visible=False,
                gate_type='none', gate_bearing_rel_deg=0.0,
                gate_distance_est_m=0.0, track_direction_hint='unknown',
                confidence=0.0, notes=f"VLM error: {exc}",
            )
        finally:
            self._scan_vlm_obs  = obs
            self._scan_vlm_done = True

    def _synthesis_worker(self):
        """Run the text-only synthesis Ollama call in a daemon thread."""
        log = _log
        log.info("[Pre-planner] Synthesis VLM call started (text-only)…")
        plan = synthesise_plan(
            self._scan_observations,
            url     = self._p('ollama_url'),
            model   = self._p('vlm_model'),
            alt     = self._p('scan_altitude'),
            timeout = self._p('vlm_timeout_sec') * 2.0,
        )
        if plan is None:
            log.warn("[Pre-planner] Synthesis failed — building fallback plan")
            plan = _fallback_plan(self._scan_observations, self._p('scan_altitude'))
        self._synth_plan = plan
        self._synth_done = True

    # ====================================================================
    # Helpers
    # ====================================================================

    def _go(self, new_state: PrePlanState):
        _log.state(self.state.name, new_state.name)
        self.state    = new_state
        self._state_t = self.get_clock().now()

    def _pub_scan_status(self, text: str):
        self._step_pub.publish(String(data=text))


# ---------------------------------------------------------------------------
# Module-level helpers
# ---------------------------------------------------------------------------

def _angle_diff(a: float, b: float) -> float:
    """Signed angular difference a − b, wrapped to (−π, π]."""
    d = (a - b) % (2 * math.pi)
    if d > math.pi:
        d -= 2 * math.pi
    return d


def _fallback_plan(
    observations: List[GateObservation],
    alt: float,
) -> RacePlan:
    """Build a minimal RacePlan from raw observations when synthesis fails."""
    from dataclasses import asdict
    gates = [
        {"heading_deg": o.heading_deg, "type": o.gate_type,
         "priority_order": i + 1}
        for i, o in enumerate(observations)
        if o.gate_visible
    ]
    return RacePlan(
        timestamp_sec     = time.time(),
        scan_quality      = "poor",
        gates_detected    = gates,
        track_direction   = "unknown",
        recommended_speed = 0.4,
        critical_notes    = "Fallback plan — synthesis VLM call failed.",
        raw_observations  = [asdict(o) for o in observations],
    )


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def main(args=None):
    rclpy.init(args=args)
    node = VlmPrePlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
