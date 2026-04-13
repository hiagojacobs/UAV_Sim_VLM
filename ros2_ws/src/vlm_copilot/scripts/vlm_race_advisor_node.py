#!/usr/bin/python3
"""
vlm_race_advisor_node.py — VLM Race Co-Pilot for VLM Autonomous Race.

This node runs ALONGSIDE the existing vlm_race stack.
It publishes steering commands that race_manager_node BLENDS with the
CV PD controller, making the VLM an active participant in navigation.

Decision triggers:

  1. H-GATE DIRECTION (forward camera)
     Publishes: /vlm/vlm/race/gate_mode  ("top_entry" | "bottom_entry")

  2. LINE RECOVERY — numeric (down camera, or dual-cam)
     Publishes: /vlm/vlm/race/line_recovery_cmd  (String, JSON)
       {lateral_speed, yaw_rate, forward_speed, confidence, reasoning}

  3. GATE VALIDATION (forward camera)
     Publishes: /vlm/vlm/race/gate_valid  (Bool)

  4. PAD CONFIRMATION (down camera)
     Publishes: /vlm/vlm/race/pad_confirmed  (Bool)

  5. NAVIGATION STEERING — co-pilot overlay (dual-cam)
     Publishes: /vlm/vlm/race/steering  (String, JSON)
       {yaw_correction, lateral_correction, speed_factor, situation}

  6. RETURN GUIDANCE (dual-cam, during RETURNING_TO_PAD)
     Publishes: /vlm/vlm/race/return_guidance  (String, JSON)
       {heading_correction, lateral_correction, speed_factor,
        line_visible, pad_visible}

Operator instructions via /vlm/vlm/user_prompt are injected into all
VLM prompts when active (managed by UserPromptManager).
"""

import json
import math
import threading
import time

import cv2
import numpy as np
import requests
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from geometry_msgs.msg import PoseStamped, Point
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float64, String

from vlm_copilot.dual_cam      import (compose_dual_frame, crop_gate_roi,
                                     crop_bottom_half)
from vlm_copilot.node_logger   import NodeLogger
from vlm_copilot.race_prompts  import (render_hgate, render_line_recovery,
                                     render_gate_validation,
                                     render_pad_confirmation,
                                     render_navigation_steering,
                                     render_return_guidance,
                                     render_landing_alignment,
                                     render_gate_centering,
                                     render_hgate_traversal,
                                     render_hazard_detection,
                                     render_takeoff_readiness,
                                     render_altitude_advisor,
                                     render_progress_verification,
                                     render_post_race_analysis)
from vlm_copilot.user_prompt   import UserPromptManager
from vlm_copilot.vlm_client    import (call_ollama_raw, call_ollama_streaming,
                                     encode_image, VlmTimeoutError)

_log = NodeLogger("VlmRaceAdvisor", "magenta")

_VALID_GATE_MODES   = {"top_entry", "bottom_entry"}
_VALID_SITUATIONS   = {"straight", "curve_left", "curve_right",
                       "gate_ahead", "unknown"}


class VlmRaceAdvisorNode(Node):

    def __init__(self):
        super().__init__('vlm_race_advisor_node')

        # ── Parameters ────────────────────────────────────────────────
        p = self.declare_parameter
        p('ollama_url',                'http://localhost:11434')
        p('vlm_model',                 'llama3.2-vision:11b')
        p('vlm_timeout_sec',           30.0)
        p('vlm_max_wall_sec',          20.0)
        p('vlm_image_quality',         75)
        p('vlm_image_max_width',       640)
        p('vlm_min_confidence',        0.45)
        # Gate decision
        p('gate_vlm_area_threshold',   5000.0)
        p('gate_vlm_cooldown_sec',     10.0)
        # Line recovery
        p('vlm_line_lost_trigger_sec', 4.0)
        p('line_recovery_cooldown_sec', 6.0)
        # Gate validation
        p('gate_validation_enabled',   True)
        p('gate_validation_area_min',  2000.0)
        p('gate_validation_cooldown_sec', 8.0)
        # Pad confirmation
        p('pad_confirmation_enabled',  True)
        p('pad_confirmation_cooldown_sec', 10.0)
        # Navigation steering (co-pilot overlay)
        p('nav_steering_enabled',      True)
        p('nav_steering_interval_sec', 8.0)
        # Return guidance (during RETURNING_TO_PAD)
        p('return_guidance_enabled',   True)
        p('return_guidance_interval_sec', 6.0)
        # Landing alignment (during LANDING)
        p('landing_alignment_enabled', True)
        p('landing_alignment_interval_sec', 5.0)
        # Gate centering (when approaching a gate)
        p('gate_centering_enabled',    True)
        p('gate_centering_area_min',   4000.0)
        p('gate_centering_cooldown_sec', 6.0)
        # H-gate traversal (during traversal phase)
        p('hgate_traversal_enabled',   True)
        # Hazard detection (periodic safety scan)
        p('hazard_detection_enabled',  True)
        p('hazard_detection_interval_sec', 10.0)
        # Takeoff readiness (one-shot at TAKEOFF→RACING)
        p('takeoff_readiness_enabled', True)
        # Altitude advisor (periodic altitude check)
        p('altitude_advisor_enabled',  True)
        p('altitude_advisor_interval_sec', 15.0)
        # Progress verification (periodic sanity check)
        p('progress_verification_enabled', True)
        p('progress_verification_interval_sec', 30.0)
        # Post-race analysis (one-shot after landing)
        p('post_race_analysis_enabled', True)
        # User prompt TTL
        p('user_prompt_ttl_sec',       60.0)
        # Debug
        p('publish_debug_image',       True)
        p('debug_rate_hz',             2.0)

        def _p(name):
            return self.get_parameter(name).value

        self._url         = _p('ollama_url')
        self._model       = _p('vlm_model')
        self._timeout     = _p('vlm_timeout_sec')
        self._max_wall    = _p('vlm_max_wall_sec')
        self._quality     = _p('vlm_image_quality')
        self._max_w       = _p('vlm_image_max_width')
        self._min_conf    = _p('vlm_min_confidence')
        self._gate_area_thr = _p('gate_vlm_area_threshold')
        self._gate_cd_sec   = _p('gate_vlm_cooldown_sec')
        self._line_trig_sec = _p('vlm_line_lost_trigger_sec')
        self._line_cd_sec   = _p('line_recovery_cooldown_sec')

        self._gv_enabled    = _p('gate_validation_enabled')
        self._gv_area_min   = _p('gate_validation_area_min')
        self._gv_cd_sec     = _p('gate_validation_cooldown_sec')

        self._pad_enabled   = _p('pad_confirmation_enabled')
        self._pad_cd_sec    = _p('pad_confirmation_cooldown_sec')

        self._ns_enabled    = _p('nav_steering_enabled')
        self._ns_interval   = _p('nav_steering_interval_sec')

        self._rg_enabled    = _p('return_guidance_enabled')
        self._rg_interval   = _p('return_guidance_interval_sec')

        self._la_enabled    = _p('landing_alignment_enabled')
        self._la_interval   = _p('landing_alignment_interval_sec')
        self._gc_enabled    = _p('gate_centering_enabled')
        self._gc_area_min   = _p('gate_centering_area_min')
        self._gc_cd_sec     = _p('gate_centering_cooldown_sec')
        self._ht_enabled    = _p('hgate_traversal_enabled')
        self._hz_enabled    = _p('hazard_detection_enabled')
        self._hz_interval   = _p('hazard_detection_interval_sec')
        self._tr_enabled    = _p('takeoff_readiness_enabled')
        self._aa_enabled    = _p('altitude_advisor_enabled')
        self._aa_interval   = _p('altitude_advisor_interval_sec')
        self._pv_enabled    = _p('progress_verification_enabled')
        self._pv_interval   = _p('progress_verification_interval_sec')
        self._pra_enabled   = _p('post_race_analysis_enabled')

        self._pub_debug   = _p('publish_debug_image')
        self._dbg_interval = 1.0 / max(0.1, _p('debug_rate_hz'))

        # ── User prompt manager ──────────────────────────────────────
        self._prompt_mgr = UserPromptManager(
            self, ttl_sec=_p('user_prompt_ttl_sec'))

        # ── Internal state ────────────────────────────────────────────
        self._lock         = threading.Lock()
        self._bridge       = CvBridge()

        self._fwd_frame    = None
        self._dwn_frame    = None

        # Gate direction
        self._gate_detected  = False
        self._gate_area      = 0.0
        self._gate_mode      = "unknown"
        self._gate_conf      = 0.0
        self._gate_last_call = 0.0
        self._gate_busy      = False

        # Line state
        self._line_detected    = False
        self._line_lost_since  = None
        self._line_offset      = 0.0
        self._line_recovery    = "forward"
        self._line_rec_conf    = 0.0
        self._line_last_call   = 0.0
        self._line_busy        = False

        # Gate validation
        self._gv_result       = "pending"
        self._gv_conf         = 0.0
        self._gv_last_call    = 0.0
        self._gv_busy         = False

        # Pad confirmation
        self._pad_detected     = False
        self._pad_result       = "pending"
        self._pad_conf         = 0.0
        self._pad_last_call    = 0.0
        self._pad_busy         = False

        # Navigation steering (co-pilot)
        self._steer_yaw        = 0.0
        self._steer_lateral    = 0.0
        self._steer_speed      = 1.0
        self._steer_situation  = "unknown"
        self._ns_conf          = 0.0
        self._ns_last_call     = 0.0
        self._ns_busy          = False

        # Return guidance
        self._rg_heading       = 0.0
        self._rg_lateral       = 0.0
        self._rg_speed         = 0.4
        self._rg_line_visible  = False
        self._rg_pad_visible   = False
        self._rg_conf          = 0.0
        self._rg_last_call     = 0.0
        self._rg_busy          = False

        # Landing alignment
        self._la_dx            = 0.0
        self._la_dy            = 0.0
        self._la_clear         = True
        self._la_centred       = False
        self._la_conf          = 0.0
        self._la_last_call     = 0.0
        self._la_busy          = False

        # Gate centering
        self._gc_lat           = 0.0
        self._gc_yaw           = 0.0
        self._gc_spd           = 0.6
        self._gc_aligned       = False
        self._gc_conf          = 0.0
        self._gc_last_call     = 0.0
        self._gc_busy          = False
        self._gate_center_x    = 0.0
        self._gate_center_y    = 0.0

        # H-gate traversal
        self._ht_within        = False
        self._ht_heading       = 0.0
        self._ht_speed_adj     = 0.0
        self._ht_cleared       = False
        self._ht_conf          = 0.0
        self._ht_busy          = False
        self._hgate_phase      = 'none'
        self._hgate_mode       = 'bottom_entry'

        # Hazard detection
        self._hz_detected      = False
        self._hz_type          = "none"
        self._hz_estop         = False
        self._hz_slow          = False
        self._hz_conf          = 0.0
        self._hz_last_call     = 0.0
        self._hz_busy          = False

        # Takeoff readiness
        self._tr_done          = False
        self._tr_ready         = True
        self._tr_yaw           = 0.0
        self._tr_busy          = False

        # Altitude advisor
        self._aa_adj           = 0.0
        self._aa_quality       = "good"
        self._aa_conf          = 0.0
        self._aa_last_call     = 0.0
        self._aa_busy          = False

        # Progress verification
        self._pv_on_track      = True
        self._pv_circles       = False
        self._pv_gates_vis     = 0
        self._pv_conf          = 0.0
        self._pv_last_call     = 0.0
        self._pv_busy          = False

        # Post-race analysis
        self._pra_done         = False
        self._pra_busy         = False

        # VLM call stats (for post-race analysis)
        self._vlm_call_count   = 0
        self._vlm_latency_sum  = 0.0
        self._line_lost_count  = 0
        self._max_line_lost    = 0.0
        self._hgate_count      = 0
        self._race_start_time  = 0.0

        # Takeoff position (for return distance calc)
        self._home_x           = 0.0
        self._home_y           = 0.0
        self._drone_x          = 0.0
        self._drone_y          = 0.0
        self._drone_yaw        = 0.0
        self._drone_speed      = 0.0

        # Direction marker (early H-gate trigger)
        self._dir_marker_seen  = False
        self._dir_marker_time  = 0.0

        # Race state
        self._race_state       = "IDLE"
        self._drone_alt        = 0.0
        self._gates_passed     = 0
        self._total_gates      = 5
        self._race_finished    = False

        self._last_reasoning   = ""
        self._last_vlm_source  = ""
        self._last_vlm_time    = 0.0
        self._last_dbg_pub     = 0.0
        self._vlm_ready        = None   # None=loading, True=ok, False=error
        self._vlm_ready_msg    = "loading..."

        # ── QoS ───────────────────────────────────────────────────────
        cam_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST, depth=1)
        best_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST, depth=10)

        # ── Subscribers ───────────────────────────────────────────────
        self.create_subscription(
            Image, '/camera/forward/image_raw', self._fwd_cb, cam_qos)
        self.create_subscription(
            Image, '/camera/down/image_raw', self._dwn_cb, cam_qos)
        self.create_subscription(
            Bool,    '/vlm/race/gate_detected', self._gate_det_cb,  10)
        self.create_subscription(
            Float64, '/vlm/race/gate_area',     self._gate_area_cb, 10)
        self.create_subscription(
            Bool,    '/vlm/vision/line_detected', self._line_det_cb, 10)
        self.create_subscription(
            Float64, '/vlm/vision/line_offset',   self._line_off_cb, 10)
        self.create_subscription(
            Bool,    '/vlm/vision/landing_pad_h_detected',
            self._pad_det_cb, 10)
        self.create_subscription(
            Bool,    '/vlm/vision/direction_marker_detected',
            self._dir_marker_cb, 10)
        self.create_subscription(
            Point,   '/vlm/race/gate_center',     self._gate_center_cb, 10)
        self.create_subscription(
            String,  '/vlm/race/status',          self._status_cb,   10)
        self.create_subscription(
            PoseStamped, '/mavros/local_position/pose',
            self._pose_cb, best_qos)

        # ── Publishers ────────────────────────────────────────────────
        self._gate_mode_pub  = self.create_publisher(
            String,  '/vlm/vlm/race/gate_mode',        10)
        self._gate_conf_pub  = self.create_publisher(
            Float64, '/vlm/vlm/race/gate_confidence',  10)
        self._line_rec_pub   = self.create_publisher(
            String,  '/vlm/vlm/race/line_recovery',    10)
        self._line_cmd_pub   = self.create_publisher(
            String,  '/vlm/vlm/race/line_recovery_cmd', 10)
        self._line_conf_pub  = self.create_publisher(
            Float64, '/vlm/vlm/race/line_confidence',  10)
        self._gate_valid_pub = self.create_publisher(
            Bool,    '/vlm/vlm/race/gate_valid',       10)
        self._pad_conf_pub   = self.create_publisher(
            Bool,    '/vlm/vlm/race/pad_confirmed',    10)
        self._steering_pub   = self.create_publisher(
            String,  '/vlm/vlm/race/steering',         10)
        self._speed_pub      = self.create_publisher(
            Float64, '/vlm/vlm/race/speed_factor',     10)
        self._return_pub     = self.create_publisher(
            String,  '/vlm/vlm/race/return_guidance',  10)
        self._reasoning_pub  = self.create_publisher(
            String,  '/vlm/vlm/race/reasoning',        10)
        self._busy_pub       = self.create_publisher(
            Bool,    '/vlm/vlm/race/busy',             10)
        self._landing_align_pub = self.create_publisher(
            String,  '/vlm/vlm/race/landing_alignment', 10)
        self._gate_center_pub = self.create_publisher(
            String,  '/vlm/vlm/race/gate_centering',   10)
        self._hgate_trav_pub = self.create_publisher(
            String,  '/vlm/vlm/race/hgate_traversal',  10)
        self._hazard_pub     = self.create_publisher(
            String,  '/vlm/vlm/race/hazard',           10)
        self._takeoff_pub    = self.create_publisher(
            String,  '/vlm/vlm/race/takeoff_readiness', 10)
        self._alt_adv_pub    = self.create_publisher(
            String,  '/vlm/vlm/race/altitude_advisor', 10)
        self._progress_pub   = self.create_publisher(
            String,  '/vlm/vlm/race/progress',         10)
        self._analysis_pub   = self.create_publisher(
            String,  '/vlm/vlm/race/post_analysis',    10)
        self._dbg_pub        = self.create_publisher(
            Image,   '/vlm/vlm/race/debug_image',      1)

        # ── Decision timer (2 Hz) ─────────────────────────────────────
        self.create_timer(0.5, self._decision_tick)

        # ── Warmup ────────────────────────────────────────────────────
        threading.Thread(target=self._warmup, daemon=True).start()

        _log.info(
            f"VLM Race Advisor ready  "
            f"model={self._model}  ollama={self._url}")

    # ==================================================================
    #  Camera callbacks
    # ==================================================================

    def _fwd_cb(self, msg: Image):
        try:
            frame = self._bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception:
            return
        with self._lock:
            self._fwd_frame = frame

    def _dwn_cb(self, msg: Image):
        try:
            frame = self._bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception:
            return
        with self._lock:
            self._dwn_frame = frame

    # ==================================================================
    #  Race / vision callbacks
    # ==================================================================

    def _gate_det_cb(self, msg: Bool):
        self._gate_detected = msg.data

    def _gate_area_cb(self, msg: Float64):
        self._gate_area = msg.data

    def _line_det_cb(self, msg: Bool):
        prev = self._line_detected
        self._line_detected = msg.data
        if msg.data:
            self._line_lost_since = None
        elif prev and not msg.data:
            if self._line_lost_since is None:
                self._line_lost_since = time.monotonic()

    def _line_off_cb(self, msg: Float64):
        self._line_offset = msg.data

    def _pad_det_cb(self, msg: Bool):
        self._pad_detected = msg.data

    def _dir_marker_cb(self, msg: Bool):
        if msg.data and not self._dir_marker_seen:
            self._dir_marker_seen = True
            self._dir_marker_time = time.monotonic()

    def _gate_center_cb(self, msg: Point):
        self._gate_center_x = msg.x
        self._gate_center_y = msg.y

    def _pose_cb(self, msg: PoseStamped):
        self._drone_alt = msg.pose.position.z
        self._drone_x = msg.pose.position.x
        self._drone_y = msg.pose.position.y
        q = msg.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self._drone_yaw = math.atan2(siny, cosy)

    def _status_cb(self, msg: String):
        try:
            d = json.loads(msg.data)
            prev_state = self._race_state
            self._race_state    = d.get('state', self._race_state)
            self._drone_alt     = d.get('altitude', self._drone_alt)
            self._gates_passed  = d.get('gates_passed', self._gates_passed)
            self._total_gates   = d.get('total_gates', self._total_gates)
            self._pad_detected  = d.get('pad_detected', self._pad_detected)
            self._race_finished = d.get('race_finished', self._race_finished)
            self._race_start_time = d.get('race_time_s', self._race_start_time)
            hgate_phase = d.get('hgate_phase', self._hgate_phase)
            if hgate_phase != self._hgate_phase:
                self._hgate_phase = hgate_phase
                if hgate_phase == 'traversing':
                    self._hgate_count += 1
            self._hgate_mode = d.get('hgate_mode', self._hgate_mode)
            if prev_state == 'TAKEOFF' and self._race_state == 'RACING':
                self._home_x = self._drone_x
                self._home_y = self._drone_y
                self._tr_done = False
            if prev_state != 'LANDED' and self._race_state == 'LANDED':
                self._pra_done = False
        except Exception:
            pass

    # ==================================================================
    #  Decision tick (2 Hz)
    # ==================================================================

    def _decision_tick(self):
        now = time.monotonic()
        any_busy = (self._gate_busy or self._line_busy or self._gv_busy
                    or self._pad_busy or self._ns_busy or self._rg_busy
                    or self._la_busy or self._gc_busy or self._ht_busy
                    or self._hz_busy or self._tr_busy or self._aa_busy
                    or self._pv_busy or self._pra_busy)
        self._busy_pub.publish(Bool(data=any_busy))

        # Ollama is single-threaded: only ONE VLM call at a time.
        # If anything is already running, skip all triggers this tick.
        if any_busy:
            return

        user_instr = self._prompt_mgr.active_text()

        # Priority order (highest first): gate, line, gateVal, pad,
        # gateCentering, hgateTrav, landing, steering, return,
        # hazard, takeoff, altAdv, progress, postRace.
        # Only the FIRST matching trigger fires per tick.

        # ── P1: H-gate direction (time-critical) ──────────────────
        hgate_early = (
            self._dir_marker_seen
            and (now - self._gate_last_call) > self._gate_cd_sec
            and self._race_state == 'RACING'
        )
        hgate_fallback = (
            not self._dir_marker_seen
            and self._gate_detected
            and self._gate_area >= self._gate_area_thr
            and (now - self._gate_last_call) > self._gate_cd_sec
            and self._race_state == 'RACING'
        )
        if hgate_early or hgate_fallback:
            with self._lock:
                frame = self._fwd_frame
            if frame is not None:
                self._gate_last_call = now
                self._gate_busy = True
                self._dir_marker_seen = False
                trigger = "dir_marker" if hgate_early else "area_fallback"
                _log.info(
                    f"[Gate] VLM decision triggered ({trigger}, "
                    f"area={self._gate_area:.0f} px²)")
                threading.Thread(
                    target=self._gate_worker,
                    args=(frame.copy(), user_instr),
                    daemon=True).start()
                return

        # ── P2: Line recovery (drone is stuck without line) ───────
        if (self._line_lost_since is not None
                and (now - self._line_last_call) > self._line_cd_sec
                and self._race_state == 'RACING'):
            lost_sec = now - self._line_lost_since
            if lost_sec >= self._line_trig_sec:
                with self._lock:
                    fwd = self._fwd_frame
                    dwn = self._dwn_frame
                if dwn is not None:
                    self._line_last_call = now
                    self._line_busy = True
                    dual = None
                    if fwd is not None:
                        try:
                            dual = compose_dual_frame(fwd, dwn)
                        except Exception:
                            dual = None
                    # ROI: when using only down cam, crop bottom half
                    # (line is near drone, top half is mostly irrelevant)
                    if dual is not None:
                        frame = dual
                    else:
                        frame = crop_bottom_half(dwn)
                    _log.info(
                        f"[Line] Recovery VLM triggered "
                        f"(lost {lost_sec:.1f}s  offset={self._line_offset:+.3f}"
                        f"  dual={'Y' if dual is not None else 'N'})")
                    threading.Thread(
                        target=self._line_worker,
                        args=(frame.copy(), lost_sec,
                              self._line_offset, user_instr),
                        daemon=True).start()
                    return

        # ── P3: Gate validation (anti false-positive) ─────────────
        if (self._gv_enabled
                and self._gate_detected
                and self._gate_area >= self._gv_area_min
                and (now - self._gv_last_call) > self._gv_cd_sec
                and self._race_state == 'RACING'):
            with self._lock:
                frame = self._fwd_frame
            if frame is not None:
                self._gv_last_call = now
                self._gv_busy = True
                _log.info(
                    f"[GateVal] Validation triggered "
                    f"(area={self._gate_area:.0f} px²)")
                threading.Thread(
                    target=self._gate_validation_worker,
                    args=(frame.copy(), user_instr),
                    daemon=True).start()
                return

        # ── P4: Pad confirmation ──────────────────────────────────
        if (self._pad_enabled
                and self._pad_detected
                and (now - self._pad_last_call) > self._pad_cd_sec
                and self._race_state in ('RETURNING_TO_PAD', 'LANDING')):
            with self._lock:
                frame = self._dwn_frame
            if frame is not None:
                self._pad_last_call = now
                self._pad_busy = True
                _log.info("[Pad] Confirmation VLM triggered")
                threading.Thread(
                    target=self._pad_worker,
                    args=(frame.copy(), user_instr),
                    daemon=True).start()
                return

        # ── P5: Gate centering (approaching gate) ─────────────────
        if (self._gc_enabled
                and self._gate_detected
                and self._gate_area >= self._gc_area_min
                and (now - self._gc_last_call) > self._gc_cd_sec
                and self._race_state == 'RACING'):
            with self._lock:
                frame = self._fwd_frame
            if frame is not None:
                self._gc_last_call = now
                self._gc_busy = True
                _log.info(f"[GateCenter] VLM triggered (area={self._gate_area:.0f})")
                threading.Thread(
                    target=self._gate_centering_worker,
                    args=(frame.copy(), user_instr),
                    daemon=True).start()
                return

        # ── P6: H-gate traversal ──────────────────────────────────
        if (self._ht_enabled
                and self._hgate_phase == 'traversing'
                and self._race_state == 'RACING'):
            with self._lock:
                frame = self._fwd_frame
            if frame is not None:
                self._ht_busy = True
                _log.info("[HGateTrav] Traversal VLM triggered")
                threading.Thread(
                    target=self._hgate_traversal_worker,
                    args=(frame.copy(),),
                    daemon=True).start()
                return

        # ── P7: Landing alignment ─────────────────────────────────
        if (self._la_enabled
                and (now - self._la_last_call) > self._la_interval
                and self._race_state == 'LANDING'):
            with self._lock:
                frame = self._dwn_frame
            if frame is not None:
                self._la_last_call = now
                self._la_busy = True
                _log.info("[Landing] Alignment VLM triggered")
                threading.Thread(
                    target=self._landing_alignment_worker,
                    args=(frame.copy(), user_instr),
                    daemon=True).start()
                return

        # ── P8: Navigation steering (co-pilot) ────────────────────
        # Warmup: skip first 30s so high-priority triggers get a chance first
        gate_nearby = self._gate_detected and self._gate_area > 1000.0
        if (self._ns_enabled
                and not gate_nearby
                and (now - self._ns_last_call) > self._ns_interval
                and self._race_state == 'RACING'
                and self._race_start_time > 30.0):
            with self._lock:
                fwd = self._fwd_frame
                dwn = self._dwn_frame
            if fwd is not None and dwn is not None:
                try:
                    dual = compose_dual_frame(fwd, dwn)
                except Exception:
                    dual = None
                if dual is not None:
                    self._ns_last_call = now
                    self._ns_busy = True
                    _log.info("[Steering] Navigation VLM triggered")
                    threading.Thread(
                        target=self._steering_worker,
                        args=(dual.copy(), user_instr),
                        daemon=True).start()
                    return

        # ── P9: Return guidance ───────────────────────────────────
        if (self._rg_enabled
                and (now - self._rg_last_call) > self._rg_interval
                and self._race_state == 'RETURNING_TO_PAD'):
            with self._lock:
                fwd = self._fwd_frame
                dwn = self._dwn_frame
            if fwd is not None and dwn is not None:
                try:
                    dual = compose_dual_frame(fwd, dwn)
                except Exception:
                    dual = None
                if dual is not None:
                    self._rg_last_call = now
                    self._rg_busy = True
                    dx = self._home_x - self._drone_x
                    dy = self._home_y - self._drone_y
                    dist = math.sqrt(dx * dx + dy * dy)
                    _log.info(
                        f"[Return] Guidance VLM triggered "
                        f"(dist={dist:.1f}m)")
                    threading.Thread(
                        target=self._return_worker,
                        args=(dual.copy(), dist, user_instr),
                        daemon=True).start()
                    return

        # ── P10: Hazard detection ─────────────────────────────────
        if (self._hz_enabled
                and (now - self._hz_last_call) > self._hz_interval
                and self._race_state in ('RACING', 'RETURNING_TO_PAD')):
            with self._lock:
                fwd = self._fwd_frame
                dwn = self._dwn_frame
            if fwd is not None and dwn is not None:
                try:
                    dual = compose_dual_frame(fwd, dwn)
                except Exception:
                    dual = None
                if dual is not None:
                    self._hz_last_call = now
                    self._hz_busy = True
                    _log.info("[Hazard] Safety scan VLM triggered")
                    threading.Thread(
                        target=self._hazard_worker,
                        args=(dual.copy(), user_instr),
                        daemon=True).start()
                    return

        # ── P11: Takeoff readiness (one-shot) ─────────────────────
        if (self._tr_enabled
                and not self._tr_done
                and self._race_state == 'RACING'):
            with self._lock:
                fwd = self._fwd_frame
                dwn = self._dwn_frame
            if fwd is not None and dwn is not None:
                try:
                    dual = compose_dual_frame(fwd, dwn)
                except Exception:
                    dual = None
                if dual is not None:
                    self._tr_busy = True
                    _log.info("[Takeoff] Readiness check VLM triggered")
                    threading.Thread(
                        target=self._takeoff_readiness_worker,
                        args=(dual.copy(), user_instr),
                        daemon=True).start()
                    return

        # ── P12: Altitude advisor ─────────────────────────────────
        if (self._aa_enabled
                and (now - self._aa_last_call) > self._aa_interval
                and self._race_state == 'RACING'):
            with self._lock:
                frame = self._dwn_frame
            if frame is not None:
                self._aa_last_call = now
                self._aa_busy = True
                _log.info("[AltAdv] Altitude advisor VLM triggered")
                threading.Thread(
                    target=self._altitude_advisor_worker,
                    args=(frame.copy(), user_instr),
                    daemon=True).start()
                return

        # ── P13: Progress verification ────────────────────────────
        if (self._pv_enabled
                and (now - self._pv_last_call) > self._pv_interval
                and self._race_state == 'RACING'
                and self._race_start_time > 10.0):
            with self._lock:
                fwd = self._fwd_frame
                dwn = self._dwn_frame
            if fwd is not None and dwn is not None:
                try:
                    dual = compose_dual_frame(fwd, dwn)
                except Exception:
                    dual = None
                if dual is not None:
                    self._pv_last_call = now
                    self._pv_busy = True
                    _log.info("[Progress] Verification VLM triggered")
                    threading.Thread(
                        target=self._progress_worker,
                        args=(dual.copy(),),
                        daemon=True).start()
                    return

        # ── P14: Post-race analysis (one-shot) ────────────────────
        if (self._pra_enabled
                and not self._pra_done
                and self._race_state == 'LANDED'
                and self._race_start_time > 0):
            self._pra_busy = True
            self._pra_done = True
            _log.info("[PostRace] Analysis VLM triggered")
            threading.Thread(
                target=self._post_race_worker,
                daemon=True).start()

        # ── Debug image ────────────────────────────────────────────
        if self._pub_debug and (now - self._last_dbg_pub) >= self._dbg_interval:
            self._last_dbg_pub = now
            with self._lock:
                fwd = self._fwd_frame
                dwn = self._dwn_frame
            
            if fwd is not None:
                try:
                    # If both available, compose dual frame for debug
                    if dwn is not None:
                        frame = compose_dual_frame(fwd, dwn, max_total_width=800)
                    else:
                        frame = fwd.copy()
                    
                    self._publish_debug(frame)
                except Exception as e:
                    _log.warn(f"[Debug] render error: {e}", throttle_duration_sec=5.0)

    # ==================================================================
    #  VLM workers (daemon threads)
    # ==================================================================

    def _gate_worker(self, frame: np.ndarray, user_instr: str):
        try:
            prompt = render_hgate(
                altitude=self._drone_alt, state=self._race_state,
                user_instruction=user_instr)
            image_b64 = encode_image(
                frame, max_width=self._max_w, quality=self._quality)

            t_start = time.monotonic()
            early_published = [False]

            def _on_partial(fields, new_keys):
                if 'gate_mode' not in fields:
                    return
                mode = str(fields['gate_mode'])
                if mode not in _VALID_GATE_MODES:
                    return
                self._gate_mode = mode
                self._gate_mode_pub.publish(String(data=mode))
                reason = str(fields.get('reasoning', f'early: {mode}'))
                self._last_reasoning = reason
                self._last_vlm_source = "Gate"
                self._last_vlm_time = time.monotonic()
                self._reasoning_pub.publish(String(data=reason))
                if not early_published[0]:
                    elapsed = time.monotonic() - t_start
                    _log.info(
                        f"[Gate] EARLY publish at {elapsed:.1f}s: {mode}")
                    early_published[0] = True

            data = call_ollama_streaming(
                url=self._url, model=self._model,
                prompt=prompt, image_b64=image_b64,
                timeout=self._timeout, max_wall_sec=self._max_wall,
                on_partial=_on_partial)
            _log.info(f"[Gate] VLM full response: {data}")

            mode      = str(data.get('gate_mode', 'bottom_entry'))
            conf      = float(data.get('confidence', 0.0))
            reasoning = str(data.get('reasoning', ''))

            if mode not in _VALID_GATE_MODES:
                mode = 'bottom_entry'
            conf = max(0.0, min(1.0, conf))

            self._gate_mode = mode
            self._gate_conf = conf
            self._last_reasoning = reasoning
            self._last_vlm_source = "Gate"
            self._last_vlm_time = time.monotonic()

            if conf >= self._min_conf:
                self._gate_mode_pub.publish(String(data=mode))
                self._gate_conf_pub.publish(Float64(data=conf))
                self._reasoning_pub.publish(String(data=reasoning))
                _log.vlm(action=mode, conf=conf,
                         source="VLM-gate", reasoning=reasoning)
            else:
                _log.warn(f"[Gate] Low confidence ({conf:.2f})")

        except (requests.exceptions.Timeout, VlmTimeoutError) as exc:
            _log.warn(f"[Gate] VLM timeout: {exc}")
        except Exception as exc:
            _log.error(f"[Gate] VLM error: {exc}")
        finally:
            self._gate_busy = False

    def _line_worker(self, frame: np.ndarray, lost_sec: float,
                     last_offset: float, user_instr: str):
        try:
            prompt = render_line_recovery(
                lost_sec=lost_sec, last_offset=last_offset,
                user_instruction=user_instr)
            image_b64 = encode_image(
                frame, max_width=self._max_w, quality=self._quality)

            t_start = time.monotonic()
            early_published = [False]

            def _on_partial(fields, new_keys):
                actionable = {'lateral_speed', 'yaw_rate', 'forward_speed'}
                if not (actionable & set(fields.keys())):
                    return
                ls = max(-0.5, min(0.5, float(fields.get('lateral_speed', 0))))
                yr = max(-0.3, min(0.3, float(fields.get('yaw_rate', 0))))
                fs = max(0.0, min(0.3, float(fields.get('forward_speed', 0.1))))
                cmd = {
                    'lateral_speed': round(ls, 3),
                    'yaw_rate': round(yr, 3),
                    'forward_speed': round(fs, 3),
                    'confidence': 0.5,
                }
                self._line_cmd_pub.publish(String(data=json.dumps(cmd)))
                reason = str(fields.get('reasoning',
                    f'early line: lat={ls:+.2f} yaw={yr:+.2f}'))
                self._last_reasoning = reason
                self._last_vlm_source = "Line"
                self._last_vlm_time = time.monotonic()
                self._reasoning_pub.publish(String(data=reason))
                if not early_published[0]:
                    elapsed = time.monotonic() - t_start
                    _log.info(
                        f"[Line] EARLY publish at {elapsed:.1f}s: "
                        f"lat={ls:+.2f} yaw={yr:+.2f} fwd={fs:.2f}")
                    early_published[0] = True

            data = call_ollama_streaming(
                url=self._url, model=self._model,
                prompt=prompt, image_b64=image_b64,
                timeout=self._timeout, max_wall_sec=self._max_wall,
                on_partial=_on_partial)
            _log.info(f"[Line] VLM full response: {data}")

            lat_spd   = float(data.get('lateral_speed', 0.0))
            yaw_rate  = float(data.get('yaw_rate', 0.0))
            fwd_spd   = float(data.get('forward_speed', 0.1))
            conf      = float(data.get('confidence', 0.0))
            reasoning = str(data.get('reasoning', ''))

            lat_spd  = max(-0.5, min(0.5, lat_spd))
            yaw_rate = max(-0.3, min(0.3, yaw_rate))
            fwd_spd  = max(0.0, min(0.3, fwd_spd))
            conf     = max(0.0, min(1.0, conf))

            if abs(lat_spd) < 0.05 and abs(yaw_rate) < 0.05:
                direction = 'forward' if fwd_spd > 0.02 else 'stop'
            elif lat_spd < -0.05 or yaw_rate < -0.05:
                direction = 'left'
            else:
                direction = 'right'

            self._line_recovery = direction
            self._line_rec_conf = conf
            self._last_reasoning = reasoning
            self._last_vlm_source = "Line"
            self._last_vlm_time = time.monotonic()

            if conf >= self._min_conf:
                cmd = {
                    'lateral_speed': round(lat_spd, 3),
                    'yaw_rate': round(yaw_rate, 3),
                    'forward_speed': round(fwd_spd, 3),
                    'confidence': round(conf, 2),
                }
                self._line_cmd_pub.publish(
                    String(data=json.dumps(cmd)))
                self._line_rec_pub.publish(String(data=direction))
                self._line_conf_pub.publish(Float64(data=conf))
                self._reasoning_pub.publish(String(data=reasoning))
                _log.vlm(
                    action=f"lat={lat_spd:+.2f} yaw={yaw_rate:+.2f} "
                           f"fwd={fwd_spd:.2f} ({direction})",
                    conf=conf, source="VLM-line", reasoning=reasoning)
            else:
                _log.warn(f"[Line] Low confidence ({conf:.2f})")

        except (requests.exceptions.Timeout, VlmTimeoutError) as exc:
            _log.warn(f"[Line] VLM timeout: {exc}")
        except Exception as exc:
            _log.error(f"[Line] VLM error: {exc}")
        finally:
            self._line_busy = False

    def _gate_validation_worker(self, frame: np.ndarray, user_instr: str):
        try:
            # ROI crop: send only the gate region instead of full frame
            roi = crop_gate_roi(
                frame, self._gate_center_x, self._gate_center_y,
                self._gate_area)
            _log.info(
                f"[GateVal] ROI crop {frame.shape[:2]} → {roi.shape[:2]}")

            prompt = render_gate_validation(
                gates_passed=self._gates_passed,
                total_gates=self._total_gates,
                altitude=self._drone_alt,
                user_instruction=user_instr)
            image_b64 = encode_image(
                roi, max_width=self._max_w, quality=self._quality)

            t_start = time.monotonic()
            early_published = [False]

            def _on_partial(fields, new_keys):
                if 'is_gate' not in fields:
                    return
                is_gate = bool(fields['is_gate'])
                self._gv_result = "valid" if is_gate else "rejected"
                self._gate_valid_pub.publish(Bool(data=is_gate))
                tag = 'VALID' if is_gate else 'FALSE_POS'
                reason = str(fields.get('reasoning', f'early gate_val: {tag}'))
                self._last_reasoning = reason
                self._last_vlm_source = "GateVal"
                self._last_vlm_time = time.monotonic()
                self._reasoning_pub.publish(String(data=reason))
                if not early_published[0]:
                    elapsed = time.monotonic() - t_start
                    _log.info(
                        f"[GateVal] EARLY publish at {elapsed:.1f}s: {tag}")
                    early_published[0] = True

            data = call_ollama_streaming(
                url=self._url, model=self._model,
                prompt=prompt, image_b64=image_b64,
                timeout=self._timeout, max_wall_sec=self._max_wall,
                on_partial=_on_partial)
            _log.info(f"[GateVal] VLM full response: {data}")

            is_gate   = bool(data.get('is_gate', True))
            conf      = float(data.get('confidence', 0.0))
            reasoning = str(data.get('reasoning', ''))
            conf = max(0.0, min(1.0, conf))

            self._gv_result = "valid" if is_gate else "rejected"
            self._gv_conf = conf
            self._last_reasoning = reasoning
            self._last_vlm_source = "GateVal"
            self._last_vlm_time = time.monotonic()

            if conf >= self._min_conf:
                self._gate_valid_pub.publish(Bool(data=is_gate))
                self._reasoning_pub.publish(String(data=reasoning))
                _log.vlm(action=f"gate_{'valid' if is_gate else 'false_pos'}",
                         conf=conf, source="VLM-gateVal",
                         reasoning=reasoning)
            else:
                _log.warn(f"[GateVal] Low confidence ({conf:.2f})")

        except (requests.exceptions.Timeout, VlmTimeoutError) as exc:
            _log.warn(f"[GateVal] VLM timeout")
        except Exception as exc:
            _log.error(f"[GateVal] VLM error: {exc}")
        finally:
            self._gv_busy = False

    def _pad_worker(self, frame: np.ndarray, user_instr: str):
        try:
            prompt = render_pad_confirmation(
                altitude=self._drone_alt,
                race_finished=self._race_finished,
                user_instruction=user_instr)
            image_b64 = encode_image(
                frame, max_width=self._max_w, quality=self._quality)

            t_start = time.monotonic()
            early_published = [False]

            def _on_partial(fields, new_keys):
                if 'is_pad' not in fields:
                    return
                is_pad = bool(fields['is_pad'])
                self._pad_result = "confirmed" if is_pad else "rejected"
                self._pad_conf_pub.publish(Bool(data=is_pad))
                tag = 'confirmed' if is_pad else 'rejected'
                reason = str(fields.get('reasoning', f'early pad: {tag}'))
                self._last_reasoning = reason
                self._last_vlm_source = "Pad"
                self._last_vlm_time = time.monotonic()
                self._reasoning_pub.publish(String(data=reason))
                if not early_published[0]:
                    elapsed = time.monotonic() - t_start
                    _log.info(
                        f"[Pad] EARLY publish at {elapsed:.1f}s: "
                        f"{'CONFIRMED' if is_pad else 'REJECTED'}")
                    early_published[0] = True

            data = call_ollama_streaming(
                url=self._url, model=self._model,
                prompt=prompt, image_b64=image_b64,
                timeout=self._timeout, max_wall_sec=self._max_wall,
                on_partial=_on_partial)
            _log.info(f"[Pad] VLM full response: {data}")

            is_pad    = bool(data.get('is_pad', True))
            conf      = float(data.get('confidence', 0.0))
            reasoning = str(data.get('reasoning', ''))
            conf = max(0.0, min(1.0, conf))

            self._pad_result = "confirmed" if is_pad else "rejected"
            self._pad_conf = conf
            self._last_reasoning = reasoning
            self._last_vlm_source = "Pad"
            self._last_vlm_time = time.monotonic()

            if conf >= self._min_conf:
                self._pad_conf_pub.publish(Bool(data=is_pad))
                self._reasoning_pub.publish(String(data=reasoning))
                _log.vlm(
                    action=f"pad_{'confirmed' if is_pad else 'false_pos'}",
                    conf=conf, source="VLM-pad", reasoning=reasoning)
            else:
                _log.warn(f"[Pad] Low confidence ({conf:.2f})")

        except (requests.exceptions.Timeout, VlmTimeoutError) as exc:
            _log.warn(f"[Pad] VLM timeout")
        except Exception as exc:
            _log.error(f"[Pad] VLM error: {exc}")
        finally:
            self._pad_busy = False

    def _steering_worker(self, dual_frame: np.ndarray, user_instr: str):
        try:
            prompt = render_navigation_steering(
                line_offset=self._line_offset,
                line_detected=self._line_detected,
                current_speed=0.5,
                gates_passed=self._gates_passed,
                total_gates=self._total_gates,
                user_instruction=user_instr)
            image_b64 = encode_image(
                dual_frame, max_width=self._max_w * 2,
                quality=self._quality)

            t_start = time.monotonic()
            early_published = [False]

            def _on_partial(fields, new_keys):
                actionable = {'yaw_correction', 'lateral_correction',
                              'speed_factor'}
                if not (actionable & set(fields.keys())):
                    return
                yaw = max(-1.0, min(1.0, float(fields.get('yaw_correction', 0))))
                lat = max(-1.0, min(1.0, float(fields.get('lateral_correction', 0))))
                spd = max(0.2, min(1.0, float(fields.get('speed_factor', 1.0))))
                sit = str(fields.get('situation', 'unknown'))
                if sit not in _VALID_SITUATIONS:
                    sit = 'unknown'
                self._steer_yaw = yaw
                self._steer_lateral = lat
                self._steer_speed = spd
                self._steer_situation = sit
                cmd = {
                    'yaw_correction': round(yaw, 3),
                    'lateral_correction': round(lat, 3),
                    'speed_factor': round(spd, 2),
                    'situation': sit,
                    'confidence': 0.5,
                    'stamp': time.monotonic(),
                    'partial': True,
                }
                self._steering_pub.publish(String(data=json.dumps(cmd)))
                self._speed_pub.publish(Float64(data=spd))
                reason = str(fields.get('reasoning',
                    f'early steer: yaw={yaw:+.2f} lat={lat:+.2f} [{sit}]'))
                self._last_reasoning = reason
                self._last_vlm_source = "Steer"
                self._last_vlm_time = time.monotonic()
                self._reasoning_pub.publish(String(data=reason))
                if not early_published[0]:
                    elapsed = time.monotonic() - t_start
                    _log.info(
                        f"[Steering] EARLY publish at {elapsed:.1f}s: "
                        f"yaw={yaw:+.2f} lat={lat:+.2f} spd={spd:.2f}")
                    early_published[0] = True

            data = call_ollama_streaming(
                url=self._url, model=self._model,
                prompt=prompt, image_b64=image_b64,
                timeout=self._timeout, max_wall_sec=self._max_wall,
                on_partial=_on_partial)
            elapsed = time.monotonic() - t_start
            _log.info(f"[Steering] VLM full response at {elapsed:.1f}s: {data}")

            yaw_c     = float(data.get('yaw_correction', 0.0))
            lat_c     = float(data.get('lateral_correction', 0.0))
            spd       = float(data.get('speed_factor', 1.0))
            situation = str(data.get('situation', 'unknown'))
            conf      = float(data.get('confidence', 0.0))
            reasoning = str(data.get('reasoning', ''))

            yaw_c = max(-1.0, min(1.0, yaw_c))
            lat_c = max(-1.0, min(1.0, lat_c))
            spd   = max(0.2, min(1.0, spd))
            if situation not in _VALID_SITUATIONS:
                situation = 'unknown'
            conf  = max(0.0, min(1.0, conf))

            self._steer_yaw = yaw_c
            self._steer_lateral = lat_c
            self._steer_speed = spd
            self._steer_situation = situation
            self._ns_conf = conf
            self._last_reasoning = reasoning
            self._last_vlm_source = "Steering"
            self._last_vlm_time = time.monotonic()

            if conf >= self._min_conf:
                cmd = {
                    'yaw_correction': round(yaw_c, 3),
                    'lateral_correction': round(lat_c, 3),
                    'speed_factor': round(spd, 2),
                    'situation': situation,
                    'confidence': round(conf, 2),
                    'stamp': time.monotonic(),
                }
                self._steering_pub.publish(
                    String(data=json.dumps(cmd)))
                self._speed_pub.publish(Float64(data=spd))
                self._reasoning_pub.publish(String(data=reasoning))
                _log.vlm(
                    action=f"yaw={yaw_c:+.2f} lat={lat_c:+.2f} "
                           f"spd={spd:.2f} [{situation}]",
                    conf=conf, source="VLM-steer", reasoning=reasoning)
            else:
                _log.warn(f"[Steering] Low confidence ({conf:.2f})")

        except (requests.exceptions.Timeout, VlmTimeoutError) as exc:
            _log.warn(f"[Steering] VLM timeout")
        except Exception as exc:
            _log.error(f"[Steering] VLM error: {exc}")
        finally:
            self._ns_busy = False

    def _return_worker(self, dual_frame: np.ndarray,
                       distance_to_home: float, user_instr: str):
        try:
            prompt = render_return_guidance(
                altitude=self._drone_alt,
                distance_to_home=distance_to_home,
                user_instruction=user_instr)
            image_b64 = encode_image(
                dual_frame, max_width=self._max_w * 2,
                quality=self._quality)

            t_start = time.monotonic()
            early_published = [False]

            def _on_partial(fields, new_keys):
                actionable = {'heading_correction', 'lateral_correction',
                              'line_visible', 'pad_visible'}
                if not (actionable & set(fields.keys())):
                    return
                hdg = max(-1.0, min(1.0, float(fields.get('heading_correction', 0))))
                lat = max(-1.0, min(1.0, float(fields.get('lateral_correction', 0))))
                spd = max(0.2, min(0.8, float(fields.get('speed_factor', 0.4))))
                lv = bool(fields.get('line_visible', False))
                pv = bool(fields.get('pad_visible', False))
                self._rg_heading = hdg
                self._rg_lateral = lat
                self._rg_speed = spd
                self._rg_line_visible = lv
                self._rg_pad_visible = pv
                cmd = {
                    'heading_correction': round(hdg, 3),
                    'lateral_correction': round(lat, 3),
                    'speed_factor': round(spd, 2),
                    'line_visible': lv,
                    'pad_visible': pv,
                    'confidence': 0.5,
                    'stamp': time.monotonic(),
                }
                self._return_pub.publish(String(data=json.dumps(cmd)))
                reason = str(fields.get('reasoning',
                    f'early return: hdg={hdg:+.2f} line={"Y" if lv else "N"}'))
                self._last_reasoning = reason
                self._last_vlm_source = "Return"
                self._last_vlm_time = time.monotonic()
                self._reasoning_pub.publish(String(data=reason))
                if not early_published[0]:
                    elapsed = time.monotonic() - t_start
                    _log.info(
                        f"[Return] EARLY publish at {elapsed:.1f}s: "
                        f"hdg={hdg:+.2f} line={'Y' if lv else 'N'}")
                    early_published[0] = True

            data = call_ollama_streaming(
                url=self._url, model=self._model,
                prompt=prompt, image_b64=image_b64,
                timeout=self._timeout, max_wall_sec=self._max_wall,
                on_partial=_on_partial)
            _log.info(f"[Return] VLM full response: {data}")

            hdg_c     = float(data.get('heading_correction', 0.0))
            lat_c     = float(data.get('lateral_correction', 0.0))
            spd       = float(data.get('speed_factor', 0.4))
            line_vis  = bool(data.get('line_visible', False))
            pad_vis   = bool(data.get('pad_visible', False))
            conf      = float(data.get('confidence', 0.0))
            reasoning = str(data.get('reasoning', ''))

            hdg_c = max(-1.0, min(1.0, hdg_c))
            lat_c = max(-1.0, min(1.0, lat_c))
            spd   = max(0.2, min(0.8, spd))
            conf  = max(0.0, min(1.0, conf))

            self._rg_heading = hdg_c
            self._rg_lateral = lat_c
            self._rg_speed = spd
            self._rg_line_visible = line_vis
            self._rg_pad_visible = pad_vis
            self._rg_conf = conf
            self._last_reasoning = reasoning
            self._last_vlm_source = "Return"
            self._last_vlm_time = time.monotonic()

            if conf >= self._min_conf:
                cmd = {
                    'heading_correction': round(hdg_c, 3),
                    'lateral_correction': round(lat_c, 3),
                    'speed_factor': round(spd, 2),
                    'line_visible': line_vis,
                    'pad_visible': pad_vis,
                    'confidence': round(conf, 2),
                    'stamp': time.monotonic(),
                }
                self._return_pub.publish(
                    String(data=json.dumps(cmd)))
                self._reasoning_pub.publish(String(data=reasoning))
                _log.vlm(
                    action=f"hdg={hdg_c:+.2f} lat={lat_c:+.2f} "
                           f"line={'Y' if line_vis else 'N'} "
                           f"pad={'Y' if pad_vis else 'N'}",
                    conf=conf, source="VLM-return",
                    reasoning=reasoning)
            else:
                _log.warn(f"[Return] Low confidence ({conf:.2f})")

        except (requests.exceptions.Timeout, VlmTimeoutError) as exc:
            _log.warn(f"[Return] VLM timeout")
        except Exception as exc:
            _log.error(f"[Return] VLM error: {exc}")
        finally:
            self._rg_busy = False

    # ==================================================================
    #  New VLM workers (7–14)
    # ==================================================================

    def _landing_alignment_worker(self, frame: np.ndarray, user_instr: str):
        try:
            prompt = render_landing_alignment(
                altitude=self._drone_alt, pad_detected=self._pad_detected,
                pad_offset_x=self._gate_center_x, pad_offset_y=0.0,
                user_instruction=user_instr)
            image_b64 = encode_image(
                frame, max_width=self._max_w, quality=self._quality)

            t_start = time.monotonic()

            def _on_partial(fields, new_keys):
                if 'dx' in fields or 'dy' in fields:
                    self._la_dx = max(-0.3, min(0.3, float(fields.get('dx', 0))))
                    self._la_dy = max(-0.3, min(0.3, float(fields.get('dy', 0))))
                if 'clear_to_descend' in fields:
                    self._la_clear = bool(fields['clear_to_descend'])
                if 'pad_centred' in fields:
                    self._la_centred = bool(fields['pad_centred'])

            data = call_ollama_streaming(
                url=self._url, model=self._model,
                prompt=prompt, image_b64=image_b64,
                timeout=self._timeout, max_wall_sec=self._max_wall, on_partial=_on_partial)
            self._vlm_call_count += 1
            self._vlm_latency_sum += time.monotonic() - t_start
            _log.info(f"[Landing] VLM response: {data}")

            self._la_dx = max(-0.3, min(0.3, float(data.get('dx', 0))))
            self._la_dy = max(-0.3, min(0.3, float(data.get('dy', 0))))
            self._la_clear = bool(data.get('clear_to_descend', True))
            self._la_centred = bool(data.get('pad_centred', False))
            self._la_conf = max(0.0, min(1.0, float(data.get('confidence', 0))))
            self._last_reasoning = str(data.get('reasoning', ''))
            self._last_vlm_source = "Landing"
            self._last_vlm_time = time.monotonic()

            if self._la_conf >= self._min_conf:
                cmd = {
                    'dx': round(self._la_dx, 3),
                    'dy': round(self._la_dy, 3),
                    'clear_to_descend': self._la_clear,
                    'pad_centred': self._la_centred,
                    'confidence': round(self._la_conf, 2),
                    'stamp': time.monotonic(),
                }
                self._landing_align_pub.publish(String(data=json.dumps(cmd)))
                self._reasoning_pub.publish(
                    String(data=self._last_reasoning))
                _log.vlm(
                    action=f"dx={self._la_dx:+.3f} dy={self._la_dy:+.3f} "
                           f"clear={self._la_clear} centred={self._la_centred}",
                    conf=self._la_conf, source="VLM-landing",
                    reasoning=self._last_reasoning)
        except (requests.exceptions.Timeout, VlmTimeoutError) as exc:
            _log.warn("[Landing] VLM timeout")
        except Exception as exc:
            _log.error(f"[Landing] VLM error: {exc}")
        finally:
            self._la_busy = False

    def _gate_centering_worker(self, frame: np.ndarray, user_instr: str):
        try:
            # ROI crop: gate region with generous margin for context
            roi = crop_gate_roi(
                frame, self._gate_center_x, self._gate_center_y,
                self._gate_area, margin=2.0)
            _log.info(
                f"[GateCenter] ROI crop {frame.shape[:2]} → {roi.shape[:2]}")

            prompt = render_gate_centering(
                altitude=self._drone_alt,
                gate_offset_x=self._gate_center_x,
                gate_area=self._gate_area,
                gates_passed=self._gates_passed,
                total_gates=self._total_gates,
                user_instruction=user_instr)
            image_b64 = encode_image(
                roi, max_width=self._max_w, quality=self._quality)

            t_start = time.monotonic()

            def _on_partial(fields, new_keys):
                if 'lateral_correction' in fields or 'yaw_correction' in fields:
                    self._gc_lat = max(-0.5, min(0.5, float(
                        fields.get('lateral_correction', 0))))
                    self._gc_yaw = max(-0.5, min(0.5, float(
                        fields.get('yaw_correction', 0))))

            data = call_ollama_streaming(
                url=self._url, model=self._model,
                prompt=prompt, image_b64=image_b64,
                timeout=self._timeout, max_wall_sec=self._max_wall, on_partial=_on_partial)
            self._vlm_call_count += 1
            self._vlm_latency_sum += time.monotonic() - t_start
            _log.info(f"[GateCenter] VLM response: {data}")

            self._gc_lat = max(-0.5, min(0.5, float(
                data.get('lateral_correction', 0))))
            self._gc_yaw = max(-0.5, min(0.5, float(
                data.get('yaw_correction', 0))))
            self._gc_spd = max(0.3, min(0.8, float(
                data.get('speed_factor', 0.6))))
            self._gc_aligned = bool(data.get('gate_aligned', False))
            self._gc_conf = max(0.0, min(1.0, float(
                data.get('confidence', 0))))
            self._last_reasoning = str(data.get('reasoning', ''))
            self._last_vlm_source = "GateCenter"
            self._last_vlm_time = time.monotonic()

            if self._gc_conf >= self._min_conf:
                cmd = {
                    'lateral_correction': round(self._gc_lat, 3),
                    'yaw_correction': round(self._gc_yaw, 3),
                    'speed_factor': round(self._gc_spd, 2),
                    'gate_aligned': self._gc_aligned,
                    'confidence': round(self._gc_conf, 2),
                    'stamp': time.monotonic(),
                }
                self._gate_center_pub.publish(String(data=json.dumps(cmd)))
                self._reasoning_pub.publish(
                    String(data=self._last_reasoning))
                _log.vlm(
                    action=f"lat={self._gc_lat:+.2f} yaw={self._gc_yaw:+.2f} "
                           f"aligned={self._gc_aligned}",
                    conf=self._gc_conf, source="VLM-gateCenter",
                    reasoning=self._last_reasoning)
        except (requests.exceptions.Timeout, VlmTimeoutError) as exc:
            _log.warn("[GateCenter] VLM timeout")
        except Exception as exc:
            _log.error(f"[GateCenter] VLM error: {exc}")
        finally:
            self._gc_busy = False

    def _hgate_traversal_worker(self, frame: np.ndarray):
        try:
            # ROI crop: central 60% of the frame (gate fills center)
            h, w = frame.shape[:2]
            mx, my = int(w * 0.2), int(h * 0.2)
            roi = frame[my:h - my, mx:w - mx].copy()
            _log.info(
                f"[HGateTrav] ROI crop {frame.shape[:2]} → {roi.shape[:2]}")

            target_alt = (1.5 if self._hgate_mode == 'top_entry'
                          else 0.75)
            prompt = render_hgate_traversal(
                hgate_mode=self._hgate_mode,
                altitude=self._drone_alt,
                target_altitude=target_alt)
            image_b64 = encode_image(
                roi, max_width=self._max_w, quality=self._quality)

            t_start = time.monotonic()

            def _on_partial(fields, new_keys):
                if 'within_gate' in fields:
                    self._ht_within = bool(fields['within_gate'])
                if 'heading_correction' in fields:
                    self._ht_heading = max(-0.3, min(0.3, float(
                        fields.get('heading_correction', 0))))
                if 'gate_cleared' in fields:
                    self._ht_cleared = bool(fields['gate_cleared'])

            data = call_ollama_streaming(
                url=self._url, model=self._model,
                prompt=prompt, image_b64=image_b64,
                timeout=self._timeout, max_wall_sec=self._max_wall, on_partial=_on_partial)
            self._vlm_call_count += 1
            self._vlm_latency_sum += time.monotonic() - t_start
            _log.info(f"[HGateTrav] VLM response: {data}")

            self._ht_within = bool(data.get('within_gate', False))
            self._ht_heading = max(-0.3, min(0.3, float(
                data.get('heading_correction', 0))))
            self._ht_speed_adj = max(-0.2, min(0.2, float(
                data.get('speed_adjustment', 0))))
            self._ht_cleared = bool(data.get('gate_cleared', False))
            self._ht_conf = max(0.0, min(1.0, float(
                data.get('confidence', 0))))
            self._last_reasoning = str(data.get('reasoning', ''))
            self._last_vlm_source = "HGateTrav"
            self._last_vlm_time = time.monotonic()

            if self._ht_conf >= self._min_conf:
                cmd = {
                    'within_gate': self._ht_within,
                    'heading_correction': round(self._ht_heading, 3),
                    'speed_adjustment': round(self._ht_speed_adj, 3),
                    'gate_cleared': self._ht_cleared,
                    'confidence': round(self._ht_conf, 2),
                    'stamp': time.monotonic(),
                }
                self._hgate_trav_pub.publish(String(data=json.dumps(cmd)))
                self._reasoning_pub.publish(
                    String(data=self._last_reasoning))
                _log.vlm(
                    action=f"within={self._ht_within} "
                           f"hdg={self._ht_heading:+.2f} "
                           f"cleared={self._ht_cleared}",
                    conf=self._ht_conf, source="VLM-hgateTrav",
                    reasoning=self._last_reasoning)
        except (requests.exceptions.Timeout, VlmTimeoutError) as exc:
            _log.warn("[HGateTrav] VLM timeout")
        except Exception as exc:
            _log.error(f"[HGateTrav] VLM error: {exc}")
        finally:
            self._ht_busy = False

    def _hazard_worker(self, dual_frame: np.ndarray, user_instr: str):
        try:
            prompt = render_hazard_detection(
                altitude=self._drone_alt, speed=self._drone_speed,
                state=self._race_state, user_instruction=user_instr)
            image_b64 = encode_image(
                dual_frame, max_width=self._max_w * 2,
                quality=self._quality)

            t_start = time.monotonic()

            def _on_partial(fields, new_keys):
                if 'emergency_stop' in fields and bool(fields['emergency_stop']):
                    self._hz_estop = True
                    self._hz_detected = True
                    cmd = {'hazard_detected': True,
                           'emergency_stop': True,
                           'hazard_type': str(fields.get('hazard_type', 'unknown')),
                           'stamp': time.monotonic()}
                    self._hazard_pub.publish(String(data=json.dumps(cmd)))
                    _log.warn("[Hazard] EMERGENCY STOP published early!")

            data = call_ollama_streaming(
                url=self._url, model=self._model,
                prompt=prompt, image_b64=image_b64,
                timeout=self._timeout, max_wall_sec=self._max_wall, on_partial=_on_partial)
            self._vlm_call_count += 1
            self._vlm_latency_sum += time.monotonic() - t_start
            _log.info(f"[Hazard] VLM response: {data}")

            self._hz_detected = bool(data.get('hazard_detected', False))
            self._hz_type = str(data.get('hazard_type', 'none'))
            self._hz_estop = bool(data.get('emergency_stop', False))
            self._hz_slow = bool(data.get('slow_down', False))
            self._hz_conf = max(0.0, min(1.0, float(
                data.get('confidence', 0))))
            self._last_reasoning = str(data.get('reasoning', ''))
            self._last_vlm_source = "Hazard"
            self._last_vlm_time = time.monotonic()

            if self._hz_conf >= self._min_conf:
                cmd = {
                    'hazard_detected': self._hz_detected,
                    'hazard_type': self._hz_type,
                    'emergency_stop': self._hz_estop,
                    'slow_down': self._hz_slow,
                    'confidence': round(self._hz_conf, 2),
                    'stamp': time.monotonic(),
                }
                self._hazard_pub.publish(String(data=json.dumps(cmd)))
                self._reasoning_pub.publish(
                    String(data=self._last_reasoning))
                if self._hz_detected:
                    _log.vlm(
                        action=f"HAZARD: {self._hz_type} "
                               f"estop={self._hz_estop}",
                        conf=self._hz_conf, source="VLM-hazard",
                        reasoning=self._last_reasoning)
        except (requests.exceptions.Timeout, VlmTimeoutError) as exc:
            _log.warn("[Hazard] VLM timeout")
        except Exception as exc:
            _log.error(f"[Hazard] VLM error: {exc}")
        finally:
            self._hz_busy = False

    def _takeoff_readiness_worker(self, dual_frame: np.ndarray,
                                   user_instr: str):
        try:
            heading_deg = math.degrees(self._drone_yaw) % 360.0
            prompt = render_takeoff_readiness(
                altitude=self._drone_alt, heading=heading_deg,
                user_instruction=user_instr)
            image_b64 = encode_image(
                dual_frame, max_width=self._max_w * 2,
                quality=self._quality)

            t_start = time.monotonic()
            data = call_ollama_streaming(
                url=self._url, model=self._model,
                prompt=prompt, image_b64=image_b64,
                timeout=self._timeout, max_wall_sec=self._max_wall)
            self._vlm_call_count += 1
            self._vlm_latency_sum += time.monotonic() - t_start
            _log.info(f"[Takeoff] VLM response: {data}")

            self._tr_ready = bool(data.get('ready_to_race', True))
            self._tr_yaw = float(data.get('recommended_yaw', 0.0))
            self._last_reasoning = str(data.get('reasoning', ''))
            self._last_vlm_source = "Takeoff"
            self._last_vlm_time = time.monotonic()
            self._tr_done = True

            cmd = {
                'line_visible': bool(data.get('line_visible', False)),
                'path_clear': bool(data.get('path_clear', True)),
                'recommended_yaw': round(self._tr_yaw, 3),
                'ready_to_race': self._tr_ready,
                'confidence': round(max(0.0, min(1.0, float(
                    data.get('confidence', 0)))), 2),
                'stamp': time.monotonic(),
            }
            self._takeoff_pub.publish(String(data=json.dumps(cmd)))
            self._reasoning_pub.publish(
                String(data=self._last_reasoning))
            _log.vlm(
                action=f"ready={self._tr_ready} yaw={self._tr_yaw:+.2f}",
                conf=cmd['confidence'], source="VLM-takeoff",
                reasoning=self._last_reasoning)
        except (requests.exceptions.Timeout, VlmTimeoutError) as exc:
            _log.warn("[Takeoff] VLM timeout")
            self._tr_done = True
        except Exception as exc:
            _log.error(f"[Takeoff] VLM error: {exc}")
            self._tr_done = True
        finally:
            self._tr_busy = False

    def _altitude_advisor_worker(self, frame: np.ndarray,
                                  user_instr: str):
        try:
            prompt = render_altitude_advisor(
                altitude=self._drone_alt,
                line_detected=self._line_detected,
                line_offset=self._line_offset,
                user_instruction=user_instr)
            image_b64 = encode_image(
                frame, max_width=self._max_w, quality=self._quality)

            t_start = time.monotonic()
            data = call_ollama_streaming(
                url=self._url, model=self._model,
                prompt=prompt, image_b64=image_b64,
                timeout=self._timeout, max_wall_sec=self._max_wall)
            self._vlm_call_count += 1
            self._vlm_latency_sum += time.monotonic() - t_start
            _log.info(f"[AltAdv] VLM response: {data}")

            self._aa_adj = max(-0.3, min(0.3, float(
                data.get('altitude_adjustment', 0))))
            self._aa_quality = str(data.get('line_quality', 'good'))
            self._aa_conf = max(0.0, min(1.0, float(
                data.get('confidence', 0))))
            self._last_reasoning = str(data.get('reasoning', ''))
            self._last_vlm_source = "AltAdvisor"
            self._last_vlm_time = time.monotonic()

            if self._aa_conf >= self._min_conf:
                cmd = {
                    'altitude_adjustment': round(self._aa_adj, 3),
                    'line_quality': self._aa_quality,
                    'confidence': round(self._aa_conf, 2),
                    'stamp': time.monotonic(),
                }
                self._alt_adv_pub.publish(String(data=json.dumps(cmd)))
                self._reasoning_pub.publish(
                    String(data=self._last_reasoning))
                if abs(self._aa_adj) > 0.05:
                    _log.vlm(
                        action=f"alt_adj={self._aa_adj:+.2f} "
                               f"quality={self._aa_quality}",
                        conf=self._aa_conf, source="VLM-altAdv",
                        reasoning=self._last_reasoning)
        except (requests.exceptions.Timeout, VlmTimeoutError) as exc:
            _log.warn("[AltAdv] VLM timeout")
        except Exception as exc:
            _log.error(f"[AltAdv] VLM error: {exc}")
        finally:
            self._aa_busy = False

    def _progress_worker(self, dual_frame: np.ndarray):
        try:
            prompt = render_progress_verification(
                race_time=self._race_start_time,
                gates_passed=self._gates_passed,
                total_gates=self._total_gates,
                altitude=self._drone_alt,
                line_detected=self._line_detected)
            image_b64 = encode_image(
                dual_frame, max_width=self._max_w * 2,
                quality=self._quality)

            t_start = time.monotonic()
            data = call_ollama_streaming(
                url=self._url, model=self._model,
                prompt=prompt, image_b64=image_b64,
                timeout=self._timeout, max_wall_sec=self._max_wall)
            self._vlm_call_count += 1
            self._vlm_latency_sum += time.monotonic() - t_start
            _log.info(f"[Progress] VLM response: {data}")

            self._pv_on_track = bool(data.get('on_track', True))
            self._pv_circles = bool(data.get('going_in_circles', False))
            self._pv_gates_vis = int(data.get('gates_visible', 0))
            self._pv_conf = max(0.0, min(1.0, float(
                data.get('confidence', 0))))
            self._last_reasoning = str(data.get('reasoning', ''))
            self._last_vlm_source = "Progress"
            self._last_vlm_time = time.monotonic()

            cmd = {
                'on_track': self._pv_on_track,
                'gates_visible': self._pv_gates_vis,
                'going_in_circles': self._pv_circles,
                'track_ahead_clear': bool(
                    data.get('track_ahead_clear', True)),
                'confidence': round(self._pv_conf, 2),
                'stamp': time.monotonic(),
            }
            self._progress_pub.publish(String(data=json.dumps(cmd)))
            self._reasoning_pub.publish(
                String(data=self._last_reasoning))

            if not self._pv_on_track or self._pv_circles:
                _log.warn(
                    f"[Progress] WARNING: on_track={self._pv_on_track} "
                    f"circles={self._pv_circles}")
        except (requests.exceptions.Timeout, VlmTimeoutError) as exc:
            _log.warn("[Progress] VLM timeout")
        except Exception as exc:
            _log.error(f"[Progress] VLM error: {exc}")
        finally:
            self._pv_busy = False

    def _post_race_worker(self):
        try:
            avg_lat = (self._vlm_latency_sum / max(1, self._vlm_call_count))
            gates_missed = max(0, self._total_gates - self._gates_passed)
            landed_on_pad = self._pad_detected and self._race_finished
            bonus = 0.8 if landed_on_pad else 1.0
            ka = 1.5
            trial = (self._race_start_time + gates_missed * 40) * bonus / ka

            prompt = render_post_race_analysis(
                race_time=self._race_start_time,
                gates_passed=self._gates_passed,
                total_gates=self._total_gates,
                gates_missed=gates_missed,
                landed_on_pad=landed_on_pad,
                trial_record=trial,
                autonomy_mode='onboard', ka=ka, bonus=bonus,
                line_lost_count=self._line_lost_count,
                max_line_lost=self._max_line_lost,
                hgate_count=self._hgate_count,
                vlm_calls=self._vlm_call_count,
                avg_vlm_latency=avg_lat)

            data = call_ollama_raw(
                url=self._url, model=self._model,
                prompt=prompt, image_b64="",
                timeout=self._timeout * 2)
            _log.info(f"[PostRace] VLM response: {data}")

            self._analysis_pub.publish(String(data=json.dumps(data)))
            self._reasoning_pub.publish(
                String(data=str(data.get('reasoning', ''))))

            score = data.get('score_out_of_10', '?')
            assessment = data.get('assessment', '?')
            _log.info(
                f"[PostRace] Assessment: {assessment} "
                f"({score}/10)")
            recs = data.get('recommendations', [])
            for i, r in enumerate(recs[:5]):
                _log.info(f"  Rec {i+1}: {r}")
        except (requests.exceptions.Timeout, VlmTimeoutError) as exc:
            _log.warn("[PostRace] VLM timeout")
        except Exception as exc:
            _log.error(f"[PostRace] VLM error: {exc}")
        finally:
            self._pra_busy = False

    # ==================================================================
    #  Warmup
    # ==================================================================

    def _warmup(self):
        _log.info(f"[Warmup] Pre-loading {self._model} into Ollama...")
        try:
            t0 = time.monotonic()
            resp = requests.post(
                f"{self._url}/api/generate",
                json={"model": self._model, "prompt": "ping",
                      "stream": False, "keep_alive": -1},
                timeout=self._timeout)
            resp.raise_for_status()
            elapsed = time.monotonic() - t0
            self._vlm_ready = True
            self._vlm_ready_msg = f"{self._model} OK ({elapsed:.0f}s)"
            _log.info(f"[Warmup] Model ready ({elapsed:.1f}s)")
        except Exception as exc:
            self._vlm_ready = False
            err = str(exc).replace('\n', ' ').replace('\r', '')[:60]
            self._vlm_ready_msg = f"ERR: {err}"
            _log.warn(f"[Warmup] Could not pre-load model: {exc}")

    # ==================================================================
    #  Debug image
    # ==================================================================

    _FONT = cv2.FONT_HERSHEY_SIMPLEX

    @staticmethod
    def _wrap_text(text: str, max_chars: int = 60) -> list:
        """Word-wrap text into lines of at most max_chars."""
        words = text.split()
        lines, cur = [], ""
        for w in words:
            if cur and len(cur) + 1 + len(w) > max_chars:
                lines.append(cur)
                cur = w
            else:
                cur = f"{cur} {w}" if cur else w
        if cur:
            lines.append(cur)
        return lines or [""]

    def _publish_debug(self, img: np.ndarray):
        h, w = img.shape[:2]
        overlay = img.copy()
        now = time.monotonic()

        # ── Top banner ──
        cv2.rectangle(overlay, (0, 0), (w, 32), (15, 15, 15), -1)
        cv2.addWeighted(overlay, 0.85, img, 0.15, 0, img)

        any_busy = (self._gate_busy or self._line_busy or self._gv_busy
                    or self._pad_busy or self._ns_busy or self._rg_busy
                    or self._la_busy or self._gc_busy or self._ht_busy
                    or self._hz_busy)
        busy_tag = " [VLM BUSY]" if any_busy else ""
        user_tag = " [OP]" if self._prompt_mgr.active_text() else ""

        if self._vlm_ready is None:
            vlm_status = "LOADING"
            vlm_status_col = (0, 200, 255)
        elif self._vlm_ready:
            vlm_status = "READY"
            vlm_status_col = (0, 255, 0)
        else:
            vlm_status = "OFFLINE"
            vlm_status_col = (0, 0, 255)

        state_txt = (
            f"VLM Co-Pilot | {self._race_state} | "
            f"alt:{self._drone_alt:.2f}m | "
            f"VLM#{self._vlm_call_count}{busy_tag}{user_tag}")
        cv2.putText(img, state_txt, (6, 22),
                    self._FONT, 0.50, (180, 180, 60), 1, cv2.LINE_AA)

        try:
            safe_msg = str(self._vlm_ready_msg).replace('\n', ' ')[:50]
            vlm_label = f"[{vlm_status}] {safe_msg}"
            label_w = cv2.getTextSize(vlm_label, self._FONT, 0.45, 1)[0][0]
            x_pos = max(w - label_w - 8, 6)
            cv2.putText(img, vlm_label, (x_pos, 22),
                        self._FONT, 0.45, vlm_status_col, 1, cv2.LINE_AA)
        except Exception:
            cv2.putText(img, f"[{vlm_status}]", (w - 100, 22),
                        self._FONT, 0.45, vlm_status_col, 1, cv2.LINE_AA)

        # ── Left panel: module status ──
        status_lines = [
            (f"Gate:  {self._gate_mode:<12} c:{self._gate_conf:.1f} "
             f"{'[BUSY]' if self._gate_busy else ''}",
             (200, 80, 255)),
            (f"Line:  {self._line_recovery:<8} c:{self._line_rec_conf:.1f} "
             f"lost:{'Y' if self._line_lost_since else 'N'} "
             f"{'[BUSY]' if self._line_busy else ''}",
             (80, 220, 255)),
            (f"Valid: {self._gv_result:<8} c:{self._gv_conf:.1f} "
             f"{'[BUSY]' if self._gv_busy else ''}",
             (100, 255, 100)),
            (f"Steer: y={self._steer_yaw:+.1f} l={self._steer_lateral:+.1f} "
             f"[{self._steer_situation[:6]}] "
             f"{'[BUSY]' if self._ns_busy else ''}",
             (80, 200, 200)),
            (f"Pad:   {self._pad_result:<8} "
             f"{'[BUSY]' if self._pad_busy else ''}",
             (255, 200, 80)),
            (f"Haz:   {'ALERT' if self._hz_detected else 'ok':6s} "
             f"{'[BUSY]' if self._hz_busy else ''}",
             (80, 80, 255) if self._hz_detected else (100, 200, 100)),
        ]

        y0 = 36
        line_h = 20
        lw = 360
        lh = 10 + line_h * len(status_lines)
        panel = img.copy()
        cv2.rectangle(panel, (4, y0), (4 + lw, y0 + lh), (20, 20, 20), -1)
        cv2.addWeighted(panel, 0.72, img, 0.28, 0, img)
        for i, (txt, col) in enumerate(status_lines):
            cv2.putText(img, txt, (10, y0 + 16 + i * line_h),
                        self._FONT, 0.42, col, 1, cv2.LINE_AA)

        # ── Bottom panel: VLM reasoning ──
        vlm_age = now - self._last_vlm_time if self._last_vlm_time > 0 else -1
        source = self._last_vlm_source or "—"
        reasoning = self._last_reasoning or "(no response yet)"

        if vlm_age >= 0:
            age_str = f"{vlm_age:.0f}s ago"
            age_col = (0, 255, 0) if vlm_age < 10 else (
                (0, 200, 255) if vlm_age < 30 else (0, 0, 255))
        else:
            age_str = "—"
            age_col = (120, 120, 120)

        wrapped = self._wrap_text(reasoning, max_chars=70)
        max_reason_lines = 6
        if len(wrapped) > max_reason_lines:
            wrapped = wrapped[:max_reason_lines]
            wrapped[-1] = wrapped[-1][:67] + "..."

        reason_line_h = 18
        rh = 28 + reason_line_h * len(wrapped)
        ry0 = h - rh - 6
        panel2 = img.copy()
        cv2.rectangle(panel2, (4, ry0), (w - 4, h - 4), (15, 15, 15), -1)
        cv2.addWeighted(panel2, 0.78, img, 0.22, 0, img)

        header = f"VLM [{source}] {age_str}"
        cv2.putText(img, header, (10, ry0 + 16),
                    self._FONT, 0.48, age_col, 1, cv2.LINE_AA)

        for i, line in enumerate(wrapped):
            cv2.putText(img, line, (10, ry0 + 34 + i * reason_line_h),
                        self._FONT, 0.42, (230, 230, 230), 1, cv2.LINE_AA)

        # ── Operator prompt (above reasoning) ──
        user_text = self._prompt_mgr.active_text()
        if user_text:
            uy = ry0 - 6
            cv2.rectangle(img, (4, uy - 22), (w - 4, uy), (0, 80, 160), -1)
            cv2.putText(img, f"[OP] {user_text[:80]}", (10, uy - 5),
                        self._FONT, 0.45, (255, 255, 255), 1, cv2.LINE_AA)

        # ── Image-centre crosshair ──
        cx, cy = w // 2, h // 2
        cv2.line(img, (cx - 20, cy), (cx + 20, cy), (0, 200, 0), 1)
        cv2.line(img, (cx, cy - 20), (cx, cy + 20), (0, 200, 0), 1)

        try:
            msg = self._bridge.cv2_to_imgmsg(img, 'bgr8')
            msg.header.stamp = self.get_clock().now().to_msg()
            self._dbg_pub.publish(msg)
        except Exception:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = VlmRaceAdvisorNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
