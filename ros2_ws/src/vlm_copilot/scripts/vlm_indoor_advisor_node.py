#!/usr/bin/python3
"""
vlm_indoor_advisor_node.py — VLM Indoor Mission Advisor for VLM Autonomous Race.

This node replaces the classical OpenCV QR reader and optionally Target Detection 
for the Indoor Mission (QR codes, Tower Inspection, Building Scan).

It publishes to the same topics as the classical nodes:
  - /vlm/qr_detected (String)
"""

import json
import math
import threading
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String, Float32
from geometry_msgs.msg import Point, PoseStamped

from vlm_copilot.node_logger   import NodeLogger
from vlm_copilot.indoor_prompts import render_qr_scanner, render_target_centering, render_visual_copilot
from vlm_copilot.vlm_client    import call_ollama_raw, encode_image, VlmTimeoutError
from vlm_copilot.dual_cam      import compose_dual_frame

_log = NodeLogger("VlmIndoorAdvisor", "magenta")

class VlmIndoorAdvisorNode(Node):

    def __init__(self):
        super().__init__('vlm_indoor_advisor_node')

        # ── Parameters ────────────────────────────────────────────────
        p = self.declare_parameter
        p('ollama_url',                'http://localhost:11434')
        p('vlm_model',                 'llama3.2-vision:11b')
        p('vlm_timeout_sec',           60.0)
        p('vlm_image_quality',         80)
        p('vlm_image_max_width',       640)
        
        # QR Scanning params
        p('qr_scan_interval_sec',      2.0)
        p('use_front_camera',          False)

        # Debug params
        p('publish_debug_image',       True)
        p('debug_rate_hz',             2.0)

        self._url         = self.get_parameter('ollama_url').value
        self._model       = self.get_parameter('vlm_model').value
        self._timeout     = self.get_parameter('vlm_timeout_sec').value
        self._quality     = self.get_parameter('vlm_image_quality').value
        self._max_w       = self.get_parameter('vlm_image_max_width').value
        self._qr_interval = self.get_parameter('qr_scan_interval_sec').value
        self._use_front   = self.get_parameter('use_front_camera').value
        
        self._pub_debug   = self.get_parameter('publish_debug_image').value
        self._dbg_interval = 1.0 / max(0.1, self.get_parameter('debug_rate_hz').value)

        # ── Internal state ────────────────────────────────────────────
        self._lock         = threading.Lock()
        self._bridge       = CvBridge()

        self._fwd_frame    = None
        self._dwn_frame    = None

        self._last_qr_call = 0.0
        self._busy         = False
        self._mission_state = "IDLE"
        self._current_pose = None
        
        self._last_qr_text = ""
        self._inspection_qr_found = set()
        self._last_vlm_res = "Waiting..."
        self._last_vlm_time = 0.0
        self._last_dbg_pub = 0.0
        
        self._query_count = 0
        self._query_start_t = 0.0

        # ── Subscribers ───────────────────────────────────────────────
        cam_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST, depth=1)
            
        self.create_subscription(
            Image, '/camera/forward/image_raw', self._fwd_cb, cam_qos)
        self.create_subscription(
            Image, '/camera/down/image_raw', self._dwn_cb, cam_qos)
            
        self.create_subscription(
            Bool, '/vlm/use_front_camera', self._camera_switch_cb, 10)
            
        self.create_subscription(
            String, '/vlm/mission_status', self._mission_status_cb, 10)

        self.create_subscription(
            PoseStamped, '/mavros/local_position/pose', self._pose_cb, 10)

        # ── Publishers ────────────────────────────────────────────────
        self._qr_pub = self.create_publisher(String, '/vlm/qr_detected', 10)
        self._qr_nav_pub = self.create_publisher(String, '/vlm/vision/qr_data', 10)
        self._qr_nav_below_pub = self.create_publisher(String, '/vlm/vision/qr_below_data', 10)
        self._target_center_pub = self.create_publisher(Point, '/vlm/vision/t1_marker_center', 10)
        self._busy_pub = self.create_publisher(Bool, '/vlm/vlm/indoor/busy', 10)
        self._dbg_pub = self.create_publisher(Image, '/vlm/vlm/indoor/debug_image', 1)
        self._copilot_pub = self.create_publisher(String, '/vlm/vlm/indoor/copilot', 10)

        # ── Decision timer ────────────────────────────────────────────
        self.create_timer(0.5, self._decision_tick)

        _log.info(f"VLM Indoor Advisor ready - model={self._model}")

    def _fwd_cb(self, msg: Image):
        try:
            frame = self._bridge.imgmsg_to_cv2(msg, 'bgr8')
            with self._lock:
                self._fwd_frame = frame
        except Exception:
            pass

    def _dwn_cb(self, msg: Image):
        try:
            frame = self._bridge.imgmsg_to_cv2(msg, 'bgr8')
            with self._lock:
                self._dwn_frame = frame
        except Exception:
            pass

    def _mission_status_cb(self, msg: String):
        self._mission_state = msg.data

    def _pose_cb(self, msg: PoseStamped):
        with self._lock:
            self._current_pose = msg

    def _camera_switch_cb(self, msg: Bool):
        try:
            parts = msg.data.split('|')
            for part in parts:
                if part.startswith('STATE:'):
                    self._mission_state = part[6:]
        except Exception:
            pass

    def _decision_tick(self):
        now = time.monotonic()
        self._busy_pub.publish(Bool(data=self._busy))
        
        # Publish debug image
        if self._pub_debug and (now - self._last_dbg_pub) >= self._dbg_interval:
            self._last_dbg_pub = now
            with self._lock:
                fwd = self._fwd_frame
                dwn = self._dwn_frame
            
            if fwd is not None or dwn is not None:
                try:
                    if fwd is not None and dwn is not None:
                        frame = compose_dual_frame(fwd, dwn, max_total_width=800)
                    else:
                        frame = (fwd if fwd is not None else dwn).copy()
                    self._publish_debug(frame)
                except Exception as e:
                    _log.warn(f"Debug render error: {e}")

        if self._busy:
            return

        # The VLM indoor mission scans QRs on the floor while moving,
        # and on the targets (Tower/Building).
        inactive_states = ['IDLE', 'WAITING_FOR_FCU', 'LANDED', 'RTL_H']
        
        if self._mission_state not in inactive_states and (now - self._last_qr_call) > self._qr_interval:
            with self._lock:
                frame = self._fwd_frame if self._use_front else self._dwn_frame
            
            if frame is not None:
                self._last_qr_call = now
                self._busy = True
                
                self._query_count += 1
                self._query_start_t = now
                
                # Capture current pose to send with the VLM result
                # to compensate for latency in navigation nodes
                snap_pose = None
                with self._lock:
                    if self._current_pose is not None:
                        snap_pose = (self._current_pose.pose.position.x, 
                                     self._current_pose.pose.position.y)
                
                _log.info(f"Triggering VLM QR Scan (State: {self._mission_state}, Cam: {'Front' if self._use_front else 'Down'})")
                threading.Thread(
                    target=self._qr_scan_worker,
                    args=(frame.copy(), snap_pose),
                    daemon=True).start()

    def _qr_scan_worker(self, frame, snap_pose):
        try:
            start_t = time.monotonic()
            b64 = encode_image(frame, quality=self._quality, max_width=self._max_w)
            prompt = render_visual_copilot()
            
            resp = call_ollama_raw(
                url=self._url,
                model=self._model,
                prompt=prompt,
                image_b64=b64,
                timeout=self._timeout,
                format="json"
            )
            
            dt = time.monotonic() - start_t
            self._last_vlm_time = time.monotonic()
            
            data = resp
            data["vlm_latency"] = dt
            
            # Publicar el JSON completo para el nodo de debug / fsm extendida
            copilot_msg = String()
            copilot_msg.data = json.dumps(data)
            self._copilot_pub.publish(copilot_msg)

            # Mantener compatibilidad estricta con el viejo /vlm/qr_detected
            qr_visible = data.get("qr_visible", False) or data.get("qr_found", False)
            if qr_visible:
                text = str(data.get("qr_data", data.get("qr_text", ""))).strip()
                if text and text.lower() not in ["null", "none", ""]:
                    _log.info(f"VLM read QR in {dt:.1f}s: '{text}'")
                    
                    # Embed metadata for navigation node (latency and capture position)
                    meta = f"|lat:{dt:.2f}"
                    if snap_pose:
                        meta += f"|pos:{snap_pose[0]:.2f},{snap_pose[1]:.2f}"
                    
                    # Also include the relative position described by VLM
                    qr_pos_name = str(data.get("qr_pos", "none")).lower()
                    if qr_pos_name != "none":
                        meta += f"|pos_name:{qr_pos_name}"
                    
                    full_msg = text + meta
                    
                    self._last_vlm_res = f"QR FOUND: {text}"
                    msg = String()
                    msg.data = full_msg
                    self._qr_pub.publish(msg)
                    self._qr_nav_pub.publish(msg)
                    self._qr_nav_below_pub.publish(msg)
                else:
                    self._last_vlm_res = "QR Not detected"
            else:
                self._last_vlm_res = "No QR in frame"
                _log.info(f"VLM scan ({dt:.1f}s): No QR found.")
                
        except VlmTimeoutError:
            self._last_vlm_res = "VLM Error: Timeout"
            _log.warn("VLM timeout during QR scan")
        except Exception as e:
            self._last_vlm_res = f"VLM Error: {e}"
            _log.error(f"VLM worker error: {e}")
        finally:
            self._busy = False

    def _publish_debug(self, img: np.ndarray):
        h, w = img.shape[:2]
        now = time.monotonic()
        
        # ── Top Banner (Mission Status) ──
        cv2.rectangle(img, (0, 0), (w, 35), (15, 15, 15), -1)
        status_txt = f"VLM INDOOR MISSION | {self._mission_state} | Model: {self._model}"
        cv2.putText(img, status_txt, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2, cv2.LINE_AA)
        
        # ── Status Panel (Left Side) ──
        y0, lw, lh = 45, 300, 95
        overlay = img.copy()
        
        # ─ VISUAL INDICATOR FOR VIDEO RECORDING ─
        pulse_alpha = 0.0
        elapsed = 0.0
        if self._busy:
            pulse_alpha = (math.sin(now * 15.0) + 1.0) / 2.0
            elapsed = now - (self._query_start_t if self._query_start_t > 0 else now)
            
            # Subtle Glowing bright orange border
            border_thick = int(6 + 8 * pulse_alpha)
            cv2.rectangle(img, (0, 0), (w-1, h-1), (0, 120, 255), border_thick)

        cv2.rectangle(overlay, (5, y0), (5 + lw, y0 + lh), (20, 20, 20), -1)
        cv2.addWeighted(overlay, 0.7, img, 0.3, 0, img)
        
        cam_source = "FRONT" if self._use_front else "DOWN"
        vlm_status = "BUSY (Thinking...)" if self._busy else "IDLE (Waiting)"
        vlm_col = (0, 165 + int(90 * pulse_alpha), 255) if self._busy else (0, 255, 0)
        
        cv2.putText(img, f"Camera: {cam_source}", (15, y0 + 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1, cv2.LINE_AA)
        cv2.putText(img, f"Status: {vlm_status}", (15, y0 + 40), cv2.FONT_HERSHEY_SIMPLEX, 0.5, vlm_col, 1, cv2.LINE_AA)
        cv2.putText(img, f"Queries Fired: {self._query_count}", (15, y0 + 60), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 150, 0), 1, cv2.LINE_AA)
        
        # Live Stopwatch
        timer_col = (0, 120 + int(135 * pulse_alpha), 255) if self._busy else (100, 100, 100)
        timer_txt = f"Live Latency: [ {elapsed:.1f}s ]" if self._busy else "Live Latency: [ -- ]"
        cv2.putText(img, timer_txt, (15, y0 + 80), cv2.FONT_HERSHEY_SIMPLEX, 0.5, timer_col, 2 if self._busy else 1, cv2.LINE_AA)
        
        # ── Bottom Panel (VLM Reasoning / Result) ──
        rh = 60
        ry0 = h - rh - 10
        cv2.rectangle(img, (5, ry0), (w - 5, h - 5), (10, 10, 10), -1)
        cv2.rectangle(img, (5, ry0), (w - 5, h - 5), (50, 50, 50), 1) # border
        
        age = now - self._last_vlm_time if self._last_vlm_time > 0 else 0
        age_str = f"{age:.1f}s ago" if self._last_vlm_time > 0 else "N/A"
        
        header = f"LAST VLM RESULT [{age_str}]:"
        cv2.putText(img, header, (15, ry0 + 20), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (100, 200, 255), 1, cv2.LINE_AA)
        
        res_color = (0, 255, 0) if "FOUND" in self._last_vlm_res else (255, 255, 255)
        cv2.putText(img, self._last_vlm_res, (15, ry0 + 45), cv2.FONT_HERSHEY_SIMPLEX, 0.55, res_color, 2, cv2.LINE_AA)

        # ── Central Crosshair ──
        cx, cy = w // 2, h // 2
        cv2.line(img, (cx - 15, cy), (cx + 15, cy), (0, 255, 0), 1)
        cv2.line(img, (cx, cy - 15), (cx, cy + 15), (0, 255, 0), 1)

        try:
            msg = self._bridge.cv2_to_imgmsg(img, 'bgr8')
            msg.header.stamp = self.get_clock().now().to_msg()
            self._dbg_pub.publish(msg)
        except Exception:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = VlmIndoorAdvisorNode()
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
