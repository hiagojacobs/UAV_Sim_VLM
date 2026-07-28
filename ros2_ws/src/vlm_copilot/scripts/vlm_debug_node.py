#!/usr/bin/python3
"""
vlm_debug_node.py — VLM Debug Visualizer for RViz2.

Modos:
  mock  — genera detecciones sintéticas periódicamente (sin Ollama).
  real  — suscribe a los outputs del VLM indoor advisor y los visualiza.

Publica:
  /vlm/vlm/debug/annotated_image  — sensor_msgs/Image    (vista en RViz Image display)
  /vlm/vlm/debug/markers          — visualization_msgs/MarkerArray (texto y puntos 3D)
  /vlm/vlm/debug/status           — std_msgs/String      (JSON de estado actual)

Suscribe:
  /camera/down/image_raw           — cámara inferior del dron
  /camera/forward/image_raw        — cámara frontal del dron
  /vlm/vlm/indoor/busy            — si el advisor VLM está ocupado
  /vlm/vlm/indoor/reasoning       — texto de razonamiento del VLM
  /vlm/qr_detected                — QR leído por el VLM

Uso rápido:
  # Modo mock (sin Ollama):
  ros2 run vlm_copilot vlm_debug_node.py --ros-args -p mode:=mock

  # Modo real (integrado con vlm_indoor_advisor):
  ros2 run vlm_copilot vlm_debug_node.py --ros-args -p mode:=real
"""

import json
import math
import threading
import time
from typing import Optional

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point

from vlm_copilot.node_logger import NodeLogger

_log = NodeLogger("VlmDebug", "cyan")

# ─── Colores BGR para OpenCV ───────────────────────────────────────────────────
_CYAN    = (255, 200,   0)
_GREEN   = (  0, 255,   0)
_ORANGE  = (  0, 165, 255)
_RED     = (  0,   0, 255)
_WHITE   = (255, 255, 255)
_GRAY    = (140, 140, 140)
_MAGENTA = (255,   0, 255)
_FONT    = cv2.FONT_HERSHEY_SIMPLEX


# ─── Detección sintética para modo mock ───────────────────────────────────────
class MockDetection:
    """Genera detecciones ficticias para testear RViz sin Ollama."""

    _LABELS = [
        "QR Code detected: T1=A",
        "Landing pad visible",
        "Line offset: -0.12",
        "Gate approaching (magenta)",
        "No object detected",
        "Tower identified",
    ]
    _COLORS_BGR = [_GREEN, _CYAN, _ORANGE, _MAGENTA, _GRAY, _RED]

    def __init__(self):
        self._idx = 0
        self._t   = time.monotonic()

    def tick(self, w: int, h: int) -> dict:
        """Devuelve dict con detección actual si pasó el intervalo (3s)."""
        now = time.monotonic()
        if now - self._t < 3.0:
            return {}
        self._t = now
        self._idx = (self._idx + 1) % len(self._LABELS)

        # Bounding box aleatoria pero coherente
        cx = int(w * 0.3 + (self._idx % 3) * w * 0.15)
        cy = int(h * 0.4 + (self._idx % 2) * h * 0.15)
        bw = int(w * 0.20)
        bh = int(h * 0.14)

        return {
            "label":      self._LABELS[self._idx],
            "confidence": round(0.65 + (self._idx % 4) * 0.08, 2),
            "bbox":       (cx - bw // 2, cy - bh // 2, bw, bh),  # x,y,w,h
            "center_px":  (cx, cy),
            "color":      self._COLORS_BGR[self._idx],
            "source":     "mock",
        }


# ─── Nodo principal ───────────────────────────────────────────────────────────
class VlmDebugNode(Node):

    def __init__(self):
        super().__init__("vlm_debug_node")

        # ── Parámetros ─────────────────────────────────────────────────
        p = self.declare_parameter
        p("mode",              "real")      # 'mock' | 'real'
        p("camera_topic",      "/camera/down/image_raw")
        p("frame_id",          "map")       # frame TF para los Markers
        p("debug_rate_hz",     4.0)
        p("marker_lifetime_s", 3.0)        # segundos que vive un Marker en RViz

        self._mode      = self.get_parameter("mode").value
        self._cam_topic = self.get_parameter("camera_topic").value
        self._frame_id  = self.get_parameter("frame_id").value
        self._rate      = max(0.5, self.get_parameter("debug_rate_hz").value)
        self._marker_lt = self.get_parameter("marker_lifetime_s").value

        # ── Estado interno ─────────────────────────────────────────────
        self._lock          = threading.Lock()
        self._bridge        = CvBridge()
        self._last_frame: Optional[np.ndarray] = None
        self._last_header   = None

        # Estado VLM (actualizado por callbacks)
        self._vlm_busy      = False
        self._vlm_reasoning = ""
        self._vlm_qr_text   = ""
        self._last_vlm_t    = 0.0
        self._query_count   = 0
        self._query_start_t = 0.0
        
        # Estado Copiloto Completo (JSON)
        self._copilot_data: dict = {}

        # Detección activa (mock o real)
        self._active_det: dict = {}
        self._mock = MockDetection()

        self._marker_seq = 0   # ID base para markers (incrementa por frame)

        # ── QoS ────────────────────────────────────────────────────────
        cam_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )
        rel_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
        )

        # ── Suscriptores ───────────────────────────────────────────────
        self.create_subscription(Image, self._cam_topic, self._img_cb, cam_qos)
        self.get_logger().info(f"[VlmDebug] Subscribed to camera: {self._cam_topic}")

        if self._mode == "real":
            self.create_subscription(
                Bool, "/vlm/vlm/indoor/busy", self._busy_cb, rel_qos)
            self.create_subscription(
                String, "/vlm/vlm/indoor/reasoning", self._reasoning_cb, rel_qos)
            self.create_subscription(
                String, "/vlm/qr_detected", self._qr_cb, rel_qos)
            self.create_subscription(
                String, "/vlm/vlm/indoor/copilot", self._copilot_cb, rel_qos)
            self.get_logger().info("[VlmDebug] MODE=real — waiting for VLM topics")
        else:
            self.get_logger().info("[VlmDebug] MODE=mock — generating synthetic detections")

        # ── Publicadores ───────────────────────────────────────────────
        self._img_pub     = self.create_publisher(
            Image,       "/vlm/vlm/debug/annotated_image", 1)
        self._marker_pub  = self.create_publisher(
            MarkerArray, "/vlm/vlm/debug/markers",         1)
        self._status_pub  = self.create_publisher(
            String,      "/vlm/vlm/debug/status",          rel_qos)

        # ── Timer de publicación ───────────────────────────────────────
        interval = 1.0 / self._rate
        self.create_timer(interval, self._publish_tick)

        _log.info(
            f"VlmDebugNode ready  mode={self._mode}  "
            f"cam={self._cam_topic}  rate={self._rate}Hz"
        )

    # ──────────────────────────────────────────────────────────────────
    #  Callbacks de entrada
    # ──────────────────────────────────────────────────────────────────

    def _img_cb(self, msg: Image):
        try:
            frame = self._bridge.imgmsg_to_cv2(msg, "bgr8")
            with self._lock:
                self._last_frame  = frame
                self._last_header = msg.header
        except Exception as e:
            self.get_logger().warn(f"[VlmDebug] Image decode error: {e}")

    def _busy_cb(self, msg: Bool):
        # Rising edge -> new query
        if msg.data and not self._vlm_busy:
            self._query_count += 1
            self._query_start_t = time.monotonic()
        self._vlm_busy = msg.data

    def _reasoning_cb(self, msg: String):
        if msg.data:
            self._vlm_reasoning = msg.data.strip()
            self._last_vlm_t    = time.monotonic()
            _log.info(f"VLM reasoning update: {self._vlm_reasoning[:80]}")

    def _qr_cb(self, msg: String):
        if msg.data:
            self._vlm_qr_text = msg.data.strip()
            self._last_vlm_t  = time.monotonic()
            _log.info(f"QR detected: {self._vlm_qr_text}")
            # Genera una "detección" visible en la imagen
            with self._lock:
                self._active_det = {
                    "label":      f"QR: {self._vlm_qr_text}",
                    "confidence": 1.0,
                    "bbox":       None,   # sin bbox real
                    "center_px":  None,
                    "color":      _GREEN,
                    "source":     "vlm",
                }

    def _copilot_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            with self._lock:
                self._copilot_data = data
                self._last_vlm_t = time.monotonic()  # Refrescar tiempo
        except Exception as e:
            self.get_logger().warn(f"[VlmDebug] Error parsing copilot JSON: {e}")

    # ──────────────────────────────────────────────────────────────────
    #  Loop de publicación
    # ──────────────────────────────────────────────────────────────────

    def _publish_tick(self):
        with self._lock:
            frame  = self._last_frame.copy()  if self._last_frame  is not None else None
            header = self._last_header

        if frame is None:
            self.get_logger().warn("[VlmDebug] No image received yet — is the bridge running?",
                                   throttle_duration_sec=10.0)
            return

        # ── Modo mock: generar detección sintética ─────────────────────
        if self._mode == "mock":
            h, w = frame.shape[:2]
            det = self._mock.tick(w, h)
            if det:
                with self._lock:
                    self._active_det = det
                    # Add mock copilot data alongside the active det to test UI
                    self._copilot_data = {
                        "fsm_state_observation": {"state_hint": "T1-Search Approach"},
                        "line_following": {"line_visible": True, "relative_position": "slightly right", "orientation_hint": "aligned"},
                        "gate_detection": {"gate_visible": False},
                        "cone_detection": {"cone_visible": True, "cone_count": 2, "recommended_action": "avoid_right"},
                        "navigation_advice": {"primary_visual_target": "line", "recommended_micro_action": "yaw_right"},
                        "debug_summary": "Mocking active."
                    }
                    self._last_vlm_t = time.monotonic()

        # ── Recuperar última detección activa ──────────────────────────
        with self._lock:
            det = dict(self._active_det)
            copilot = dict(self._copilot_data)
        age = time.monotonic() - self._last_vlm_t

        # ── Anotar imagen ──────────────────────────────────────────────
        annotated = self._annotate(frame, det, age, copilot)

        # ── Publicar imagen anotada ────────────────────────────────────
        try:
            img_msg = self._bridge.cv2_to_imgmsg(annotated, "bgr8")
            if header is not None:
                img_msg.header = header
            else:
                img_msg.header.stamp = self.get_clock().now().to_msg()
                img_msg.header.frame_id = self._frame_id
            self._img_pub.publish(img_msg)
        except Exception as e:
            self.get_logger().error(f"[VlmDebug] Image publish error: {e}")

        # ── Publicar markers ───────────────────────────────────────────
        markers = self._build_markers(det, annotated.shape)
        self._marker_pub.publish(markers)

        # ── Publicar status JSON ───────────────────────────────────────
        status = {
            "mode":      self._mode,
            "vlm_busy":  self._vlm_busy,
            "reasoning": self._vlm_reasoning[:80],
            "qr":        self._vlm_qr_text,
            "det_label": det.get("label", ""),
            "det_conf":  det.get("confidence", 0.0),
            "age_s":     round(age, 1),
            "stamp":     self.get_clock().now().to_msg().sec,
        }
        s_msg = String()
        s_msg.data = json.dumps(status)
        self._status_pub.publish(s_msg)

    # ──────────────────────────────────────────────────────────────────
    #  Anotación de imagen (OpenCV)
    # ──────────────────────────────────────────────────────────────────

    def _annotate(self, frame: np.ndarray, det: dict, age: float, copilot: dict) -> np.ndarray:
        img = frame.copy()
        h, w = img.shape[:2]

        # ─ VISUAL INDICATOR FOR VIDEO RECORDING ─
        pulse_alpha = 0.0
        elapsed = 0.0
        if self._vlm_busy:
            t_now = time.monotonic()
            pulse_alpha = (math.sin(t_now * 15.0) + 1.0) / 2.0
            elapsed = t_now - (self._query_start_t if self._query_start_t > 0 else t_now)
            
            # Subtle Glowing bright orange border
            border_thick = int(6 + 8 * pulse_alpha)
            cv2.rectangle(img, (0, 0), (w-1, h-1), (0, 120, 255), border_thick)

        # ─ Barra de encabezado ─
        mode_str = "MOCK" if self._mode == "mock" else "REAL"
        busy_str = " [VLM BUSY]" if self._vlm_busy else ""
        header   = f"VLM Debug ({mode_str}){busy_str}  |  {self.get_clock().now().to_msg().sec}"
        cv2.rectangle(img, (0, 0), (w, 26), (20, 20, 20), -1)
        cv2.putText(img, header, (6, 18), _FONT, 0.45, _CYAN, 1)

        # ─ Crosshair central ─
        cx, cy = w // 2, h // 2
        cv2.line(img, (cx - 18, cy), (cx + 18, cy), _GRAY, 1)
        cv2.line(img, (cx, cy - 18), (cx, cy + 18), _GRAY, 1)

        # ─ Detección activa ─
        if det:
            color = det.get("color", _GREEN)
            label = det.get("label", "?")
            conf  = det.get("confidence", 0.0)

            # Bounding box
            bbox = det.get("bbox")
            if bbox is not None:
                x, y, bw, bh = bbox
                # Clamp dentro de la imagen
                x  = max(0, min(x, w - 1))
                y  = max(0, min(y, h - 1))
                bw = min(bw, w - x)
                bh = min(bh, h - y)
                cv2.rectangle(img, (x, y), (x + bw, y + bh), color, 2)
                # Label sobre el bbox
                lbl_txt = f"{label}  {conf:.2f}"
                (tw, th), _ = cv2.getTextSize(lbl_txt, _FONT, 0.45, 1)
                by = max(y - 4, th + 4)
                cv2.rectangle(img, (x, by - th - 3), (x + tw + 4, by + 3), (20, 20, 20), -1)
                cv2.putText(img, lbl_txt, (x + 2, by), _FONT, 0.45, color, 1)

            # Punto central
            cp = det.get("center_px")
            if cp is not None:
                cv2.circle(img, cp, 8, color, -1)
                cv2.circle(img, cp, 14, color, 2)

        # ─ Panel de estado VLM (esquina inferior izquierda) ─
        panel_lines = []
        if self._vlm_reasoning:
            # Partir en líneas de ≤50 caracteres
            r = self._vlm_reasoning
            while len(r) > 50:
                panel_lines.append(r[:50])
                r = r[50:]
            if r:
                panel_lines.append(r)
        if self._vlm_qr_text:
            panel_lines.append(f"QR: {self._vlm_qr_text}")

        age_str = f"VLM age: {age:.1f}s" if self._last_vlm_t > 0 else "VLM: waiting..."
        panel_lines.append(age_str)
        panel_lines.append(f"Queries Fired: {self._query_count}")
        timer_txt = f"Live Latency: [ {elapsed:.1f}s ]" if self._vlm_busy else "Live Latency: [ -- ]"
        panel_lines.append(timer_txt)

        lh = 16
        pad = 6
        ph = len(panel_lines) * lh + pad * 2
        overlay = img.copy()
        # Caja panel izquierdo (clásico)
        cv2.rectangle(overlay, (4, h - ph - 4), (max(w//2, 300), h - 4), (20, 20, 20), -1)
        
        # ── PANEL COPILOTO VISUAL ──
        if copilot:
            copilot_lines = ["-- VISUAL COPILOT --"]
            adv = copilot.get("navigation_advice", {})
            fsm = copilot.get("fsm_state_observation", {})
            line = copilot.get("line_following", {})
            cone = copilot.get("cone_detection", {})
            gate = copilot.get("gate_detection", {})
            
            copilot_lines.append(f"Target: {adv.get('primary_visual_target', 'none')} | Act: {adv.get('recommended_micro_action', 'hold')}")
            if line.get("line_visible"):
                copilot_lines.append(f"Line: {line.get('relative_position','?')} | {line.get('orientation_hint','?')}")
            if cone.get("cone_visible"):
                copilot_lines.append(f"Cones: {cone.get('cone_count',0)} | {cone.get('recommended_action','?')}")
            if gate.get("gate_visible"):
                copilot_lines.append(f"Gate: {gate.get('relative_position','?')} | Center: {gate.get('gate_centered',False)}")
            
            copilot_lines.append(f"FSM Hint: {fsm.get('state_hint', '?')}")
            
            ch = len(copilot_lines) * lh + pad * 2
            cw = 350
            # Caja panel derecho (copilot)
            cv2.rectangle(overlay, (w - cw - 4, h - ch - 4), (w - 4, h - 4), (10, 30, 40), -1)
            
            # Dibujar textos copilot
            cv2.addWeighted(overlay, 0.75, img, 0.25, 0, img)
            for i, text in enumerate(copilot_lines):
                y = h - ch - 4 + pad + (i + 1) * lh
                col = _CYAN if i == 0 else _GREEN
                cv2.putText(img, text, (w - cw + 8, y), _FONT, 0.40, col, 1)
        else:
            cv2.addWeighted(overlay, 0.75, img, 0.25, 0, img)

        # Dibujar textos panel izquierdo
        for i, line_txt in enumerate(panel_lines):
            y = h - ph - 4 + pad + (i + 1) * lh
            cv2.putText(img, line_txt, (8, y), _FONT, 0.36, _WHITE, 1)

        return img

    # ──────────────────────────────────────────────────────────────────
    #  Construcción de MarkerArray para RViz
    # ──────────────────────────────────────────────────────────────────

    def _build_markers(self, det: dict, shape: tuple) -> MarkerArray:
        """Genera markers 3D en el frame TF configurado.

        Publica:
          - Esfera en la posición estimada (bajo el dron, z=0)
          - Texto flotante con label y confianza
        """
        arr = MarkerArray()
        now = self.get_clock().now().to_msg()
        lt_sec = int(self._marker_lt)
        lt_ns  = int((self._marker_lt - lt_sec) * 1e9)

        self._marker_seq += 10  # saltar en 10 para dejar espacio

        if not det:
            # Publicar un marker DELETE para limpiar todos los anteriores
            del_m = Marker()
            del_m.header.frame_id = self._frame_id
            del_m.header.stamp    = now
            del_m.ns              = "vlm_debug"
            del_m.id              = 0
            del_m.action          = Marker.DELETEALL
            arr.markers.append(del_m)
            return arr

        color32 = det.get("color", _GREEN)            # BGR
        r = color32[2] / 255.0
        g = color32[1] / 255.0
        b = color32[0] / 255.0

        # ─ Esfera de posición ─
        sphere = Marker()
        sphere.header.frame_id = self._frame_id
        sphere.header.stamp    = now
        sphere.ns              = "vlm_debug"
        sphere.id              = self._marker_seq
        sphere.type            = Marker.SPHERE
        sphere.action          = Marker.ADD
        sphere.pose.position.x = 0.0   # bajo el dron en el frame map
        sphere.pose.position.y = 0.0
        sphere.pose.position.z = 0.05  # ligeramente sobre el suelo
        sphere.pose.orientation.w = 1.0
        sphere.scale.x = 0.25
        sphere.scale.y = 0.25
        sphere.scale.z = 0.10
        sphere.color.r = r
        sphere.color.g = g
        sphere.color.b = b
        sphere.color.a = 0.85
        sphere.lifetime.sec     = lt_sec
        sphere.lifetime.nanosec = lt_ns
        arr.markers.append(sphere)

        # ─ Texto flotante ─
        label = det.get("label", "?")
        conf  = det.get("confidence", 0.0)

        txt = Marker()
        txt.header.frame_id = self._frame_id
        txt.header.stamp    = now
        txt.ns              = "vlm_debug"
        txt.id              = self._marker_seq + 1
        txt.type            = Marker.TEXT_VIEW_FACING
        txt.action          = Marker.ADD
        txt.pose.position.x = 0.0
        txt.pose.position.y = 0.0
        txt.pose.position.z = 0.50   # texto sobre la esfera
        txt.pose.orientation.w = 1.0
        txt.scale.z             = 0.12   # altura del texto en m
        txt.color.r             = r
        txt.color.g             = g
        txt.color.b             = b
        txt.color.a             = 1.0
        txt.text                = f"{label}\nconf: {conf:.2f}"
        txt.lifetime.sec        = lt_sec
        txt.lifetime.nanosec    = lt_ns
        arr.markers.append(txt)

        # ─ Línea desde el dron hasta la detección ─
        line = Marker()
        line.header.frame_id = self._frame_id
        line.header.stamp    = now
        line.ns              = "vlm_debug"
        line.id              = self._marker_seq + 2
        line.type            = Marker.LINE_STRIP
        line.action          = Marker.ADD
        p1 = Point(); p1.x = 0.0; p1.y = 0.0; p1.z = 0.05
        p2 = Point(); p2.x = 0.0; p2.y = 0.0; p2.z = 0.50
        line.points.append(p1)
        line.points.append(p2)
        line.scale.x     = 0.02
        line.color.r     = r
        line.color.g     = g
        line.color.b     = b
        line.color.a     = 0.60
        line.lifetime.sec     = lt_sec
        line.lifetime.nanosec = lt_ns
        arr.markers.append(line)

        return arr


# ─── Entry point ──────────────────────────────────────────────────────────────

def main(args=None):
    rclpy.init(args=args)
    node = VlmDebugNode()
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


if __name__ == "__main__":
    main()
