"""
user_prompt.py — In-flight operator prompt manager.

Responsible for:
  - Subscribing to /vlm/vlm/user_prompt (String).
  - Storing the active instruction with a time-to-live (TTL).
  - Publishing /vlm/vlm/user_prompt_active (Bool) on every change.
  - Providing active_text() for VLM prompt injection.

No mission logic lives here.
"""

import time

from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import Bool, String

_CLEAR_KEYWORDS = frozenset({"", "clear", "reset", "none", "cancel"})

_REL_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.RELIABLE,
    history=QoSHistoryPolicy.KEEP_LAST, depth=10)


class UserPromptManager:
    """Manages operator instructions that are injected into VLM prompts.

    Usage::

        pm = UserPromptManager(node, ttl_sec=60.0)

        # In the VLM worker context:
        instruction = pm.active_text()   # "" if none or expired
    """

    def __init__(self, node: Node, *, ttl_sec: float = 60.0):
        self._node   = node
        self._ttl    = ttl_sec
        self._text   = ""
        self._ts     = 0.0   # monotonic timestamp of last set

        self._active_pub = node.create_publisher(
            Bool, "/vlm/vlm/user_prompt_active", _REL_QOS)

        node.create_subscription(
            String, "/vlm/vlm/user_prompt",
            self._on_prompt, _REL_QOS)

    # ------------------------------------------------------------------ API

    def active_text(self) -> str:
        """Return the current operator instruction, or '' if expired / unset."""
        if not self._text:
            return ""
        if self._ttl > 0 and (time.monotonic() - self._ts) > self._ttl:
            self._expire()
            return ""
        return self._text

    def time_remaining(self) -> float:
        """Seconds until the active prompt expires (0 if none active)."""
        if not self._text:
            return 0.0
        elapsed = time.monotonic() - self._ts
        return max(0.0, self._ttl - elapsed)

    def clear(self) -> None:
        """Programmatically clear the active instruction."""
        self._expire()

    # ---------------------------------------------------------------- Internal

    def _on_prompt(self, msg: String) -> None:
        text = msg.data.strip()
        if text.lower() in _CLEAR_KEYWORDS:
            if self._text:
                self._node.get_logger().info("[USER PROMPT] Cleared")
            self._expire()
        else:
            self._text = text
            self._ts   = time.monotonic()
            self._node.get_logger().info(f"[USER PROMPT] Active: \"{text}\"")
            self._active_pub.publish(Bool(data=True))

    def _expire(self) -> None:
        self._text = ""
        self._ts   = 0.0
        self._active_pub.publish(Bool(data=False))
