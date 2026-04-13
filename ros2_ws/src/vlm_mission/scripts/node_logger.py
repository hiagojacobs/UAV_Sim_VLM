#!/usr/bin/python3
"""
Reusable colored console logger for VLM mission ROS2 nodes.

Usage:
    from node_logger import NodeLogger
    log = NodeLogger("MyNode", "cyan")
    log.info("started")       # [MyNode] started
    log.warn("low battery")   # [MyNode] Warning: low battery
    log.error("crash!")        # [MyNode] Error: crash!
    log.info("pose", throttle=0.5)  # throttled to once per 0.5s

All messages are also appended to ~/vlm_logs/mission.log (plain text,
no ANSI codes, with ISO timestamps).  The log file is truncated
automatically by the launch files before any nodes start.
"""

import os
import re
import time
from datetime import datetime

COLORS = {
    'red':     '\033[91m',
    'green':   '\033[92m',
    'yellow':  '\033[93m',
    'blue':    '\033[94m',
    'magenta': '\033[95m',
    'cyan':    '\033[96m',
    'white':   '\033[97m',
    'orange':  '\033[38;5;208m',
}
WARN_COLOR = '\033[93m'
ERR_COLOR = '\033[91m'
RESET = '\033[0m'

_ANSI_RE = re.compile(r'\033\[[0-9;]*m')

_LOG_DIR = os.path.expanduser('~/vlm_logs')
_LOG_FILE = os.path.join(_LOG_DIR, 'mission.log')

def _ensure_log_dir():
    os.makedirs(_LOG_DIR, exist_ok=True)

def clear_mission_log():
    """Truncate the shared mission log and write a session header."""
    _ensure_log_dir()
    with open(_LOG_FILE, 'w') as f:
        f.write(f'=== Mission session started at {datetime.now().isoformat()} ===\n')


class NodeLogger:
    """Colored console logger with per-message throttle support and file logging."""

    def __init__(self, name: str, color: str = 'white'):
        """
        Args:
            name:  Node label shown in brackets, e.g. "Navigation".
            color: One of: red, green, yellow, blue, magenta, cyan, white, orange.
        """
        self._name = name
        self._color = COLORS.get(color.lower(), COLORS['white'])
        self._throttle_table: dict[str, float] = {}
        _ensure_log_dir()

    def _should_log(self, key: str, throttle: float | None) -> bool:
        if throttle is None:
            return True
        now = time.time()
        last = self._throttle_table.get(key)
        if last is not None and now - last < throttle:
            return False
        self._throttle_table[key] = now
        return True

    def _write_to_file(self, level: str, text: str):
        try:
            ts = datetime.now().strftime('%H:%M:%S.%f')[:-3]
            clean = _ANSI_RE.sub('', text)
            with open(_LOG_FILE, 'a') as f:
                f.write(f'{ts} [{self._name}] {level}: {clean}\n')
        except OSError:
            pass

    def info(self, text: str, *, throttle: float | None = None):
        if self._should_log(text, throttle):
            print(f"{self._color}[{self._name}] {text}{RESET}", flush=True)
            self._write_to_file('INFO', text)

    def warn(self, text: str, *, throttle: float | None = None):
        if self._should_log(text, throttle):
            print(f"{WARN_COLOR}[{self._name}] Warning: {text}{RESET}", flush=True)
            self._write_to_file('WARN', text)

    def error(self, text: str, *, throttle: float | None = None):
        if self._should_log(text, throttle):
            print(f"{ERR_COLOR}[{self._name}] Error: {text}{RESET}", flush=True)
            self._write_to_file('ERROR', text)
