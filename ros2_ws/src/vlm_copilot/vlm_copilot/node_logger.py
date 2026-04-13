"""
node_logger.py — Colored console logger for vlm_copilot nodes.

Same API as vlm_mission's node_logger so both packages behave consistently.

Usage::

    from vlm_copilot.node_logger import NodeLogger
    _log = NodeLogger("VlmMission", "cyan")

    _log.info("Armed and climbing")
    _log.warn("VLM result stale", throttle=5.0)
    _log.error("Pose timeout — emergency land")
    _log.state("VLM_SEARCHING", "VLM_APPROACHING")
    _log.vlm(action="approach", conf=0.87, source="CV", reasoning="marker visible right")

All output is also written to ~/vlm_logs/vlm_mission.log (plain text, no ANSI,
with ISO timestamps).  The log file is truncated by the launch file at startup.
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
WARN_COLOR  = '\033[93m'
ERR_COLOR   = '\033[91m'
STATE_COLOR = '\033[96m'   # cyan for state transitions
VLM_COLOR   = '\033[95m'   # magenta for VLM events
RESET       = '\033[0m'

_ANSI_RE = re.compile(r'\033\[[0-9;]*m')

_LOG_DIR  = os.path.expanduser('~/vlm_logs')
_VLM_LOG_FILE = os.path.join(_LOG_DIR, 'vlm_mission.log')
_MISSION_LOG_FILE = os.path.join(_LOG_DIR, 'mission.log')


def _ensure_log_dir():
    os.makedirs(_LOG_DIR, exist_ok=True)


def clear_vlm_log():
    """Truncate the VLM mission log and write a session header."""
    _ensure_log_dir()
    with open(_VLM_LOG_FILE, 'w') as f:
        f.write(
            f'=== VLM Mission session started at '
            f'{datetime.now().isoformat()} ===\n'
        )


class NodeLogger:
    """Colored console + file logger with per-message throttle support.

    Args:
        name:  Label shown in brackets, e.g. "VlmMission".
        color: One of: red, green, yellow, blue, magenta, cyan, white, orange.
    """

    def __init__(self, name: str, color: str = 'white',
                 log_file: str = 'vlm'):
        self._name  = name
        self._color = COLORS.get(color.lower(), COLORS['white'])
        self._throttle_table: dict[str, float] = {}
        self._log_path = (
            _MISSION_LOG_FILE if log_file == 'mission' else _VLM_LOG_FILE)
        _ensure_log_dir()

    # ----------------------------------------------------------------- public

    def info(self, text: str, *, throttle: float | None = None):
        if self._should_log(text, throttle):
            print(f"{self._color}[{self._name}] {text}{RESET}")
            self._write('INFO', text)

    def warn(self, text: str, *, throttle: float | None = None):
        if self._should_log(text, throttle):
            print(f"{WARN_COLOR}[{self._name}] Warning: {text}{RESET}")
            self._write('WARN', text)

    def error(self, text: str, *, throttle: float | None = None):
        if self._should_log(text, throttle):
            print(f"{ERR_COLOR}[{self._name}] Error: {text}{RESET}")
            self._write('ERROR', text)

    def state(self, from_state: str, to_state: str):
        """Log a state machine transition in a distinct colour."""
        text = f"{from_state} → {to_state}"
        print(f"{STATE_COLOR}[{self._name}] [SM] {text}{RESET}")
        self._write('STATE', text)

    def vlm(
        self,
        *,
        action: str,
        conf: float,
        source: str = "VLM",
        reasoning: str = "",
    ):
        """Log one VLM inference result (action + confidence + source)."""
        text = (
            f"[{source}] action={action}  conf={conf:.2f}"
            + (f"  \"{reasoning}\"" if reasoning else "")
        )
        print(f"{VLM_COLOR}[{self._name}] {text}{RESET}")
        self._write('VLM', text)

    # ---------------------------------------------------------------- private

    def _should_log(self, key: str, throttle: float | None) -> bool:
        if throttle is None:
            return True
        now  = time.time()
        last = self._throttle_table.get(key)
        if last is not None and now - last < throttle:
            return False
        self._throttle_table[key] = now
        return True

    def _write(self, level: str, text: str):
        try:
            ts    = datetime.now().strftime('%H:%M:%S.%f')[:-3]
            clean = _ANSI_RE.sub('', text)
            with open(self._log_path, 'a') as f:
                f.write(f'{ts} [{self._name}] {level}: {clean}\n')
        except OSError:
            pass
