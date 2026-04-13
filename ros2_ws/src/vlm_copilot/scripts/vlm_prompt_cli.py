#!/usr/bin/python3
"""
vlm_prompt_cli — In-flight VLM Prompt Interface (Race Edition)
================================================================
Interactive terminal that lets the operator send natural-language instructions
to the VLM Race Advisor while the drone is racing.  Instructions are published
to /vlm/vlm/user_prompt and get injected into every VLM inference call until
they expire or are cleared.

Usage:
  ros2 run vlm_copilot vlm_prompt_cli.py

Commands:
  <text>    — set new operator instruction (replaces previous)
  clear     — remove the active instruction
  status    — show current VLM + race state
  help      — print this help
  quit/exit — exit the CLI (drone keeps flying with last instruction)

Examples:
  >> gate 3 is top_entry
  >> the line curves to the left ahead
  >> ignore the red object, it is not a gate
  >> clear
"""

import threading
import sys
import readline      # enables arrow-key history for input()
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from std_msgs.msg import Bool, Float64, String

_R  = "\033[91m"
_G  = "\033[92m"
_Y  = "\033[93m"
_B  = "\033[94m"
_M  = "\033[95m"
_C  = "\033[96m"
_W  = "\033[97m"
_DIM = "\033[2m"
_RST = "\033[0m"
_BOLD = "\033[1m"

CLEAR_KEYWORDS = {'clear', 'reset', 'none', 'cancel', ''}


def _color_val(val: str, palette: dict) -> str:
    color = palette.get(val, _W)
    return f"{color}{val}{_RST}"


class PromptCliNode(Node):

    def __init__(self):
        super().__init__('vlm_prompt_cli')

        be_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST, depth=5)
        rel_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST, depth=5)

        self._prompt_pub = self.create_publisher(
            String, '/vlm/vlm/user_prompt', rel_qos)

        self._gate_mode     = "—"
        self._line_recovery = "—"
        self._reasoning     = "—"
        self._speed_factor  = 1.0
        self._busy          = False
        self._prompt_active = False
        self._race_status   = "—"
        self._steering      = "—"
        self._return_guide  = "—"

        self.create_subscription(
            String, '/vlm/vlm/race/gate_mode',
            lambda m: setattr(self, '_gate_mode', m.data), be_qos)
        self.create_subscription(
            String, '/vlm/vlm/race/line_recovery',
            lambda m: setattr(self, '_line_recovery', m.data), be_qos)
        self.create_subscription(
            String, '/vlm/vlm/race/reasoning',
            lambda m: setattr(self, '_reasoning', m.data), be_qos)
        self.create_subscription(
            Float64, '/vlm/vlm/race/speed_factor',
            lambda m: setattr(self, '_speed_factor', m.data), be_qos)
        self.create_subscription(
            Bool, '/vlm/vlm/race/busy',
            lambda m: setattr(self, '_busy', m.data), be_qos)
        self.create_subscription(
            Bool, '/vlm/vlm/user_prompt_active',
            lambda m: setattr(self, '_prompt_active', m.data), be_qos)
        self.create_subscription(
            String, '/vlm/race/status',
            lambda m: setattr(self, '_race_status', m.data), be_qos)
        self.create_subscription(
            String, '/vlm/vlm/race/steering',
            lambda m: setattr(self, '_steering', m.data), be_qos)
        self.create_subscription(
            String, '/vlm/vlm/race/return_guidance',
            lambda m: setattr(self, '_return_guide', m.data), be_qos)

    def send_prompt(self, text: str):
        self._prompt_pub.publish(String(data=text))

    def status_str(self) -> str:
        gate_colors = {
            'top_entry': _C, 'bottom_entry': _B, 'unknown': _DIM}
        line_colors = {
            'left': _Y, 'right': _Y, 'forward': _G, 'stop': _R}
        active_marker = (
            f"{_G}● ACTIVE{_RST}" if self._prompt_active
            else f"{_DIM}○ none{_RST}")
        busy_tag = f"{_M}[busy]{_RST}" if self._busy else f"{_G}idle{_RST}"

        race_info = self._race_status
        if len(race_info) > 80:
            race_info = race_info[:80] + "…"

        steer_info = self._steering
        if len(steer_info) > 60:
            steer_info = steer_info[:60] + "…"

        ret_info = self._return_guide
        if len(ret_info) > 60:
            ret_info = ret_info[:60] + "…"

        return (
            f"\n  {_BOLD}Race status:{_RST}  {_DIM}{race_info}{_RST}\n"
            f"  {_BOLD}Gate mode  :{_RST}  "
            f"{_color_val(self._gate_mode, gate_colors)}\n"
            f"  {_BOLD}Line recov.:{_RST}  "
            f"{_color_val(self._line_recovery, line_colors)}\n"
            f"  {_BOLD}Speed fact.:{_RST}  {self._speed_factor:.2f}\n"
            f"  {_BOLD}Steering   :{_RST}  {_C}{steer_info}{_RST}\n"
            f"  {_BOLD}Return nav.:{_RST}  {_B}{ret_info}{_RST}\n"
            f"  {_BOLD}VLM status :{_RST}  {busy_tag}\n"
            f"  {_BOLD}Reasoning  :{_RST}  {_DIM}{self._reasoning[:72]}{_RST}\n"
            f"  {_BOLD}Op. prompt :{_RST}  {active_marker}\n"
        )


def _spin_bg(node: Node):
    rclpy.spin(node)


def _print_banner():
    print(
        f"\n{_BOLD}{_M}╔══════════════════════════════════════════════════╗{_RST}\n"
        f"{_BOLD}{_M}║  vlm_copilot — Race VLM Prompt Interface            ║{_RST}\n"
        f"{_BOLD}{_M}╚══════════════════════════════════════════════════╝{_RST}\n"
        f"  Type an instruction and press {_Y}Enter{_RST} to send it to the VLM.\n"
        f"  Type {_Y}clear{_RST} to remove the active instruction.\n"
        f"  Type {_Y}status{_RST} to see current VLM + race state.\n"
        f"  Type {_Y}help{_RST} for more commands.\n"
        f"  Type {_Y}quit{_RST} or {_Y}exit{_RST} to leave (drone keeps flying).\n"
    )


def _print_help():
    print(
        f"\n{_BOLD}Available commands:{_RST}\n"
        f"  {_Y}<any text>{_RST}  — Send instruction to VLM (replaces previous)\n"
        f"  {_Y}clear{_RST}       — Remove active instruction\n"
        f"  {_Y}status{_RST}      — Show VLM + race state\n"
        f"  {_Y}help{_RST}        — Show this help\n"
        f"  {_Y}quit{_RST}        — Exit CLI (drone continues with last instruction)\n"
        f"\n{_BOLD}Race instruction examples:{_RST}\n"
        f"  >> {_DIM}gate 3 is top_entry{_RST}\n"
        f"  >> {_DIM}the line curves left ahead{_RST}\n"
        f"  >> {_DIM}ignore the red object near the gate{_RST}\n"
        f"  >> {_DIM}slow down, there is a sharp turn{_RST}\n"
        f"  >> {_DIM}the landing pad is to the right{_RST}\n"
    )


def main(args=None):
    rclpy.init(args=args)
    node = PromptCliNode()

    spin_thread = threading.Thread(target=_spin_bg, args=(node,), daemon=True)
    spin_thread.start()

    _print_banner()
    time.sleep(0.5)

    try:
        while True:
            try:
                raw = input(f"{_BOLD}{_M}>>{_RST} ").strip()
            except EOFError:
                break

            cmd = raw.lower()

            if cmd in ('quit', 'exit', 'q'):
                print(f"{_Y}Exiting CLI.  Drone continues flying.{_RST}")
                break

            if cmd == 'help':
                _print_help()
                continue

            if cmd == 'status':
                print(node.status_str())
                continue

            if cmd in CLEAR_KEYWORDS or cmd == 'clear':
                node.send_prompt('clear')
                print(f"  {_G}Instruction cleared.{_RST}")
                continue

            node.send_prompt(raw)
            print(
                f"  {_G}Sent:{_RST} \"{_W}{raw}{_RST}\"\n"
                f"  {_DIM}(will be injected into the next VLM call){_RST}")

    except KeyboardInterrupt:
        print(f"\n{_Y}Interrupted.  Drone continues flying.{_RST}")

    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
