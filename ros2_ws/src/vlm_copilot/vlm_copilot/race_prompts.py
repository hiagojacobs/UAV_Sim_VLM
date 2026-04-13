"""
race_prompts.py — Compact VLM prompt templates for the VLM Autonomous Race.

14 decision triggers for the VLM race co-pilot.
Prompts are kept short to minimise token evaluation time on Ollama.
"""


# 1. H-gate direction
HGATE_DECISION_PROMPT = """\
Racing drone approaching a HORIZONTAL magenta gate. Decide entry direction.
Gate is flat/horizontal — drone flies through from below (bottom_entry) or above (top_entry).
Look for direction marker on the black line near the gate:
- Marker pointing UP/forward → bottom_entry (fly up through)
- Marker sideways/across → top_entry (fly down through)
- No marker: gate raised high → top_entry; gate low → bottom_entry
Altitude: {altitude:.2f}m | State: {state}
Reply JSON only:
{{"gate_mode":"bottom_entry or top_entry","confidence":0.8,"reasoning":"one sentence"}}
"""

# 2. Line recovery
LINE_RECOVERY_PROMPT = """\
Racing drone LOST the 5cm black guiding line on the floor.
Image may be downward camera or dual-cam (left=forward, right=down).
Lost for {lost_sec:.1f}s | Last offset: {last_offset:+.3f} (neg=line was left)
Give recovery commands. Reply JSON only:
{{"lateral_speed":0.0,"yaw_rate":0.0,"forward_speed":0.1,"confidence":0.7,"reasoning":"one sentence"}}
Rules: lateral_speed -0.5..+0.5 (neg=left), yaw_rate -0.3..+0.3 (neg=left), forward_speed 0.0..0.3
"""

# 3. Gate validation
GATE_VALIDATION_PROMPT = """\
CV flagged a possible MAGENTA gate. Confirm or reject.
Real gate: magenta rectangular frame ~1m, on/near the black line.
False pos: random objects, reflections, decorations.
Gates: {gates_passed}/{total_gates} | Alt: {altitude:.2f}m
{user_instruction}
Reply JSON only:
{{"is_gate":true,"confidence":0.9,"reasoning":"one sentence"}}
"""

# 4. Landing pad confirmation
PAD_CONFIRMATION_PROMPT = """\
CV reports landing pad below. Confirm if it's the H-shaped pad.
Real pad: large "H" letter, ~50-80cm, at track start/end.
Alt: {altitude:.2f}m | Race finished: {race_finished}
{user_instruction}
Reply JSON only:
{{"is_pad":true,"confidence":0.8,"reasoning":"one sentence"}}
"""

# 5. Navigation steering
NAVIGATION_STEERING_PROMPT = """\
Racing drone co-pilot. Dual camera: LEFT=forward, RIGHT=down.
Track: 5cm black line on lighter floor.
Forward cam: look for curves, gates (magenta), obstacles ahead.
Down cam: check line centering.
Offset: {line_offset:+.3f} | Line: {line_detected} | Speed: {current_speed:.2f} | Gates: {gates_passed}/{total_gates}
{user_instruction}
Reply JSON only:
{{"yaw_correction":0.0,"lateral_correction":0.0,"speed_factor":0.8,"situation":"straight","confidence":0.7,"reasoning":"one sentence"}}
Rules: yaw -1..+1 (neg=left), lateral -1..+1, speed 0.2..1.0, situation: straight/curve_left/curve_right/gate_ahead/unknown
"""

# 6. Return guidance
RETURN_GUIDANCE_PROMPT = """\
Race over, drone returning to landing pad. Dual cam: LEFT=forward, RIGHT=down.
Look for: black guiding line below, H-shaped landing pad.
Alt: {altitude:.2f}m | Dist to home: {distance_to_home:.1f}m
{user_instruction}
Reply JSON only:
{{"heading_correction":0.0,"lateral_correction":0.0,"speed_factor":0.4,"line_visible":false,"pad_visible":false,"confidence":0.7,"reasoning":"one sentence"}}
Rules: heading -1..+1, lateral -1..+1, speed 0.2..0.8
"""

# 7. Landing alignment
LANDING_ALIGNMENT_PROMPT = """\
Drone landing on H-pad. Down camera. Centre over the H before descending.
Alt: {altitude:.2f}m | Pad: {pad_detected} | Offset X: {pad_offset_x:+.3f} Y: {pad_offset_y:+.3f}
{user_instruction}
Reply JSON only:
{{"dx":0.0,"dy":0.0,"clear_to_descend":true,"pad_centred":false,"confidence":0.8,"reasoning":"one sentence"}}
Rules: dx/dy -0.3..+0.3m (neg=left/backward)
"""

# 8. Gate centering
GATE_CENTERING_PROMPT = """\
Drone approaching magenta gate, align to fly through centre. Forward camera.
Alt: {altitude:.2f}m | Gate offset X: {gate_offset_x:+.3f} | Area: {gate_area:.0f}px² | Gates: {gates_passed}/{total_gates}
{user_instruction}
Reply JSON only:
{{"lateral_correction":0.0,"yaw_correction":0.0,"speed_factor":0.6,"gate_aligned":false,"confidence":0.8,"reasoning":"one sentence"}}
Rules: lateral -0.5..+0.5, yaw -0.5..+0.5, speed 0.3..0.8
"""

# 9. H-gate traversal
HGATE_TRAVERSAL_PROMPT = """\
Drone traversing horizontal gate. Forward camera. Mode: {hgate_mode}
Alt: {altitude:.2f}m | Target: {target_altitude:.2f}m
Confirm within gate, suggest corrections, indicate when cleared.
Reply JSON only:
{{"within_gate":true,"heading_correction":0.0,"speed_adjustment":0.0,"gate_cleared":false,"confidence":0.7,"reasoning":"one sentence"}}
Rules: heading -0.3..+0.3, speed -0.2..+0.2
"""

# 10. Hazard detection
HAZARD_DETECTION_PROMPT = """\
Safety scan. Dual cam: LEFT=forward, RIGHT=down.
Detect: obstacles, arena boundaries, floor hazards, altitude issues.
Alt: {altitude:.2f}m | Speed: {speed:.2f} | State: {state}
{user_instruction}
Reply JSON only:
{{"hazard_detected":false,"hazard_type":"none","emergency_stop":false,"slow_down":false,"confidence":0.9,"reasoning":"one sentence"}}
Rules: hazard_type: none/obstacle/boundary/floor/altitude. emergency_stop only if <1m.
"""

# 11. Takeoff readiness
TAKEOFF_READINESS_PROMPT = """\
Drone just took off. Dual cam. Check: line visible below? Path clear? Correct heading?
Alt: {altitude:.2f}m | Heading: {heading:.0f}°
{user_instruction}
Reply JSON only:
{{"line_visible":false,"path_clear":true,"recommended_yaw":0.0,"ready_to_race":true,"confidence":0.8,"reasoning":"one sentence"}}
"""

# 12. Altitude advisor
ALTITUDE_ADVISOR_PROMPT = """\
Down camera. Is the 5cm black line well visible at current altitude?
Alt: {altitude:.2f}m | Line: {line_detected} | Offset: {line_offset:+.3f}
{user_instruction}
Reply JSON only:
{{"altitude_adjustment":0.0,"line_quality":"good","confidence":0.7,"reasoning":"one sentence"}}
Rules: adjustment -0.3..+0.3m (neg=lower). quality: good/poor/lost
"""

# 13. Progress verification
PROGRESS_VERIFICATION_PROMPT = """\
Race sanity check. Dual cam. Racing {race_time:.0f}s. Gates: {gates_passed}/{total_gates}. Alt: {altitude:.2f}m. Line: {line_detected}
Is drone on track? Making progress or going in circles?
Reply JSON only:
{{"on_track":true,"gates_visible":0,"going_in_circles":false,"track_ahead_clear":true,"confidence":0.7,"reasoning":"one sentence"}}
"""

# 14. Post-race analysis
POST_RACE_ANALYSIS_PROMPT = """\
Race finished. Analyse performance:
Time: {race_time:.1f}s | Gates: {gates_passed}/{total_gates} | Missed: {gates_missed} | Pad: {landed_on_pad}
Record: {trial_record:.1f}s | Mode: {autonomy_mode} (Ka={ka}) | Bonus: {bonus}
Line lost: {line_lost_count}x (max {max_line_lost:.1f}s) | H-gates: {hgate_count}
VLM: {vlm_calls} calls, avg {avg_vlm_latency:.1f}s
Reply JSON only:
{{"assessment":"needs_improvement","score_out_of_10":7,"strengths":["..."],"weaknesses":["..."],"recommendations":["..."],"estimated_improvement_seconds":5.0,"reasoning":"analysis"}}
"""


# ---------------------------------------------------------------------------
# Render helpers
# ---------------------------------------------------------------------------

def render_hgate(*, altitude: float, state: str,
                 user_instruction: str = "") -> str:
    prompt = HGATE_DECISION_PROMPT.format(altitude=altitude, state=state)
    if user_instruction:
        prompt += f"\nOperator: {user_instruction}\n"
    return prompt


def render_line_recovery(*, lost_sec: float, last_offset: float,
                         user_instruction: str = "") -> str:
    prompt = LINE_RECOVERY_PROMPT.format(
        lost_sec=lost_sec, last_offset=last_offset)
    if user_instruction:
        prompt += f"\nOperator: {user_instruction}\n"
    return prompt


def render_gate_validation(*, gates_passed: int, total_gates: int,
                           altitude: float,
                           user_instruction: str = "") -> str:
    instr = f"Operator: {user_instruction}" if user_instruction else ""
    return GATE_VALIDATION_PROMPT.format(
        gates_passed=gates_passed, total_gates=total_gates,
        altitude=altitude, user_instruction=instr)


def render_pad_confirmation(*, altitude: float, race_finished: bool,
                            user_instruction: str = "") -> str:
    instr = f"Operator: {user_instruction}" if user_instruction else ""
    return PAD_CONFIRMATION_PROMPT.format(
        altitude=altitude, race_finished=race_finished,
        user_instruction=instr)


def render_navigation_steering(*, line_offset: float, line_detected: bool,
                                current_speed: float, gates_passed: int,
                                total_gates: int,
                                user_instruction: str = "") -> str:
    instr = f"Operator: {user_instruction}" if user_instruction else ""
    return NAVIGATION_STEERING_PROMPT.format(
        line_offset=line_offset, line_detected=line_detected,
        current_speed=current_speed, gates_passed=gates_passed,
        total_gates=total_gates, user_instruction=instr)


def render_return_guidance(*, altitude: float, distance_to_home: float,
                           user_instruction: str = "") -> str:
    instr = f"Operator: {user_instruction}" if user_instruction else ""
    return RETURN_GUIDANCE_PROMPT.format(
        altitude=altitude, distance_to_home=distance_to_home,
        user_instruction=instr)


def render_landing_alignment(*, altitude: float, pad_detected: bool,
                              pad_offset_x: float, pad_offset_y: float,
                              user_instruction: str = "") -> str:
    instr = f"Operator: {user_instruction}" if user_instruction else ""
    return LANDING_ALIGNMENT_PROMPT.format(
        altitude=altitude, pad_detected=pad_detected,
        pad_offset_x=pad_offset_x, pad_offset_y=pad_offset_y,
        user_instruction=instr)


def render_gate_centering(*, altitude: float, gate_offset_x: float,
                           gate_area: float, gates_passed: int,
                           total_gates: int,
                           user_instruction: str = "") -> str:
    instr = f"Operator: {user_instruction}" if user_instruction else ""
    return GATE_CENTERING_PROMPT.format(
        altitude=altitude, gate_offset_x=gate_offset_x,
        gate_area=gate_area, gates_passed=gates_passed,
        total_gates=total_gates, user_instruction=instr)


def render_hgate_traversal(*, hgate_mode: str, altitude: float,
                            target_altitude: float) -> str:
    return HGATE_TRAVERSAL_PROMPT.format(
        hgate_mode=hgate_mode, altitude=altitude,
        target_altitude=target_altitude)


def render_hazard_detection(*, altitude: float, speed: float,
                             state: str,
                             user_instruction: str = "") -> str:
    instr = f"Operator: {user_instruction}" if user_instruction else ""
    return HAZARD_DETECTION_PROMPT.format(
        altitude=altitude, speed=speed, state=state,
        user_instruction=instr)


def render_takeoff_readiness(*, altitude: float, heading: float,
                              user_instruction: str = "") -> str:
    instr = f"Operator: {user_instruction}" if user_instruction else ""
    return TAKEOFF_READINESS_PROMPT.format(
        altitude=altitude, heading=heading,
        user_instruction=instr)


def render_altitude_advisor(*, altitude: float, line_detected: bool,
                             line_offset: float,
                             user_instruction: str = "") -> str:
    instr = f"Operator: {user_instruction}" if user_instruction else ""
    return ALTITUDE_ADVISOR_PROMPT.format(
        altitude=altitude, line_detected=line_detected,
        line_offset=line_offset, user_instruction=instr)


def render_progress_verification(*, race_time: float, gates_passed: int,
                                  total_gates: int, altitude: float,
                                  line_detected: bool) -> str:
    return PROGRESS_VERIFICATION_PROMPT.format(
        race_time=race_time, gates_passed=gates_passed,
        total_gates=total_gates, altitude=altitude,
        line_detected=line_detected)


def render_post_race_analysis(*, race_time: float, gates_passed: int,
                               total_gates: int, gates_missed: int,
                               landed_on_pad: bool, trial_record: float,
                               autonomy_mode: str, ka: float,
                               bonus: float, line_lost_count: int,
                               max_line_lost: float, hgate_count: int,
                               vlm_calls: int,
                               avg_vlm_latency: float) -> str:
    return POST_RACE_ANALYSIS_PROMPT.format(
        race_time=race_time, gates_passed=gates_passed,
        total_gates=total_gates, gates_missed=gates_missed,
        landed_on_pad=landed_on_pad, trial_record=trial_record,
        autonomy_mode=autonomy_mode, ka=ka, bonus=bonus,
        line_lost_count=line_lost_count, max_line_lost=max_line_lost,
        hgate_count=hgate_count, vlm_calls=vlm_calls,
        avg_vlm_latency=avg_vlm_latency)
