"""
race_plan.py — Race-plan dataclasses and VLM synthesis for the Pre-planner.

Responsible for:
  - GateObservation and RacePlan dataclasses.
  - SCAN_STEP_PROMPT  — per-frame scan prompt sent with each camera frame.
  - build_scan_prompt() — formatter for the per-step prompt.
  - synthesise_plan()  — text-only Ollama call to aggregate observations.
"""

import json
import time
from dataclasses import asdict, dataclass, field
from typing import List, Optional

from .vlm_client import call_ollama_raw


# ---------------------------------------------------------------------------
# Data types
# ---------------------------------------------------------------------------

@dataclass
class GateObservation:
    """Structured result from one VLM inference during the 360° scan."""

    scan_step:            int
    heading_deg:          float   # drone heading at observation time
    gate_visible:         bool
    gate_type:            str     # "vertical" | "horizontal" | "none"
    gate_bearing_rel_deg: float   # relative bearing: left=negative, right=positive
    gate_distance_est_m:  float   # rough estimate; 0 if not visible
    track_direction_hint: str     # "left" | "right" | "straight" | "unknown"
    confidence:           float
    notes:                str


@dataclass
class RacePlan:
    """Synthesised race strategy from a full 360° arena scan."""

    timestamp_sec:     float
    scan_quality:      str           # "good" | "fair" | "poor"
    gates_detected:    List[dict]    # [{"heading_deg": X, "type": "…", "priority_order": N}]
    track_direction:   str           # "clockwise" | "counterclockwise" | "unknown"
    recommended_speed: float         # 0.0 – 1.0 normalised throttle hint
    critical_notes:    str
    raw_observations:  List[dict] = field(default_factory=list)

    def to_json(self) -> str:
        return json.dumps(asdict(self), indent=2)


# ---------------------------------------------------------------------------
# Prompts
# ---------------------------------------------------------------------------

_SCAN_STEP_PROMPT = """\
You are the vision system of an autonomous drone scanning a race arena.
The drone hovers at {alt:.1f} m altitude, facing {heading_deg:.0f}°
(0° = initial forward heading, 90° = right, 180° = behind, 270° = left).

This is scan step {step} of {total_steps} in a full 360° arena survey.

Analyse the FORWARD camera image.  Look for:
  - Race gates (magenta / pink coloured frame structures)
  - Landing pads (blue or white H-marker platform)
  - Race track guide lines (white lines painted on the ground)

Respond with ONLY a single JSON object — no markdown, no text outside JSON:
{{
  "gate_visible":           <true|false>,
  "gate_type":              "<vertical|horizontal|none>",
  "gate_bearing_rel_deg":   <degrees: left=negative, right=positive, 0=centred>,
  "gate_distance_est_m":    <rough estimate in metres, 0 if not visible>,
  "track_direction_hint":   "<left|right|straight|unknown>",
  "confidence":             <0.0 to 1.0>,
  "notes":                  "<one sentence>"
}}"""

_SYNTHESIS_PROMPT = """\
You are a drone race strategist.  The drone just completed a 360° arena scan
from {alt:.1f} m altitude.  Below are the per-step observations (JSON array):

{observations_json}

Synthesise these observations into a coherent race strategy.

Respond with ONLY a single JSON object — no markdown, no text outside JSON:
{{
  "scan_quality":      "<good|fair|poor>",
  "gates_detected":    [
    {{"heading_deg": <float>, "type": "<vertical|horizontal>", "priority_order": <int starting at 1>}}
  ],
  "track_direction":   "<clockwise|counterclockwise|unknown>",
  "recommended_speed": <0.0 to 1.0>,
  "critical_notes":    "<key advice for the race in one or two sentences>"
}}"""


def build_scan_prompt(
    *,
    step: int,
    total_steps: int,
    alt: float,
    heading_deg: float,
) -> str:
    """Return the formatted SCAN_STEP_PROMPT for the given scan step."""
    return _SCAN_STEP_PROMPT.format(
        alt=alt,
        heading_deg=heading_deg,
        step=step,
        total_steps=total_steps,
    )


# ---------------------------------------------------------------------------
# Synthesis call
# ---------------------------------------------------------------------------

def synthesise_plan(
    observations: List[GateObservation],
    *,
    url: str,
    model: str,
    alt: float,
    timeout: float = 90.0,
) -> Optional[RacePlan]:
    """Call Ollama (text-only, no image) to build a RacePlan from observations.

    Returns ``None`` if the call fails or the response cannot be parsed.
    """
    obs_list = [asdict(o) for o in observations]
    prompt = _SYNTHESIS_PROMPT.format(
        alt=alt,
        observations_json=json.dumps(obs_list, indent=2),
    )

    try:
        data = call_ollama_raw(
            url=url, model=model, prompt=prompt,
            image_b64="", timeout=timeout)
    except Exception:
        return None

    return RacePlan(
        timestamp_sec     = time.time(),
        scan_quality      = str(data.get("scan_quality", "poor")),
        gates_detected    = list(data.get("gates_detected", [])),
        track_direction   = str(data.get("track_direction", "unknown")),
        recommended_speed = float(data.get("recommended_speed", 0.4)),
        critical_notes    = str(data.get("critical_notes", "")),
        raw_observations  = obs_list,
    )
