# UAV_Sim_VLM

> Simulation framework for **autonomous aerial navigation (UAV)** linking strong robotics (ROS 2 + PX4 + Gazebo) with Soft-AI (Visual Language Models via Ollama). Built for scientific research and publication.

---

## System Architecture

The drone operates under a **Hybrid Closed-Loop Architecture**:

- **Low-Level (FSM + MAVROS):** The `vlm_mission` package contains a Finite State Machine (FSM). Its nodes (`mission_manager_node.py`, `navigation_node.py`) send velocity and altitude setpoints via MAVROS in Offboard Control mode.
- **High-Level (VLM Copilot):** The `vlm_copilot` package runs an asynchronous node (`vlm_indoor_advisor_node.py`) that extracts frames from the drone's downward or forward camera and sends them to **Ollama** (local LLM). The model returns tactical advice as a strict JSON schema, including measured inference latency.

```
┌─────────────────────────────────────────────────────────┐
│                    VLM_UAV_Sim                          │
│                                                         │
│  ┌──────────────┐    JSON     ┌──────────────────────┐  │
│  │  vlm_copilot │ ──────────► │   vlm_mission (FSM)  │  │
│  │  (Ollama AI) │             │   mission_manager    │  │
│  │  advisor_node│ ◄────────── │   navigation_node    │  │
│  └──────────────┘   Images   └──────────┬───────────┘  │
│                                          │ MAVROS        │
│                                     ┌────▼────┐         │
│                                     │  PX4    │         │
│                                     │  SITL   │         │
│                                     └─────────┘         │
└─────────────────────────────────────────────────────────┘
```

---

## The Golden Rule: Strict JSON Schema

The VLM copilot **MUST** return only a flat JSON with exact keys:

```json
{
  "line_visible": true,
  "qr_visible": false,
  "advice": "move_forward",
  "vlm_latency": 2.617
}
```

Taxonomic hallucinations (wrong keys or broken JSON) are the central object of study of this benchmark. Every inference call is automatically audited at runtime.

---

## Compatible Models (Local Ollama)

| Model | Parameters | Correct Rate | Avg Latency |
|---|---|---|---|
| `llama3.2-vision:11b` | 11B | ~100% | ~4–6 s |
| `llava-llama3` | ~8B | ~99.5% | ~2.6 s |
| `moondream` | 1.8B | <15% | <1 s |

---

## Installation

### 1. System Dependencies

```bash
# Pull models into Ollama (choose one or all)
ollama pull llava-llama3
ollama pull llama3.2-vision:11b
ollama pull moondream

# Python dependencies
pip install -r requirements.txt
```

### 2. Build the ROS 2 Workspace

```bash
cd ~/VLM_UAV_Sim/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

---

## Running Experiments

### Orchestrator Syntax

```bash
./run_vlm_experiment.sh [TRIAL_NUM] [MODEL_NAME] [MISSION_ID]
```

| Argument | Description | Default |
|---|---|---|
| `TRIAL_NUM` | Experiment repetition index | `1` |
| `MODEL_NAME` | Ollama model name | `llama3.2-vision:11b` |
| `MISSION_ID` | `1`=Delivery, `2`=Tower, `3`=Building, `4`=Landing, `all`=Full mission | `all` |

### Examples

```bash
# Full mission with medium model
./run_vlm_experiment.sh 1 llava-llama3 all

# Mission 1 only (Package Delivery)
./run_vlm_experiment.sh 1 llava-llama3 1

# Mission 2 only (Tower Inspection)
./run_vlm_experiment.sh 2 llava-llama3 2

# Mission 3 with heavy model — Trial 3
./run_vlm_experiment.sh 3 llama3.2-vision:11b 3
```

The script automatically orchestrates:
1. Gazebo + PX4 startup (waits 45 s for EKF2 stabilization)
2. FSM, MAVROS and VLM Copilot launch (waits 15 s)
3. Benchmark logger starts in parallel
4. Takeoff signal sent to the correct mission target

---

## Benchmark Framework

### Evaluated Metrics

| Metric | Description |
|---|---|
| **Correct** | Syntactically and semantically valid JSON |
| **Format Error** | Broken JSON (missing brace, free-form narrative) |
| **Logic Error** | Valid JSON syntax but wrong/invented keys |
| **Avg / Max Latency** | Ollama inference time per frame (seconds) |
| **Mean / Max Tracking Error** | Euclidean drone vs. setpoint error (meters, from PX4 ULG log) |

### Output Folder Structure

Each experiment automatically creates:
```
VLM/results/{model}_trial{N}_mission{M}/
├── mission_summary.csv           ← full VLM metrics per trial
├── latency_vs_error_summary.csv  ← latency ↔ flight error cross-table
├── latency_vs_error_chart.png    ← dual-axis bar chart (300 DPI, paper-ready)
├── performance_chart.png         ← Correct / Format / Logic error bars
├── position_plot_*.png           ← X/Y/Z vs time
├── tracking_alignment_*.png      ← actual vs setpoint trajectory
├── tracking_error_*.png          ← Euclidean flight error curve
├── attitude_plot_*.png           ← roll and pitch stability
└── trajectory_2d_*.png           ← 2D path comparison
```

---

## Repository Structure

```
VLM_UAV_Sim/
├── run_vlm_experiment.sh              ← Main orchestrator script
├── SYSTEM_CONTEXT.md                  ← Agent handover & system knowledge base
├── ros2_ws/src/
│   ├── vlm_mission/                   ← Flight FSM (navigation, mission_manager)
│   ├── vlm_copilot/                   ← VLM node + Ollama client + prompts
│   └── uav_simulator/                 ← Launch files, Gazebo world, plot_flight_data
├── VLM/
│   ├── scripts/
│   │   ├── mission_benchmark.py       ← Real-time metrics logger & auditor
│   │   └── latency_benchmark.py       ← Standalone latency test (no simulator)
│   └── results/                       ← Auto-generated per trial/mission
├── PX4-Autopilot/                     ← PX4 SITL firmware
└── models/                            ← Simulator 3D assets
```

---

## Future Research Directions

1. **Latency vs. Control Viability** *(in progress)*: Correlate inference time with Cross-Track Error to establish a maximum tolerable latency threshold for closed-loop UAV control.
2. **Prompt Engineering for Edge-AI**: Reduce Logic Errors in `moondream` (<2B params) without fine-tuning, using Few-Shot prompting strategies.
3. **FSM Resilience Measurement**: Quantify how many consecutive erroneous VLM frames the FSM can absorb before the drone loses its trajectory permanently.
4. **Per-Mission Seed Testing**: Execute individual missions (1, 2, 3) as independent trajectory seeds using the `MISSION_ID` argument, enabling controlled cross-trajectory benchmarking.

---

*Developed for VLM Cognition Benchmarking in closed-loop aerial robotics — targeting publication at ICRA / IROS / RA-L.*
