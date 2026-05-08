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
  "line_pos": "center",
  "qr_visible": false,
  "qr_data": "none",
  "qr_pos": "none",
  "advice": "move_forward",
  "reason": "Tracking line correctly",
  "vlm_latency": 2.617
}
```

The `qr_pos` key allows the VLM to indicate the relative position of a detected marker (`ahead|behind|left|right|center`), providing spatial awareness for precise centering.

Taxonomic hallucinations (wrong keys or broken JSON) are the central object of study of this benchmark. Every inference call is automatically audited at runtime.

---

## Compatible Models (Local Ollama)

| Model | Parameters | Correct Rate | Avg Latency |
|---|---|---|---|
| `llama3.2-vision:11b` | 11B | ~100% | ~4–6 s |
| `llava-llama3` | ~8B | ~99.5% | ~2.6 s |
| `moondream` | 1.8B | <15% | <1 s |
| `no_vlm` / `baseline` | N/A | N/A | 0.0 s (Pure CV) |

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
| `MISSION_ID` | `1`=Delivery, `2`=Tower, `3`=Building, `4`=Return, `all`=Full | `all` |

### Degraded Environment Support

To test VLM resilience against motion blur and sensor noise, a **Degraded Experiment Mode** is available. This script automatically damages QR textures (removing finder patterns/adding noise) before flight.

```bash
./run_degraded_experiment.sh [TRIAL_NUM] [MODEL_NAME] [MISSION_ID]
```

Results are automatically suffixed with `_degraded` in the logs.

### Examples

```bash
# Full mission with medium model
./run_vlm_experiment.sh 1 llava-llama3 all

# Mission 1 only (Package Delivery)
./run_vlm_experiment.sh 1 llava-llama3 1

# Pure Classic Vision Baseline (Control Group)
./run_vlm_experiment.sh 1 no_vlm 1

# Mission 2 with fast/small model
./run_vlm_experiment.sh 1 moondream 2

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
VLM/results/
├── mission1/                          ← "Delivery" seed
│   ├── llava-llama3_trial1/
│   │   ├── mission_summary.csv
│   │   ├── latency_vs_error_summary.csv
│   │   ├── latency_vs_error_chart.png
│   │   ├── performance_chart.png
│   │   ├── position_plot_*.png
│   │   ├── tracking_alignment_*.png
│   │   ├── tracking_error_*.png
│   │   ├── attitude_plot_*.png
│   │   └── trajectory_2d_*.png
│   └── moondream_trial1/
├── mission2/                          ← "Tower Inspection" seed
│   └── llava-llama3_trial1/
├── mission3/                          ← "Building Scan" seed
└── missionAll/                        ← Full mission runs
```

### Cross-Model Comparison

To analyze the performance difference between models for a specific mission (including the baseline), a dedicated cross-comparison script is available. This script aggregates `.csv` telemetry and generates unified visual maps.

```bash
- `cross_model_trajectory_mX.png`: A 2D overlay of all flight trajectories (vlm vs baseline) compared to the ideal target path.
- `cross_model_errors_mX.png`: A side-by-side grouped bar chart comparing Mean and Max tracking errors across all models.

For specialized analysis under degraded conditions:
```bash
python3 ~/VLM_UAV_Sim/VLM/scripts/plot_degraded_comparison.py
```
This generates the 4 critical charts for the paper (Trajectories, Errors, Latency, and Hallucinations) specifically filtering for trials marked as `_degraded`.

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

## Advanced Robustness Features

To handle the inherent latency of local VLMs (~2-5s), this framework implements several compensation mechanisms:

1. **Latency-Aware Backtracking**: The VLM observer snapshots the drone's pose at the exact moment of image capture. If a QR or text label is detected late (due to 5-8s latency), the navigation node calculates the overshoot and commands the drone to return to the precise capture coordinates before maneuvering.
2. **Adaptive Velocity Scaling**: The drone subscribes to the `/vlm/vlm/indoor/busy` status. If the VLM is "thinking", the drone automatically reduces its speed (to 40% of nominal) to minimize overshoot distance and increase safety during high-latency inference.
3. **Inference-Driven Lateral Guidance**: When the classical line detector fails due to noise or motion blur in degraded environments, the drone falls back to the VLM's directional advice (`move_left`, `move_right`) as a corrective bias to stay on path.
4. **"Inmortal" Benchmarking Engine**: The `mission_benchmark.py` script ensures no data is lost. It captures telemetry, calculates tracking errors, and generates summary charts even if the drone crashes, the mission is aborted, or the process is interrupted via `SIGINT`.
