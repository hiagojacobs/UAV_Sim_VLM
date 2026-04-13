# UAV_Sim_VLM

> Framework de simulación para **navegación aérea autónoma (UAV)** vinculando Robótica Fuerte (ROS 2 + PX4 + Gazebo) con Soft-AI (Modelos Visuales de Lenguaje vía Ollama). Orientado a investigación y publicación científica.

---

## Arquitectura del Sistema

El dron opera bajo una **Arquitectura de Lazo Cerrado Híbrida**:

- **Low-Level (FSM + MAVROS):** El paquete `vlm_mission` contiene una Máquina de Estados Finita (FSM). Sus nodos (`mission_manager_node.py`, `navigation_node.py`) envían setpoints de velocidad y altitud via MAVROS en modo Offboard Control.
- **High-Level (VLM Copilot):** El paquete `vlm_copilot` levanta un nodo asíncrono (`vlm_indoor_advisor_node.py`) que extrae frames de la cámara cenital o frontal y los envía a **Ollama** (LLM local). El modelo devuelve consejos tácticos en formato JSON estricto.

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

## Regla de Oro: Schema JSON Estricto

El copiloto VLM **DEBE** devolver únicamente un JSON plano con llaves exactas:

```json
{
  "line_visible": true,
  "qr_visible": false,
  "advice": "move_forward",
  "vlm_latency": 2.617
}
```

Las alucinaciones taxonómicas (llaves incorrectas o JSON roto) son el objeto de estudio central del benchmark.

---

## Modelos Compatibles (Ollama Local)

| Modelo | Parámetros | Correct Rate | Latencia Media |
|---|---|---|---|
| `llama3.2-vision:11b` | 11B | ~100% | ~4-6 s |
| `llava-llama3` | ~8B | ~99.5% | ~2.6 s |
| `moondream` | 1.8B | <15% | <1 s |

---

## Instalación

### 1. Dependencias del sistema

```bash
# Ollama + modelo (elige el que quieras probar)
ollama pull llava-llama3
ollama pull llama3.2-vision:11b
ollama pull moondream

# Dependencias Python
pip install -r requirements.txt
```

### 2. Compilar el workspace ROS 2

```bash
cd ~/VLM_UAV_Sim/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

---

## Cómo Ejecutar Experimentos

### Sintaxis del Orquestador

```bash
./run_vlm_experiment.sh [TRIAL_NUM] [MODEL_NAME] [MISSION_ID]
```

| Argumento | Descripción | Default |
|---|---|---|
| `TRIAL_NUM` | Número de repetición del experimento | `1` |
| `MODEL_NAME` | Nombre del modelo en Ollama | `llama3.2-vision:11b` |
| `MISSION_ID` | `1`=Delivery, `2`=Torre, `3`=Edificio, `4`=Landing, `all`=Completa | `all` |

### Ejemplos

```bash
# Misión completa con modelo mediano
./run_vlm_experiment.sh 1 llava-llama3 all

# Solo Misión 1 (Delivery del paquete)
./run_vlm_experiment.sh 1 llava-llama3 1

# Solo Misión 2 (Inspección de Torre)
./run_vlm_experiment.sh 2 llava-llama3 2

# Misión 3 con modelo pesado - Trial 3
./run_vlm_experiment.sh 3 llama3.2-vision:11b 3
```

El script orquesta automáticamente:
1. Inicio de Gazebo + PX4 (espera 45 s para EKF2 estabilizado)
2. Launch de FSM, MAVROS y VLM Copilot (espera 15 s)
3. Inicio del Benchmark Logger en paralelo
4. Envío de señal de despegue al objetivo correcto

---

## Framework de Benchmark

### Métricas evaluadas

| Métrica | Descripción |
|---|---|
| **Correct** | JSON sintáctica y semánticamente válido |
| **Format Error** | JSON roto (llave faltante, narrativa libre) |
| **Logic Error** | JSON válido pero con llaves incorrectas/inventadas |
| **Avg/Max Latency** | Tiempo de inferencia Ollama por frame (segundos) |
| **Mean/Max Tracking Error** | Error euclidiano dron vs setpoint (metros, del ULG de PX4) |

### Estructura de resultados

Por cada experimento se crea automáticamente la carpeta:
```
VLM/results/{model}_trial{N}_mission{M}/
├── mission_summary.csv          ← métricas VLM completas
├── latency_vs_error_summary.csv ← relación latencia ↔ error de vuelo
├── latency_vs_error_chart.png   ← gráfica dual-eje (paper-ready, 300 DPI)
├── performance_chart.png        ← barras Correct/Format/Logic
├── position_plot_*.png          ← X/Y/Z vs tiempo
├── tracking_alignment_*.png     ← actual vs setpoint
├── tracking_error_*.png         ← error euclidiano de vuelo
├── attitude_plot_*.png          ← roll y pitch
└── trajectory_2d_*.png          ← trazado 2D de ruta
```

### Resultados experimentales (llava-llama3)

| Trial | Misión | Correct | Logic Err | Avg Lat. | Mean Track. Err | Max Track. Err |
|---|---|---|---|---|---|---|
| 1 | Mission 1 (Delivery) | 116/117 (99.1%) | 1 | 2.617 s | 0.166 m | 0.797 m |
| 2 | Mission 2 (Torre) | 105/105 (100%) | 0 | 2.722 s | 0.310 m | **4.184 m** |

> **Hallazgo clave:** El modelo `llava-llama3` mantiene >99% de éxito taxonómico en ambas misiones, pero la latencia pico en Mission 2 (cámara frontal + escena más compleja) sube a 3.97 s, causando un Max Tracking Error de **4.18 m** — 5× mayor que Mission 1. Esto evidencia que para UAVs de lazo cerrado, la latencia de inferencia impacta directamente la estabilidad de vuelo, independientemente de la calidad lógica del output.

---

## Estructura del Repositorio

```
VLM_UAV_Sim/
├── run_vlm_experiment.sh           ← Orquestador principal
├── SYSTEM_CONTEXT.md               ← Handover de contexto para agentes IA
├── ros2_ws/src/
│   ├── vlm_mission/                ← FSM de vuelo (navigation, mission_manager)
│   ├── vlm_copilot/                ← Nodo VLM + cliente Ollama + prompts
│   └── uav_simulator/              ← Launch files, world Gazebo, plot_flight_data
├── VLM/
│   ├── scripts/
│   │   ├── mission_benchmark.py    ← Logger/auditor de métricas en tiempo real
│   │   └── latency_benchmark.py   ← Test de latencia standalone (sin simulador)
│   └── results/                    ← Resultados auto-generados por trial/misión
├── PX4-Autopilot/                  ← Firmware PX4 SITL
└── models/                         ← Assets 3D del simulador
```

---

## Líneas de Investigación Futuras

1. **Latencia vs Control Viability** *(en curso)*: Correlacionar tiempo de inferencia con Cross-Track Error para establecer un umbral máximo de latencia tolerable para UAVs.
2. **Prompt Engineering en Edge-AI**: Reducir Logic Errors en `moondream` (<2B params) sin fine-tuning, solo mediante Few-Shot prompting.
3. **Resiliencia de la FSM**: Medir cuántos frames erróneos consecutivos puede absorber la FSM antes de que el dron pierda la trayectoria definitivamente.
4. **Seeds / Variabilidad de Trayectorias**: Ejecutar misiones individuales (1, 2, 3) como trayectos de prueba independientes, usando el tercer argumento del script.

---

*Desarrollado para Benchmark de Cognición VLM en robótica aérea de lazo cerrado — orientado a publicación científica (ICRA / IROS / RA-L).*
