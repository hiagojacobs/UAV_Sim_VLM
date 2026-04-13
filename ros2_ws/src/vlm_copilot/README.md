# vlm_copilot

Paquete ROS 2 que integra un **Vision Language Model** (VLM) en el stack de la carrera **VLM Air – Autonomous Race**.

El VLM actúa como capa de **razonamiento de alto nivel** sobre el control CV clásico: toma decisiones en los puntos donde la visión clásica es ambigua (dirección de paso en H-gates, recuperación de línea perdida). El control de bajo nivel (seguimiento de línea, velocidad) sigue siendo responsabilidad de `vlm_race`.

---

## Tabla de contenidos

1. [Arquitectura](#arquitectura)
2. [Estructura del paquete](#estructura-del-paquete)
3. [Nodos](#nodos)
   - [vlm_race_advisor_node](#vlm_race_advisor_node)
   - [vlm_preplanner_node](#vlm_preplanner_node)
4. [Integración con vlm_race](#integración-con-vlm_race)
5. [Configuración](#configuración)
6. [Logging](#logging)
7. [Launchers](#launchers)
8. [Requisitos](#requisitos)
9. [Build](#build)

---

## Arquitectura

```
vlm_race stack  ←──── race_manager_node  ←──── /vlm/vlm/race/gate_mode
                                           ←──── /vlm/vlm/race/line_recovery
                                                        ↑
                                           vlm_race_advisor_node
                                                        ↑
                                              Ollama (llama3.2-vision:11b)
                                                        ↑
                              /camera/forward  ─────────┤
                              /camera/down     ─────────┘
```

El `vlm_race_advisor_node` escucha las cámaras y el estado de la carrera. Cuando se activan condiciones específicas (H-gate detectado, línea perdida), lanza inferencia VLM en un hilo de daemon y publica su decisión. `race_manager_node` consume esas decisiones con TTL; si no hay advisory fresco, vuelve a la lógica CV clásica.

---

## Estructura del paquete

```
vlm_copilot/
├── vlm_copilot/                   # Módulos Python instalables
│   ├── __init__.py
│   ├── mavros_ctrl.py          # Helper MAVROS (usado por preplanner)
│   ├── node_logger.py          # Logger coloreado con archivo de log
│   ├── race_plan.py            # Tipos de datos del plan pre-carrera
│   ├── race_prompts.py         # Prompts VLM para H-gate y recuperación de línea
│   └── vlm_client.py           # Cliente HTTP Ollama (encode_image, call_ollama_raw)
│
├── scripts/
│   ├── vlm_race_advisor_node.py   # Asesor VLM para vlm_race (principal)
│   └── vlm_preplanner_node.py     # Escaneo pre-carrera 360° con VLM
│
├── config/
│   ├── vlm_race_sitl.yaml      # Parámetros del advisor (SITL)
│   └── vlm_preplan_sitl.yaml   # Parámetros del preplanner (SITL)
│
├── launch/
│   ├── vlm_copilot_race.launch.py    # Lanza vlm_race_advisor_node
│   └── vlm_copilot_preplan.launch.py # Lanza vlm_preplanner_node
│
├── CMakeLists.txt
├── package.xml
└── README.md
```

---

## Nodos

### vlm_race_advisor_node

Asesor VLM en tiempo real para la carrera. **No controla el dron directamente**; publica decisiones que `race_manager_node` puede usar como override.

#### Subscripciones

| Tópico | Tipo | Descripción |
|--------|------|-------------|
| `/camera/forward/image_raw` | `sensor_msgs/Image` | Cámara frontal (H-gate decision) |
| `/camera/down/image_raw` | `sensor_msgs/Image` | Cámara inferior (line recovery) |
| `/vlm/race/gate_detected` | `std_msgs/Bool` | Gate detectado por CV |
| `/vlm/race/gate_area` | `std_msgs/Float32` | Área del gate en px² |
| `/vlm/vision/line_detected` | `std_msgs/Bool` | Línea detectada |
| `/vlm/vision/line_offset` | `std_msgs/Float32` | Offset lateral de la línea |
| `/vlm/race/status` | `std_msgs/String` | Estado de la carrera |
| `/mavros/local_position/pose` | `geometry_msgs/PoseStamped` | Altitud del dron |

#### Publicaciones

| Tópico | Tipo | Descripción |
|--------|------|-------------|
| `/vlm/vlm/race/gate_mode` | `std_msgs/String` | `bottom_entry` / `top_entry` |
| `/vlm/vlm/race/gate_confidence` | `std_msgs/Float32` | Confianza de la decisión gate |
| `/vlm/vlm/race/line_recovery` | `std_msgs/String` | `left` / `right` / `forward` / `stop` |
| `/vlm/vlm/race/line_confidence` | `std_msgs/Float32` | Confianza de la decisión recovery |
| `/vlm/vlm/race/reasoning` | `std_msgs/String` | Razonamiento del VLM |
| `/vlm/vlm/race/busy` | `std_msgs/Bool` | VLM procesando |
| `/vlm/vlm/race/debug_image` | `sensor_msgs/Image` | Overlay de debug |

#### Flujo de decisión

```
_decision_tick (2 Hz)
    ├── ¿gate_detected AND area > umbral AND no cooldown? → _gate_worker thread
    │       └── VLM: render_hgate(imagen_frontal) → bottom_entry/top_entry
    └── ¿line_lost AND no cooldown? → _line_worker thread
            └── VLM: render_line_recovery(imagen_inferior, last_offset) → left/right/forward/stop
```

---

### vlm_preplanner_node

Escaneo pre-carrera: el dron hace una rotación de 360° mientras el VLM analiza la escena y genera un `RacePlan` con las características de cada gate observado. El plan se serializa y puede ser consumido por `race_manager_node` al inicio de la carrera.

---

## Integración con vlm_race

`race_manager_node` fue modificado para consumir los advisories VLM con TTL:

```python
# Prioridad en decisión de gate horizontal:
if self._vlm_gate_mode and (now - self._vlm_gate_mode_time) < self._vlm_gate_mode_ttl:
    entry_mode = self._vlm_gate_mode          # override VLM
else:
    entry_mode = self._direction_marker_mode  # fallback CV clásico

# Recuperación de línea perdida:
if self._vlm_line_recovery and (now - self._vlm_line_rec_time) < self._vlm_line_rec_ttl:
    if self._vlm_line_recovery == 'left':  t.linear.y = +recovery_speed
    if self._vlm_line_recovery == 'right': t.linear.y = -recovery_speed
    if self._vlm_line_recovery == 'stop':  fwd_speed = 0.0
```

Si el VLM tarda o no responde, la carrera continúa con lógica CV clásica sin interrupción.

---

## Configuración

### `vlm_race_sitl.yaml`

```yaml
vlm_race_advisor_node:
  ros__parameters:
    ollama_url: "http://localhost:11434"
    vlm_model:  "llama3.2-vision:11b"
    gate_area_threshold:   8000.0   # px² mínimos para trigger
    gate_cooldown_sec:     5.0      # segundos entre consultas gate
    line_lost_threshold:   1.5      # segundos sin línea para trigger
    line_cooldown_sec:     3.0
    vlm_timeout_sec:       30.0
    debug_image_topic:     "/vlm/vlm/race/debug_image"
```

### `vlm_preplan_sitl.yaml`

Parámetros del preplanner: `scan_duration_sec`, `scan_yaw_rate`, `altitude`, etc.

---

## Logging

Todos los nodos usan `NodeLogger` que escribe en `~/vlm_logs/vlm_mission.log` y en consola con color.

Niveles:
- `INFO` — eventos normales
- `WARN` — condiciones degradadas
- `ERROR` — fallos
- `STATE` — transiciones de máquina de estados
- `VLM` — resultado de inferencia (`action`, `conf`, `reasoning`)

Ejemplo de salida:

```
[VLMRaceAdvisor] [VLM] action=bottom_entry  conf=0.87  "Marker on ground indicates bottom passage"
[VLMRaceAdvisor] [SM] IDLE → GATE_ANALYSIS
[VLMRaceAdvisor] [WARN] VLM timeout after 30.0s, keeping last decision
```

---

## Launchers

### Carrera (advisor en tiempo real)

```bash
ros2 launch vlm_copilot vlm_copilot_race.launch.py
```

Argumentos:
| Argumento | Default | Descripción |
|-----------|---------|-------------|
| `mode` | `sitl` | `sitl` o `real` |
| `vlm_model` | `llama3.2-vision:11b` | Modelo Ollama |
| `ollama_url` | `http://localhost:11434` | URL del servidor Ollama |

### Pre-carrera (escaneo 360°)

```bash
ros2 launch vlm_copilot vlm_copilot_preplan.launch.py
```

**Orden de operación recomendado:**

```bash
# Terminal 1: stack principal de la carrera
ros2 launch vlm_race vlm_race.launch.py

# Terminal 2: asesor VLM (arranca en paralelo)
ros2 launch vlm_copilot vlm_copilot_race.launch.py
```

---

## Requisitos

- ROS 2 Humble
- Python ≥ 3.10
- `ollama` corriendo localmente con modelo `llama3.2-vision:11b` descargado
- Dependencias Python: `opencv-python`, `numpy`, `requests`, `cv_bridge`
- Paquetes ROS: `sensor_msgs`, `std_msgs`, `geometry_msgs`, `mavros_msgs`

### Instalar el modelo

```bash
ollama pull llama3.2-vision:11b
```

---

## Build

```bash
cd ~/Desarrollo/uav_sim/ros2_ws
colcon build --packages-select vlm_copilot --symlink-install
source install/setup.bash
```
