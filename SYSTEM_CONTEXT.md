# VLM_UAV_Sim: System Context & Agent Handover

> **PARA EL AGENTE ANTIGRAVITY LEYENDO ESTO:** 
> Estás operando en el entorno `VLM_UAV_Sim`, un framework avanzado de simulación para navegación aérea autónoma (UAVs) que vincula Robótica Fuerte (ROS 2 + PX4) con Soft-AI (Modelos Visuales de Lenguaje vía Ollama). Tu labor es asistir al usuario entendiendo que este sistema ya es funcional, tiene un benchmark de investigación publicado y opera bajo estrictas reglas de latencia y taxonomía de respuestas.

---

## 1. Core Architecture (Arquitectura Híbrida)
El dron nunca es controlado directamente por la IA generativa. Se utiliza una **Arquitectura de Lazo Cerrado Híbrida**:
*   **Low-Level (FSM & MAVROS):** El paquete `vlm_mission` contiene una Máquina de Estados Finita (Finite State Machine). Sus nodos (`mission_manager_node.py`, `navigation_node.py`) envían setpoints crudos de velocidad y altitud vía MAVROS usando Offboard Control.
*   **High-Level (VLM Copilot):** El paquete `vlm_copilot` (antes fira_vlm) levanta un nodo asíncrono (`vlm_indoor_advisor_node.py`). Extrae fotogramas (*frames*) de la cámara cenital o frontal (Gazebo Camera Topics) a baja frecuencia y las manda a Ollama vía un cliente Python (`vlm_client.py`). Ollama devuelve consejos tácticos (ej. `"move_left"`).

## 2. Regla de Oro: The "Strict JSON Schema"
El mayor foco de la investigación actual es medir las _Alucinaciones Taxonómicas_. 
Para que la FSM use el output del VLM sin crashear en Python:
1.  El modelo VLM **DEBE** devolver UNICAMENTE un JSON ultra-plano.
2.  Las "keys" esperadas son binariamente inflexibles (Ej: `"line_visible"`, `"advice"`, `"qr_visible"`).

## 3. Benchmarking Framework (`VLM/scripts/mission_benchmark.py`)
Existe un script paralelo que escucha el tópico ROS del VLM y audita temporalmente la calidad de sus JSON.
*   **Format Error:** El VLM falló en la sintaxis y no es un JSON legal (se rompió una llave, empezó a hablar narrativamente).
*   **Logic Error:** El JSON es un código sintácticamente legal, pero el modelo olvidó o inventó claves (ej: puso `{"calidad": "buena"}` en lugar de `{"advice": "hold"}`). El dron descarta estos frames ciegamente generando *Tracking Errors* en vuelo.
*   **Correct:** Output sintáctica y semánticamente inquebrantable.

*Los CSV resultantes y las gráficas se depositan automáticamente en subcarpetas dentro de `VLM/results/`.*

## 4. Current Setup & Execution
El usuario corre todo el orquestador usando el super-script en bash:
`./run_vlm_experiment.sh [TRIAL_NUM] [MODEL_NAME]`

Los modelos actualmente mapeados y debugeados en Ollama local son:
- `llama3.2-vision:11b` (Estrella pesada, 100% Correct Rate).
- `llava-llama3` (~8B, Óptimo en latencia, ~99% Correct Rate).
- `moondream` (1.8B Micro, Rápido pero con >85% Logic Error).

## 5. Instrucciones para Desarrollo Futuro
- **NO usar cat, grep o ls libremente en bash.** Eres un entorno Antigravity maduro, usa las APIs `view_file`, `list_dir`, `grep_search`.
- Respeta los directorios `ros2_ws/src/vlm_mission` y `ros2_ws/src/vlm_copilot`.
- Si modificas mensajes o launch files, siempre recuerda correr temporalmente el build path para ROS 2 (`colcon build`).
- Mantén el énfasis en que este proyecto está enmarcado hacia papers científicos: prioriza gráficas, reproducibilidad y determinismo lógico de los LLMs.
