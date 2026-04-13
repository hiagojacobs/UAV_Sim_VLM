# VLM UAV Simulation - VLM Mission

Este repositorio contiene el entorno de simulación para el desafío VLM UAV, ahora potenciado con capacidades de **Modelos de Lenguaje y Visión (VLM)** para la navegación autónoma y toma de decisiones.

## Desarrollos VLM (Rama vlm-mision)

Se ha implementado una arquitectura de "Copiloto Visual" que utiliza **Llama 3.2 Vision (11B)** corriendo localmente vía **Ollama**.

### Componentes Clave:
- **`vlm_copilot` (Package ROS2):** Puente entre el flujo de imágenes del dron y el modelo VLM.
- **`vlm_indoor_advisor_node.py`:** Nodo que sustituye la visión clásica (OpenCV) por razonamiento visual para:
  - Detección y lectura de códigos QR.
  - Seguimiento de líneas de navegación.
  - Identificación de obstáculos (conos) y objetivos (Towers/Buildings).
- **`vlm_client.py`:** Cliente robusto para Ollama con auto-reparación de JSON y manejo de timeouts.
- **`indoor_prompts.py`:** Sistema de prompts optimizados para misiones en interiores.

### Optimizaciones Realizadas:
- **Ultra-Flat JSON:** Se rediseñaron los esquemas de respuesta del modelo a formatos planos para maximizar la fiabilidad en modelos de 11B parámetros.
- **Auto-Repair Logic:** El cliente VLM ahora corrige automáticamente errores sintácticos comunes (falta de comas, comillas rotas) en las respuestas del modelo.
- **Dual Camera Support:** Capacidad de procesar vistas frontales y cenitales simultáneamente.

## Instalación y Requisitos

1.  **Ollama:** Debes tener instalado Ollama y el modelo necesario:
    ```bash
    ollama pull llama3.2-vision:11b
    ```
2.  **Dependencias Python:**
    ```bash
    pip install -r requirements.txt
    ```

## Cómo Ejecutar el Experimento VLM (Multi-Arquitectura)

Para lanzar la simulación completa de forma estandarizada y hacer *benchmarking* con distintos modelos VLM, utiliza el script orquestador permitiendo pasar el número de PRUEBA y el NOMBRE DEL MODELO instalado en Ollama:

```bash
# Sintaxis base:
./run_vlm_experiment.sh [TRIAL_NUMBER] [MODEL_NAME]
```

**Ejemplos Reales:**

*   **Para el modelo Pesado Fiable (Predeterminado):**
    ```bash
    ./run_vlm_experiment.sh 1 llama3.2-vision:11b
    ```
*   **Para el modelo Mediano Rápido:**
    ```bash
    ./run_vlm_experiment.sh 1 llava-llama3
    ```
*   **Para el modelo Micro (Test de estrés de alucinaciones):**
    ```bash
    ./run_vlm_experiment.sh 1 moondream
    ```

Este script orquesta rigurosamente con retrasos (delays) estabilizadores:
1.  El inicio y sincronización de física en Gazebo + PX4 (EKF2).
2.  El lanzamiento de la FSM, MAVROS y el supervisor inteligente `vlm_indoor_advisor_node`.
3.  La recolección limpia de métricas taxonómicas (Formato vs Lógica) en `VLM/results/`.
4.  La generación automática de gráficas completas de vuelo (*Tracking Error*, *Performance Charts*) en modo *headless*.

---
*Desarrollado para Benchmark de Cognición VLM en robótica aérea de lazo cerrado.*
