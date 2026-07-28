#!/bin/bash

# Matar procesos huerfanos previos para reiniciar limpio
echo "Limpiando procesos anteriores..."
pkill -f "ros2 launch"
pkill -f "px4"
pkill -f "gz"
pkill -f "mission_benchmark"
sleep 2

# Por seguridad extrema: si corremos el original directemante, restauramos siempre los QRs limpios.
# Si lo llamamos desde run_degraded_experiment, se setea la variable DEGRADED_RUN=1 para no deshacerlo.
if [ -z "$DEGRADED_RUN" ]; then
    echo "Restaurando texturas originales para asegurar un escenario limpio..."
    python3 ~/VLM_UAV_Sim/ros2_ws/src/uav_simulator/scripts/restore_qrs.py
fi

echo "[1/4] Iniciando el Simulador Gazebo y PX4..."
source /opt/ros/humble/setup.bash
source ~/VLM_UAV_Sim/ros2_ws/install/setup.bash
ros2 launch uav_simulator vlm_sim.launch.py &
SIM_PID=$!

echo "--> Esperando 45 segundos a que la física de Gazebo y el GPS (EKF2) carguen y se estabilicen por completo..."
sleep 45

TRIAL_NUM=${1:-1}
MODEL_NAME=${2:-"llama3.2-vision:11b"}
MISSION_ID=${3:-"all"}

if [ "$MODEL_NAME" = "no_vlm" ] || [ "$MODEL_NAME" = "baseline" ]; then
    echo "[2/4] Iniciando la Misión Base (Sin VLM - Classical Vision) y MAVROS..."
    source /opt/ros/humble/setup.bash
    source ~/VLM_UAV_Sim/ros2_ws/install/setup.bash
    ros2 launch vlm_mission vlm_mission_sitl.launch.py &
else
    echo "[2/4] Iniciando la Inteligencia VLM ($MODEL_NAME) y MAVROS..."
    source /opt/ros/humble/setup.bash
    source ~/VLM_UAV_Sim/ros2_ws/install/setup.bash
    ros2 launch vlm_copilot vlm_copilot_indoor.launch.py vlm_model:=$MODEL_NAME &
    sleep 3
    ros2 launch vlm_copilot vlm_debug.launch.py mode:=real &
fi
MISSION_PID=$!

echo "--> Esperando 15 segundos a que el Mission Manager se conecte en IDLE..."
sleep 15

echo "[3/4] Iniciando el Recolector de Datos del Paper..."
source /opt/ros/humble/setup.bash
source ~/VLM_UAV_Sim/ros2_ws/install/setup.bash

LOG_MODEL_NAME="$MODEL_NAME"
if [ -n "$DEGRADED_RUN" ]; then
    LOG_MODEL_NAME="${MODEL_NAME}_degraded"
fi
if [ -n "$STRESS_LABEL" ]; then
    LOG_MODEL_NAME="${LOG_MODEL_NAME}_${STRESS_LABEL}"
fi
if [ "$HARDWARE_CONSTRAINED" = "true" ]; then
    LOG_MODEL_NAME="${LOG_MODEL_NAME}_constrained"
fi

python3 ~/VLM_UAV_Sim/VLM/scripts/mission_benchmark.py --model "$LOG_MODEL_NAME" --trial $TRIAL_NUM --mission "$MISSION_ID" &
BENCH_PID=$!

echo "--> Esperando 15 segundos finales antes de mandar instrucción de despegue..."
sleep 15

echo "[4/4] Enviando Señal de DESPEGUE (5 intentos para garantizar recepción)..."
source /opt/ros/humble/setup.bash
for i in 1 2 3 4 5; do
    if [ "$MISSION_ID" = "all" ]; then
        echo "  --> Intento $i: Iniciando MISIÓN COMPLETA (Todos los objetivos)"
        ros2 topic pub --once /vlm/mission_start std_msgs/msg/Bool "{data: true}"
    else
        echo "  --> Intento $i: Iniciando MISIÓN INDIVIDUAL: Objetivo $MISSION_ID"
        ros2 topic pub --once /vlm/mission_${MISSION_ID}_start std_msgs/msg/Bool "{data: true}"
    fi
    sleep 0.5
done

echo "================================================="
echo "¡MISIÓN LANZADA! MIRA TU SIMULADOR"
echo "Todos los procesos corren de fondo."
echo "Para matar todo (y guardar el CSV en pleno vuelo): presiona Ctrl+C"
echo "================================================="

# Esperar SOLAMENTE a que el benchmark termine (misión completa o crash)
wait $BENCH_PID

echo "================================================="
echo "[EXIT] Benchmark Python terminó o guardó. Limpiando Gazebo..."
echo "================================================="
kill -2 $SIM_PID 2>/dev/null || true
kill -2 $MISSION_PID 2>/dev/null || true
pkill -f "ros2 launch"

