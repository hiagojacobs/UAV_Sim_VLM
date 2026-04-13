#!/bin/bash

# Matar procesos huerfanos previos para reiniciar limpio
echo "Limpiando procesos anteriores..."
pkill -f "ros2 launch"
pkill -f "px4"
pkill -f "gz"
pkill -f "mission_benchmark"
sleep 2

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

echo "[2/4] Iniciando la Inteligencia (VLM) y MAVROS..."
source /opt/ros/humble/setup.bash
source ~/VLM_UAV_Sim/ros2_ws/install/setup.bash
ros2 launch vlm_copilot vlm_copilot_indoor.launch.py vlm_model:=$MODEL_NAME &
MISSION_PID=$!

echo "--> Esperando 15 segundos a que el Mission Manager se conecte en IDLE..."
sleep 15

echo "[3/4] Iniciando el Recolector de Datos del Paper..."
source /opt/ros/humble/setup.bash
source ~/VLM_UAV_Sim/ros2_ws/install/setup.bash
python3 ~/VLM_UAV_Sim/VLM/scripts/mission_benchmark.py --model "$MODEL_NAME" --trial $TRIAL_NUM --mission "$MISSION_ID" &
BENCH_PID=$!

echo "--> Esperando 10 segundos finales antes de mandar instrucción de despegue..."
sleep 10

echo "[4/4] Enviando Señal de DESPEGUE..."
source /opt/ros/humble/setup.bash
if [ "$MISSION_ID" = "all" ]; then
    echo "--> Iniciando MISIÓN COMPLETA (Todos los objetivos)"
    ros2 topic pub --once /vlm/mission_start std_msgs/msg/Bool "{data: true}"
else
    echo "--> Iniciando MISIÓN INDIVIDUAL: Objetivo $MISSION_ID"
    ros2 topic pub --once /vlm/mission_${MISSION_ID}_start std_msgs/msg/Bool "{data: true}"
fi

echo "================================================="
echo "¡MISIÓN LANZADA! MIRA TU SIMULADOR"
echo "Todos los procesos corren de fondo."
echo "Para matar todo (y guardar el CSV en pleno vuelo): presiona Ctrl+C"
echo "================================================="
wait $SIM_PID
wait $MISSION_PID
wait $BENCH_PID
