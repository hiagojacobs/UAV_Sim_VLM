#!/bin/bash

# run_degraded_experiment.sh
# Corre el experimento de VLM asegurándose de que los QRs estén degradados
# y nombra la carpeta final con el sufijo "degraded"

TRIAL_NUM=${1:-1}
MODEL_NAME=${2:-"moondream"}
MISSION_ID=${3:-"2"}  # Misión 2 por defecto, ya que usa la torre (QRs)

function cleanup_and_scenario {
    echo ""
    echo "================================================="
    echo "   [CLEANUP] RESTAURANDO ESCENARIO NORMAL...     "
    echo "================================================="
    python3 /home/hiago/UAV_Sim_VLM/ros2_ws/src/uav_simulator/scripts/restore_qrs.py
    echo "¡Expimento degradado finalizado exitosamente! (Todos los logs ya están etiquetados nativamente como _degraded)"
}

# Ignoramos el Ctrl+C en el script actual para esperar a que ROS2 guarde sus gráficas
trap "echo 'Esperando a que ROS2 guarde las gráficas...'" SIGINT SIGTERM

echo "================================================="
echo "   PREPARANDO ESCENARIO: QR DEGRADATION TEST     "
echo "================================================="

python3 /home/hiago/UAV_Sim_VLM/ros2_ws/src/uav_simulator/scripts/degrade_qrs.py

echo ""
echo "Arrancando el script base de experimento..."
export DEGRADED_RUN=1
./run_vlm_experiment.sh $TRIAL_NUM $MODEL_NAME $MISSION_ID
RET_CODE=$?

# Cuando el run_vlm_experiment termine (ya sea por fin de misión o por Ctrl+C real), 
# el flujo continúa aquí y limpiamos de forma segura.
cleanup_and_scenario

exit $RET_CODE
