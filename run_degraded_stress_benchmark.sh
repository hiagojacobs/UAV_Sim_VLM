#!/bin/bash
# =============================================================================
# run_degraded_stress_benchmark.sh - 1 Trial per model in Stress + Degraded
# =============================================================================

cleanup_all() {
    echo -e "\n\033[1;31m[ABORTANDO]\033[0m Interrupción detectada. Matando todo..."
    pkill -f "run_vlm_experiment.sh" || true
    pkill -f "run_degraded_experiment.sh" || true
    bash ~/UAV_Sim_VLM/ros2_ws/src/uav_simulator/scripts/clean_sim.sh 2>/dev/null || true
    exit 1
}
trap cleanup_all SIGINT SIGTERM

MISSION_ID=1
RESULTS_DIR=~/UAV_Sim_VLM/VLM/results/paper2_notebook/mission${MISSION_ID}
WAIT_BETWEEN=20

# Forzar el uso del Python del sistema y no el de Conda
export PATH="/usr/bin:/usr/local/bin:$PATH"

STRESS_INTERVALS=("30" "15" "10" "5" "2")

if [ -n "$1" ]; then
    STRESS_MODELS=("$1")
    echo "Modo individual: Ejecutando SOLO el modelo '$1'"
else
    STRESS_MODELS=("llama3.2-vision:11b" "llava-llama3" "moondream")
fi

STRESS_TRIALS=1

echo "Reiniciando el servicio de Ollama para liberar VRAM..."
sudo systemctl restart snap.ollama.listener.service
sleep 3

log()      { echo -e "\n\033[1;36m[BENCH $(date +%H:%M:%S)]\033[0m $1"; }
log_ok()   { echo -e "\033[1;32m  ✓\033[0m $1"; }
log_warn() { echo -e "\033[1;33m  ⚠\033[0m $1"; }

model_to_slug() {
    echo "$1" | sed 's|:|_|g'
}

count_trials() {
    local pattern="${RESULTS_DIR}/$(model_to_slug $1)${2}_trial*"
    ls -d $pattern 2>/dev/null | wc -l
}

patch_qr_interval() {
    local sec="$1"
    log "Parchando qr_scan_interval_sec = ${sec}s..."
    sed -i "s/'qr_scan_interval_sec':.*/'qr_scan_interval_sec': ${sec}.0/" \
        ~/UAV_Sim_VLM/ros2_ws/src/vlm_copilot/launch/vlm_copilot_indoor.launch.py
    
    source /opt/ros/humble/setup.bash
    cd ~/UAV_Sim_VLM/ros2_ws
    colcon build --packages-select vlm_copilot --cmake-args -DCMAKE_BUILD_TYPE=Release > /dev/null 2>&1
    source install/setup.bash
    cd ~/UAV_Sim_VLM
    log_ok "Compilado con qr_scan_interval_sec=${sec}s"
}

run_trial() {
    local trial_num="$1"
    local model="$2"
    local extra_label="$3"

    log "→ Trial #${trial_num} | ${model} | degradado=true ${extra_label}"

    cd ~/UAV_Sim_VLM
    export STRESS_LABEL="${extra_label}"
    
    # We call run_degraded_experiment.sh instead of run_vlm_experiment.sh
    timeout --foreground 660 ./run_degraded_experiment.sh "$trial_num" "$model" "$MISSION_ID"
    RET=$?

    if [ $RET -eq 130 ]; then
        log_warn "Detectado SIGINT (Ctrl+C). Abortando suite de pruebas..."
        cleanup_all
    fi

    log_ok "Trial finalizado. Pausa ${WAIT_BETWEEN}s..."
    sleep $WAIT_BETWEEN
}

log "════════ STRESS + DEGRADED TEST ════════"
ORIGINAL_INTERVAL=2

for S_MODEL in "${STRESS_MODELS[@]}"; do
    for INTERVAL in "${STRESS_INTERVALS[@]}"; do
        SUFFIX="_degraded_stress_int${INTERVAL}"
        EXISTING=$(count_trials "$S_MODEL" "$SUFFIX")
        NEEDED=$(( STRESS_TRIALS - EXISTING ))

        if [ $NEEDED -le 0 ]; then
            log_ok "Modelo ${S_MODEL} - Intervalo ${INTERVAL}s: ya completado"
            continue
        fi

        patch_qr_interval "$INTERVAL"

        for i in $(seq 1 $NEEDED); do
            TNUM=$(( EXISTING + i ))
            run_trial "$TNUM" "$S_MODEL" "degraded_stress_int${INTERVAL}"
        done
    done
    patch_qr_interval "$ORIGINAL_INTERVAL"
done

log_ok "Test completado."
