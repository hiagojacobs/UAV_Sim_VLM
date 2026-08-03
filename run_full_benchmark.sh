#!/bin/bash
# =============================================================================
# run_full_benchmark.sh — Benchmark completo desatendido para paper 2
#
# Objetivos:
#   1. Completar hasta N_TARGET trials por modelo en entorno NORMAL
#   2. Completar hasta N_TARGET trials por modelo en entorno DEGRADADO
#   3. Stress test variando qr_scan_interval_sec (frec. de consulta al VLM)
#
# Uso:
#   ./run_full_benchmark.sh [--mode normal|degraded|stress|all] [--target N]
#
# Ejemplos:
#   ./run_full_benchmark.sh                       # modo all, 10 trials por combo
#   ./run_full_benchmark.sh --mode normal         # solo entorno normal
#   ./run_full_benchmark.sh --mode stress         # solo stress test
#   ./run_full_benchmark.sh --target 5 --mode degraded
# =============================================================================

# ── Configuración ─────────────────────────────────────────────────────────────

cleanup_all() {
    echo -e "\n\033[1;31m[ABORTANDO]\033[0m Interrupción detectada. Matando todo..."
    pkill -f "run_vlm_experiment.sh" || true
    pkill -f "run_degraded_experiment.sh" || true
    bash ~/UAV_Sim_VLM/ros2_ws/src/uav_simulator/scripts/clean_sim.sh 2>/dev/null || true
    exit 1
}
trap cleanup_all SIGINT SIGTERM

N_TARGET=10
MISSION_ID=1
RESULTS_DIR=~/UAV_Sim_VLM/VLM/results/paper2_notebook/mission${MISSION_ID}
LAUNCH_FILE=~/UAV_Sim_VLM/ros2_ws/src/vlm_copilot/launch/vlm_copilot_indoor.launch.py
WAIT_BETWEEN=20   # segundos entre trials para limpieza de procesos

# Forzar el uso del Python del sistema y no el de Conda
export PATH="/usr/bin:/usr/local/bin:$PATH"

MODELS_FULL=("no_vlm" "moondream" "llava-llama3" "llama3.2-vision:11b")

# Stress test: Intervalos de scan para el stress test (segundos entre calls al VLM)
STRESS_INTERVALS=("30" "15" "10" "5" "2")
STRESS_MODELS=("llama3.2-vision:11b" "llava-llama3" "moondream")
STRESS_TRIALS=5

# ── Parsear argumentos ────────────────────────────────────────────────────────
TARGET_MODEL=""
MODE="all"
while [[ $# -gt 0 ]]; do
    case $1 in
        --mode)   MODE="$2";     shift 2 ;;
        --target) N_TARGET="$2"; shift 2 ;;
        --model)  TARGET_MODEL="$2"; shift 2 ;;
        *)        echo "Argumento desconocido: $1"; exit 1 ;;
    esac
done

if [ -n "$TARGET_MODEL" ]; then
    MODELS_FULL=("$TARGET_MODEL")
fi

# ── Utilidades ────────────────────────────────────────────────────────────────
log()      { echo -e "\n\033[1;36m[BENCH $(date +%H:%M:%S)]\033[0m $1"; }
log_ok()   { echo -e "\033[1;32m  ✓\033[0m $1"; }
log_warn() { echo -e "\033[1;33m  ⚠\033[0m $1"; }
log_skip() { echo -e "\033[0;90m  →\033[0m $1 (saltando)"; }

model_to_slug() {
    echo "$1" | sed 's|:|_|g'
}

count_trials() {
    # $1=slug, $2=sufijo (ej: "" para normal, "_degraded", "_stress_int10")
    local pattern="${RESULTS_DIR}/$(model_to_slug $1)${2}_trial*"
    ls -d $pattern 2>/dev/null | wc -l
}

patch_qr_interval() {
    local sec="$1"
    log "Parchando qr_scan_interval_sec = ${sec}s..."
    sed -i "s/'qr_scan_interval_sec':.*/'qr_scan_interval_sec': ${sec}.0/" \
        ~/UAV_Sim_VLM/ros2_ws/src/vlm_copilot/launch/vlm_copilot_indoor.launch.py
    
    # Recompilar silenciosamente para que tome el parametro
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
    local degraded="${3:-false}"
    local extra_label="${4:-}"   # e.g. "stress_int10"

    log "→ Trial #${trial_num} | ${model} | degradado=${degraded} ${extra_label}"

    cd ~/UAV_Sim_VLM

    if [ "$degraded" = "true" ]; then
        # Exportar label extra para run_degraded_experiment si aplica
        export STRESS_LABEL="$extra_label"
        timeout --foreground 660 ./run_degraded_experiment.sh "$trial_num" "$model" "$MISSION_ID"
        RET=$?
    else
        export STRESS_LABEL="$extra_label"
        timeout --foreground 660 ./run_vlm_experiment.sh "$trial_num" "$model" "$MISSION_ID"
        RET=$?
    fi

    # Manejar el código de salida
    if [ $RET -eq 130 ]; then
        log_warn "Detectado SIGINT (Ctrl+C). Abortando suite de pruebas..."
        cleanup_all
    elif [ $RET -eq 124 ]; then
        log_warn "Trial excedió el timeout de 660s. Continuando con el próximo..."
    elif [ $RET -ne 0 ]; then
        log_warn "Trial terminó con error (código $RET). Continuando con el próximo para no frenar la suite..."
    fi

    log_ok "Trial finalizado. Pausa ${WAIT_BETWEEN}s..."
    sleep $WAIT_BETWEEN
}

# ── Fase 1: Normal ────────────────────────────────────────────────────────────
phase_normal() {
    log "════════ FASE 1: ENTORNO NORMAL ════════"
    for MODEL in "${MODELS_FULL[@]}"; do
        SLUG=$(model_to_slug "$MODEL")
        EXISTING=$(count_trials "$MODEL" "")
        NEEDED=$(( N_TARGET - EXISTING ))

        if [ $NEEDED -le 0 ]; then
            log_skip "${MODEL}: ${EXISTING}/${N_TARGET} trials normales ya completos"
            continue
        fi

        log "${MODEL}: ${EXISTING} existentes → corriendo ${NEEDED} más"
        for i in $(seq 1 $NEEDED); do
            TNUM=$(( EXISTING + i ))
            run_trial "$TNUM" "$MODEL" "false"
        done
    done
    log_ok "Fase 1 completada."
}

# ── Fase 2: Degradado ─────────────────────────────────────────────────────────
phase_degraded() {
    log "════════ FASE 2: ENTORNO DEGRADADO ════════"
    for MODEL in "${MODELS_FULL[@]}"; do
        SLUG=$(model_to_slug "$MODEL")
        EXISTING=$(count_trials "$MODEL" "_degraded")
        NEEDED=$(( N_TARGET - EXISTING ))

        if [ $NEEDED -le 0 ]; then
            log_skip "${MODEL}: ${EXISTING}/${N_TARGET} trials degradados ya completos"
            continue
        fi

        log "${MODEL} degradado: ${EXISTING} existentes → corriendo ${NEEDED} más"
        for i in $(seq 1 $NEEDED); do
            TNUM=$(( EXISTING + i ))
            run_trial "$TNUM" "$MODEL" "true"
        done
    done
    log_ok "Fase 2 completada."
}

# ── Fase 3: Stress Test ───────────────────────────────────────────────────────
phase_stress() {
    log "════════ FASE 3: STRESS TEST ════════"
    log "Modelos: ${STRESS_MODELS[*]}"
    log "Intervalos a probar: ${STRESS_INTERVALS[*]}s | Trials por intervalo: ${STRESS_TRIALS}"

    ORIGINAL_INTERVAL=2

    for S_MODEL in "${STRESS_MODELS[@]}"; do
        for INTERVAL in "${STRESS_INTERVALS[@]}"; do
            SUFFIX="_stress_int${INTERVAL}"
            EXISTING=$(count_trials "$S_MODEL" "$SUFFIX")
            NEEDED=$(( STRESS_TRIALS - EXISTING ))

            if [ $NEEDED -le 0 ]; then
                log_skip "Modelo ${S_MODEL} - Intervalo ${INTERVAL}s: ${EXISTING}/${STRESS_TRIALS} trials ya completos"
                continue
            fi

            patch_qr_interval "$INTERVAL"

            log "Modelo ${S_MODEL} - Intervalo ${INTERVAL}s: ${EXISTING} existentes → corriendo ${NEEDED} más"
            for i in $(seq 1 $NEEDED); do
                TNUM=$(( EXISTING + i ))
                run_trial "$TNUM" "$S_MODEL" "false" "stress_int${INTERVAL}"
            done
        done
        # Restaurar intervalo original para el próximo modelo
        patch_qr_interval "$ORIGINAL_INTERVAL"
    done

    log_ok "Fase 3 completada. Intervalo restaurado a ${ORIGINAL_INTERVAL}s."
}

# ── Resumen y confirmación ────────────────────────────────────────────────────
echo ""
echo "╔══════════════════════════════════════════════════════════╗"
echo "║           BENCHMARK COMPLETO — PAPER 2                  ║"
echo "║  Modo: ${MODE}  |  Target: ${N_TARGET} trials/combo  |  Misión: ${MISSION_ID}   ║"
echo "╚══════════════════════════════════════════════════════════╝"
echo ""
echo "Estado actual de trials (Misión ${MISSION_ID}):"
echo "─────────────────────────────────────────────────────────"
printf "%-28s %8s %10s\n" "Modelo" "Normal" "Degradado"
echo "─────────────────────────────────────────────────────────"
for MODEL in "${MODELS_FULL[@]}"; do
    NORM=$(count_trials "$MODEL" "" 2>/dev/null || echo 0)
    DEG=$(count_trials  "$MODEL" "_degraded" 2>/dev/null || echo 0)
    printf "%-28s %6d/%d %8d/%d\n" "$MODEL" "$NORM" "$N_TARGET" "$DEG" "$N_TARGET"
done
echo ""
echo "Stress test:"
for S_MODEL in "${STRESS_MODELS[@]}"; do
    echo "  >> Modelo: ${S_MODEL}"
    for INT in "${STRESS_INTERVALS[@]}"; do
        CNT=$(count_trials "$S_MODEL" "_stress_int${INT}" 2>/dev/null || echo 0)
        printf "     Intervalo %3ds: %d/%d trials\n" "$INT" "$CNT" "$STRESS_TRIALS"
    done
done
echo "─────────────────────────────────────────────────────────"
echo ""

if [ "${1:-}" != "--yes" ]; then
    read -p "¿Continuar con modo '${MODE}'? [s/N]: " -n 1 -r
    echo ""
    if [[ ! $REPLY =~ ^[SsYy]$ ]]; then
        log "Cancelado."; exit 0
    fi
fi

# ── Ejecutar ──────────────────────────────────────────────────────────────────
case $MODE in
    "normal")   phase_normal ;;
    "degraded") phase_degraded ;;
    "stress")   phase_stress ;;
    "all")      phase_normal; phase_degraded; phase_stress ;;
    *)          echo "Modo inválido: $MODE"; exit 1 ;;
esac

echo ""
echo "╔══════════════════════════════════════════════════════════╗"
echo "║            ¡BENCHMARK FINALIZADO!                       ║"
echo "║  Para generar gráficos del paper:                       ║"
echo "║  python3 VLM/scripts/compare_models.py                  ║"
echo "╚══════════════════════════════════════════════════════════╝"

#
# Objetivos:
#   1. Completar hasta N_TARGET trials por modelo en entorno NORMAL
#   2. Completar hasta N_TARGET trials por modelo en entorno DEGRADADO
#   3. Iterar sobre distintos qr_scan_interval_sec (stress test)
