#!/bin/bash
# Remove target QR codes (qr_t1..qr_t4) from running Gazebo simulation.
# Run this AFTER the sim is fully loaded to test missions without target QRs.
# The crossroad QR codes are NOT affected.
#
# Usage:  ./remove_target_qrs.sh [world_name]
#   world_name defaults to "vlm_arena"

WORLD="${1:-vlm_arena}"

echo "Removing target QR codes from world: $WORLD"
for model in qr_t1 qr_t2 qr_t3 qr_t4; do
    gz service -s "/world/${WORLD}/remove" \
        --reqtype gz.msgs.Entity \
        --reptype gz.msgs.Boolean \
        --timeout 2000 \
        --req "name: \"${model}\", type: MODEL" 2>/dev/null \
        && echo "  ✓ $model removed" \
        || echo "  ✗ $model not found (already removed?)"
done
echo ""
echo "Done. Missions will use proximity-based target detection (qr_fallback)."
