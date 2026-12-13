#!/usr/bin/env bash
set -euo pipefail

IMAGE_NAME="san_de9_ipar4:humble"
MODE="${1:-normal}"

if command -v podman >/dev/null 2>&1; then
    RUNTIME="podman"
    EXTRA_RUN_ARGS=(--security-opt label=disable)
elif command -v docker >/dev/null 2>&1; then
    RUNTIME="docker"
    EXTRA_RUN_ARGS=()
else
    echo "Error: neither podman nor docker was found in PATH." >&2
    exit 1
fi

echo "[run_demo] Using container runtime: ${RUNTIME}"
"${RUNTIME}" build -t "${IMAGE_NAME}" -f Containerfile .

case "${MODE}" in
    normal)
        exec "${RUNTIME}" run --rm -it "${EXTRA_RUN_ARGS[@]}" "${IMAGE_NAME}" \
            ros2 launch san_de9_ipar4 ipar4_cell.launch.py
        ;;
    obstacle)
        exec "${RUNTIME}" run --rm -it "${EXTRA_RUN_ARGS[@]}" "${IMAGE_NAME}" \
            ros2 launch san_de9_ipar4 ipar4_cell.launch.py \
            obstacle_position_m:=4.6 obstacle_appear_s:=2.5 obstacle_clear_s:=10.5
        ;;
    fault)
        exec "${RUNTIME}" run --rm -it "${EXTRA_RUN_ARGS[@]}" "${IMAGE_NAME}" \
            ros2 launch san_de9_ipar4 ipar4_cell.launch.py \
            fault_inject_after_s:=3.0 fault_target:=obstacle
        ;;
    dashboard)
        exec "${RUNTIME}" run --rm -it "${EXTRA_RUN_ARGS[@]}" "${IMAGE_NAME}" \
            ros2 run san_de9_ipar4 live_dashboard --live-sim operator --speed 1.0
        ;;
    test)
        exec "${RUNTIME}" run --rm "${EXTRA_RUN_ARGS[@]}" "${IMAGE_NAME}" \
            bash -c "cd /ws/src/san_de9_ipar4 && PYTHONPATH=. pytest -v && PYTHONPATH=. python3 run_campaign.py"
        ;;
    *)
        echo "Usage: $0 [normal|obstacle|fault|dashboard|test]" >&2
        exit 2
        ;;
esac
