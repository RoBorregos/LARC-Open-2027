#!/usr/bin/env bash
# One-command end-to-end check inside the container:
#   launch the full sim stack (sim + localization + vision + mission + WebUI), start the mission,
#   then larc_bringup/e2e_check verifies localization vs ground truth, detections, mission progress
#   and the WebUI HTTP + WebSocket. Report: ${E2E_REPORT:-/out/e2e_report.json}. Exit code = verdict.
set -uo pipefail
DURATION=${E2E_DURATION:-45}
DETECTOR=${E2E_DETECTOR:-ai}
BACKEND=${E2E_BACKEND:-onnx}
RTF=${E2E_RTF:-0.5}
ZED_HZ=${E2E_ZED_HZ:-10}
REPORT=${E2E_REPORT:-/out/e2e_report.json}
mkdir -p "$(dirname "$REPORT")"
LOG="$(dirname "$REPORT")/e2e_launch.log"

echo "[e2e] launching sim stack (detector=$DETECTOR backend=$BACKEND rtf=$RTF zed_hz=$ZED_HZ MUJOCO_GL=${MUJOCO_GL:-})"
ros2 launch larc_bringup sim.launch.py seed:="${E2E_SEED:-3}" detector:="$DETECTOR" backend:="$BACKEND" \
    real_time_factor:="$RTF" zed_hz:="$ZED_HZ" webui:=true webui_port:=8080 >"$LOG" 2>&1 &
LAUNCH=$!
cleanup() { kill -INT "$LAUNCH" 2>/dev/null; sleep 2; kill -9 "$LAUNCH" 2>/dev/null; pkill -9 -f larc_ 2>/dev/null; true; }
trap cleanup EXIT

ros2 run larc_bringup e2e_check --duration "$DURATION" --webui http://127.0.0.1:8080 --report "$REPORT" \
    --wait "${E2E_WAIT:-240}"
RC=$?
echo "[e2e] exit $RC (launch log: $LOG)"
if [ "$RC" -ne 0 ]; then
    echo "----- last 60 launch log lines -----"; tail -n 60 "$LOG"
fi
exit $RC
