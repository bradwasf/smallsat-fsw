#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."

OUT="${1:-docs/img/dashboard.svg}"
RT=build/release/apps/fsw_rt
GROUND=(uv run --quiet --project ground smallsat-ground)
LOG=build/release/demo_fsw_rt.log
[[ -x "$RT" ]] || { echo "build first: cmake --preset release && cmake --build --preset release"; exit 2; }

"$RT" --speed 20 --rate-dps 0.8 -0.5 0.6 >"$LOG" 2>&1 &
RT_PID=$!
"${GROUND[@]}" monitor --no-screen --export-svg "$OUT" >/dev/null 2>&1 &
MONITOR_PID=$!
trap 'kill $RT_PID $MONITOR_PID 2>/dev/null || true' EXIT
sleep 2

wait_for_mode() {
  for _ in $(seq 1 "$2"); do
    if tail -1 "$LOG" | grep -q "mode=$1 "; then return 0; fi
    sleep 1
  done
  echo "timed out waiting for $1"; tail -3 "$LOG"; return 1
}

"${GROUND[@]}" send PARAM_SET param_id=param.detumble_exit_hold_s value=30
"${GROUND[@]}" send PARAM_SET param_id=param.tlm_budget_bps value=115200
"${GROUND[@]}" send TLM_SET_PERIOD apid=0x030 period_ds=10
"${GROUND[@]}" send SET_TARGET_NADIR || true

wait_for_mode SUN_SAFE 240
for _ in $(seq 1 40); do
  if "${GROUND[@]}" send SET_MODE mode=Mode.NOMINAL_POINTING; then break; fi
  sleep 3
done
wait_for_mode NOMINAL_POINTING 30
sleep 12
"${GROUND[@]}" send WHEEL_ENABLE wheel=3 enable=0
"${GROUND[@]}" send PARAM_GET param_id=param.point_bandwidth_rps

sleep 6
kill -TERM $MONITOR_PID
wait $MONITOR_PID 2>/dev/null || true
kill -INT $RT_PID
wait $RT_PID 2>/dev/null || true
tail -1 "$LOG"
echo "dashboard image: $OUT"
