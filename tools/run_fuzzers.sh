#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."

RUNS="${1:-10000000}"
OUT=build/fuzz/results
JOBS="${JOBS:-5}"

cmake --preset fuzz >/dev/null
cmake --build --preset fuzz -j "$JOBS" >/dev/null
mkdir -p "$OUT"

summary="$OUT/summary.txt"
: > "$summary"
status=0
for target in fuzz_uplink_stream fuzz_command_packet fuzz_cobs; do
  corpus="build/fuzz/corpus/$target"
  mkdir -p "$corpus"
  build/fuzz/fuzz/fuzz_make_seeds "$corpus" >/dev/null
  log="$OUT/$target.log"
  if build/fuzz/fuzz/"$target" "$corpus" -runs="$RUNS" -max_len=700 -seed=1 -print_final_stats=1 \
       -artifact_prefix="$OUT/$target-" >"$log" 2>&1; then
    verdict="no crashes"
  else
    verdict="FAILED (see $log)"
    status=1
  fi
  execs=$(grep -E '^stat::number_of_executed_units' "$log" | awk '{print $2}' || true)
  cov=$(grep -E ' cov: ' "$log" | tail -1 | sed -E 's/.* cov: ([0-9]+).*/\1/' || true)
  secs=$(grep -E '^Done ' "$log" | sed -E 's/.* in ([0-9]+) second.*/\1/' || true)
  echo "$target: ${execs:-?} executions, ${cov:-?} coverage edges, ${secs:-?} s, $verdict" | tee -a "$summary"
done
exit $status
