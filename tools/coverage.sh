#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."

BUILD=build/coverage
JOBS="${JOBS:-5}"

if command -v xcrun >/dev/null 2>&1; then
  PROFDATA="xcrun llvm-profdata"; COV="xcrun llvm-cov"
else
  PROFDATA="${LLVM_PROFDATA:-llvm-profdata}"; COV="${LLVM_COV:-llvm-cov}"
fi

cmake --preset coverage >/dev/null
cmake --build --preset coverage -j "$JOBS" >/dev/null
rm -rf "$BUILD/profiles" && mkdir -p "$BUILD/profiles"
LLVM_PROFILE_FILE="$PWD/$BUILD/profiles/%p-%m.profraw" \
  ctest --test-dir "$BUILD" -j "$JOBS" -LE python --output-on-failure >"$BUILD/ctest.log" 2>&1 \
  || { tail -30 "$BUILD/ctest.log"; exit 1; }
$PROFDATA merge -sparse "$BUILD"/profiles/*.profraw -o "$BUILD/coverage.profdata"

objects=("$BUILD/apps/sil_run")
for binary in "$BUILD"/tests/test_* "$BUILD"/fuzz/fuzz_uplink_stream "$BUILD"/fuzz/fuzz_command_packet \
              "$BUILD"/fuzz/fuzz_cobs; do
  [[ -x "$binary" ]] && objects+=(-object "$binary")
done
sources=$(find fsw -name '*.cpp' -o -name '*.hpp' | sort)
# shellcheck disable=SC2086
$COV report "${objects[@]}" -instr-profile="$BUILD/coverage.profdata" $sources >"$BUILD/coverage.txt"
tail -1 "$BUILD/coverage.txt" | awk '{printf "flight libraries (fsw/): %s line coverage, %s function coverage, %s region coverage\n", $10, $7, $4}'
echo "per-file table: $BUILD/coverage.txt"
