#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."

BUILD="${1:-build/release}"
VERSION=18.1.8
if [[ -n "${CLANG_TIDY:-}" ]]; then
  TIDY=("$CLANG_TIDY")
elif [[ "$(uname)" == "Darwin" && -x /opt/homebrew/opt/llvm/bin/clang-tidy ]]; then
  TIDY=(/opt/homebrew/opt/llvm/bin/clang-tidy)
elif command -v uvx >/dev/null 2>&1; then
  TIDY=(uvx --quiet "clang-tidy==$VERSION")
else
  echo "need uv (for the pinned clang-tidy $VERSION) or CLANG_TIDY"; exit 2
fi
[[ -f "$BUILD/compile_commands.json" ]] || { echo "no compile_commands.json in $BUILD; configure and build first"; exit 2; }

EXTRA=()
if [[ "$(uname)" == "Darwin" ]]; then
  EXTRA+=(--extra-arg=-isysroot --extra-arg="$(xcrun --show-sdk-path)")
fi

files=$(find fsw -name '*.cpp' | sort)
count=$(echo "$files" | wc -l | tr -d ' ')
echo "clang-tidy ($("${TIDY[@]}" --version | grep -o 'version [0-9.]*')) on $count flight source files"
# shellcheck disable=SC2086
echo "$files" | xargs -P "${JOBS:-5}" -n 4 "${TIDY[@]}" -p "$BUILD" --quiet "${EXTRA[@]}"
echo "clang-tidy: clean"
