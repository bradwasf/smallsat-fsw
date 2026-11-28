#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."

VERSION=18.1.8
if [[ -n "${CLANG_FORMAT:-}" ]]; then
  FORMAT=("$CLANG_FORMAT")
elif command -v uvx >/dev/null 2>&1; then
  FORMAT=(uvx --quiet "clang-format==$VERSION")
else
  echo "need uv (for the pinned clang-format $VERSION) or CLANG_FORMAT"; exit 2
fi

files=$(find fsw sim sil apps tests fuzz -name '*.cpp' -o -name '*.hpp' | sort)
if [[ "${1:-}" == "--check" ]]; then
  # shellcheck disable=SC2086
  "${FORMAT[@]}" --dry-run --Werror $files
  echo "clang-format: clean ($(echo "$files" | wc -l | tr -d ' ') files)"
else
  # shellcheck disable=SC2086
  "${FORMAT[@]}" -i $files
fi
