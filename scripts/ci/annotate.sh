#!/usr/bin/env bash
# Turns Swift compiler / XCTest diagnostics in a log file into GitHub Actions annotations,
# so failures are visible in the PR / checks UI (and via the check-runs API).
#   scripts/ci/annotate.sh build.log
set -uo pipefail
LOG="$1"
[[ -f "$LOG" ]] || exit 0
ROOT="$(pwd)/"
grep -E '^/.+:[0-9]+:[0-9]+: (error|warning):|^/.+:[0-9]+: error:' "$LOG" | sort -u | head -60 |
while IFS= read -r line; do
  file="${line%%:*}"; rest="${line#*:}"
  lineno="${rest%%:*}"; rest="${rest#*:}"
  col=""
  if [[ "$rest" =~ ^([0-9]+):(.*)$ ]]; then col="${BASH_REMATCH[1]}"; rest="${BASH_REMATCH[2]}"; fi
  kind="error"; [[ "$rest" == *" warning:"* ]] && kind="warning"
  msg="${rest#* $kind: }"
  rel="${file#"$ROOT"}"
  echo "::$kind file=$rel,line=$lineno${col:+,col=$col}::$msg"
done
exit 0
