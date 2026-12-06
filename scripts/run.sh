#!/usr/bin/env bash
# Builds (if needed) and launches L2Viewer.app.
#
#   scripts/run.sh              # build release + open the app
#   scripts/run.sh --console    # run in the foreground so logs appear in this terminal
#   scripts/run.sh --no-build   # launch the existing build
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
APP="$ROOT/build/L2Viewer.app"

BUILD=1
CONSOLE=0
for arg in "$@"; do
  case "$arg" in
    --no-build) BUILD=0 ;;
    --console) CONSOLE=1 ;;
    *) echo "usage: $0 [--no-build] [--console]" >&2; exit 2 ;;
  esac
done

if [[ $BUILD -eq 1 || ! -d "$APP" ]]; then
  "$ROOT/scripts/build.sh" release
fi

if [[ $CONSOLE -eq 1 ]]; then
  exec "$APP/Contents/MacOS/L2Viewer"
else
  open "$APP"
fi
