#!/usr/bin/env bash
# Runs the LidarKit unit tests (protocol parsing, point conversion, PLY I/O).
# Needs a full Xcode install (XCTest is not shipped with the Command Line Tools alone).
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
swift test "$@"
