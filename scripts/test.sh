#!/usr/bin/env bash
# Runs the LidarKit unit tests (protocol parsing, point conversion, PLY I/O, and an
# end-to-end simulation of handheld motion-corrected scanning).
#
# Built in release mode (with testing enabled) because the ICP-based odometry test is
# very slow in debug builds. Needs a full Xcode install (XCTest is not in the CLT alone).
#   scripts/test.sh                       # all tests
#   scripts/test.sh --filter Handheld     # just the odometry tests
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
swift test -c release -Xswiftc -enable-testing "$@"
