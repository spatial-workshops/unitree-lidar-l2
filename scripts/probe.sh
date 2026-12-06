#!/usr/bin/env bash
# Command-line connection check for the L2 (no GUI). All arguments are passed to l2probe:
#
#   scripts/probe.sh                    # listen for 10 s using factory defaults
#   scripts/probe.sh --seconds 30 --ply first-scan.ply
#   scripts/probe.sh --lidar-ip 192.168.1.62 --local-port 6201
#   scripts/probe.sh --stop | --start   # put motor in standby / spin it up
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
swift build -c release --product l2probe >/dev/null
exec "$(swift build -c release --show-bin-path)/l2probe" "$@"
