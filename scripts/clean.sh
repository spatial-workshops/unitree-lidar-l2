#!/usr/bin/env bash
# Removes build products.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
rm -rf "$ROOT/.build" "$ROOT/build"
echo "Cleaned."
