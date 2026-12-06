#!/usr/bin/env bash
# Builds L2Viewer.app (and the l2probe CLI) from the command line.
#
#   scripts/build.sh            # release build -> build/L2Viewer.app
#   scripts/build.sh debug      # debug build
#
# Requires macOS 15 (Sequoia) or later and Xcode 16+ (or its Command Line Tools).
set -euo pipefail

CONFIG="${1:-release}"
case "$CONFIG" in release|debug) ;; *) echo "usage: $0 [release|debug]" >&2; exit 2 ;; esac

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

APP_NAME="L2Viewer"
BUNDLE_ID="${BUNDLE_ID:-org.spatialworkshops.L2Viewer}"
VERSION="${VERSION:-0.1.0}"
BUILD_NUMBER="${BUILD_NUMBER:-$(git rev-list --count HEAD 2>/dev/null || echo 1)}"
OUT_DIR="$ROOT/build"
APP="$OUT_DIR/$APP_NAME.app"

if [[ "$(uname -s)" != "Darwin" ]]; then
  echo "error: L2Viewer is a macOS app; run this on a Mac." >&2
  exit 1
fi
if ! command -v swift >/dev/null 2>&1; then
  echo "error: 'swift' not found. Install Xcode 16+ or run: xcode-select --install" >&2
  exit 1
fi

echo "==> swift build -c $CONFIG"
swift build -c "$CONFIG" --product "$APP_NAME"
swift build -c "$CONFIG" --product l2probe
BIN_DIR="$(swift build -c "$CONFIG" --show-bin-path)"

echo "==> Assembling $APP"
rm -rf "$APP"
mkdir -p "$APP/Contents/MacOS" "$APP/Contents/Resources"
cp "$BIN_DIR/$APP_NAME" "$APP/Contents/MacOS/$APP_NAME"
sed -e "s/__BUNDLE_ID__/$BUNDLE_ID/" \
    -e "s/__VERSION__/$VERSION/" \
    -e "s/__BUILD__/$BUILD_NUMBER/" \
    "$ROOT/Resources/Info.plist" > "$APP/Contents/Info.plist"
printf 'APPL????' > "$APP/Contents/PkgInfo"

# Copy any SwiftPM resource bundles (none today, but keeps future resources working).
find "$BIN_DIR" -maxdepth 1 -name "*.bundle" -exec cp -R {} "$APP/Contents/Resources/" \; 2>/dev/null || true

cp "$BIN_DIR/l2probe" "$OUT_DIR/l2probe"

echo "==> Code signing (ad-hoc)"
codesign --force --deep --sign - "$APP"

echo
echo "Built: $APP"
echo "       $OUT_DIR/l2probe"
echo "Run:   scripts/run.sh   (or: open \"$APP\")"
