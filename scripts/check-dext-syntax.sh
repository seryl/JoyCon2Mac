#!/bin/bash
# Type-checks the DriverKit extension without Xcode's build system, so it
# works wherever `xcrun` can find the DriverKit SDK (xcodebuild not needed).
#
# Mirrors Step 0 of build_driver.sh: iig generates the header and the
# .iig.cpp implementation, the header is copied under every class name the
# driver sources include from <local.joycon2mac.driver/...>, and both C++
# translation units are compiled with -fsyntax-only against the DriverKit SDK.
# Exits non-zero on the first diagnostic that is an error.
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT_DIR"

DEPLOYMENT_TARGET="25.4"
FRAMEWORK_NAME="local.joycon2mac.driver"
SDK="$(xcrun --sdk driverkit --show-sdk-path)"

TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT

echo "DriverKit SDK: $SDK"
echo "Step 1: Generating IIG sources into $TMP"
xcrun --sdk driverkit iig \
    --def VirtualJoyConDriver/VirtualJoyConDriver.iig \
    --header "$TMP/VirtualJoyConDriver.h" \
    --impl "$TMP/VirtualJoyConDriver.iig.cpp" \
    --framework-name "$FRAMEWORK_NAME" \
    --deployment-target "$DEPLOYMENT_TARGET" \
    -- \
    -x c++ \
    -std=c++17 \
    -D__IIG=1 \
    -isysroot "$SDK" \
    -I Shared

# Same header under the six class names (keep in sync with build_driver.sh).
mkdir -p "$TMP/$FRAMEWORK_NAME"
for name in VirtualJoyConDriver \
            VirtualJoyConGamepadDevice \
            VirtualJoyConDualSenseDevice \
            VirtualJoyConMouseDevice \
            VirtualJoyConKeyboardDevice \
            VirtualJoyConUserClient; do
    cp "$TMP/VirtualJoyConDriver.h" "$TMP/$FRAMEWORK_NAME/$name.h"
done

CLANG_ARGS=(
    -target "arm64-apple-driverkit$DEPLOYMENT_TARGET"
    -std=c++17
    -fsyntax-only
    -Wall
    -isysroot "$SDK"
    -iframework "$SDK/System/DriverKit/System/Library/Frameworks"
    -I "$TMP"
    -I "$TMP/$FRAMEWORK_NAME"
    -I VirtualJoyConDriver
    -I Shared
)

status=0
for src in VirtualJoyConDriver/VirtualJoyConDriver.cpp "$TMP/VirtualJoyConDriver.iig.cpp"; do
    echo "Step 2: Type-checking $src"
    if xcrun --sdk driverkit clang++ "${CLANG_ARGS[@]}" "$src"; then
        echo "OK   $src"
    else
        echo "FAIL $src" >&2
        status=1
    fi
done

if [ "$status" -ne 0 ]; then
    echo "DriverKit syntax check failed." >&2
    exit "$status"
fi
echo "DriverKit syntax check passed."
