#!/bin/bash
# Runs every host-side test lane in one go, stopping at the first failure:
#   1. CMake/CTest unit tests (BUILD_TESTING=ON) in build-tests/
#   2. Swift heading-reference tests (see tests/HeadingReferenceTests.swift)
#   3. Python gyro pointer math tests
#   4. Type-check of the SwiftUI app
#
# Needs CMake, the Xcode command line tools (clang++, swiftc) and python3.
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
BUILD_DIR="$ROOT_DIR/build-tests"
cd "$ROOT_DIR"

step() { printf '\n==> %s\n' "$*"; }
ok()   { printf 'OK   %s\n' "$*"; }

step "Configuring CMake tests in $BUILD_DIR"
cmake -S . -B "$BUILD_DIR" -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release
ok "cmake configure"

step "Building test targets"
cmake --build "$BUILD_DIR" --config Release --parallel "$(sysctl -n hw.ncpu)"
ok "cmake build"

step "Running CTest"
ctest --test-dir "$BUILD_DIR" --build-config Release --output-on-failure
ok "ctest"

step "Running Swift heading-reference tests"
swiftc -parse-as-library JoyCon2MacApp/OrientationModel.swift \
    tests/HeadingReferenceTests.swift -o "$BUILD_DIR/heading_reference_tests"
"$BUILD_DIR/heading_reference_tests"
ok "heading_reference_tests"

step "Running Python gyro pointer math tests"
python3 -I tests/test_gyro_pointer_math.py
ok "test_gyro_pointer_math.py"

step "Type-checking the SwiftUI app"
swiftc -typecheck -target arm64-apple-macosx13.0 \
    -framework SwiftUI -framework AppKit -framework Combine \
    -framework SystemExtensions -framework UniformTypeIdentifiers \
    JoyCon2MacApp/*.swift
ok "swiftc -typecheck JoyCon2MacApp"

printf '\nAll test lanes passed.\n'
