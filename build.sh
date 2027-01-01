#!/bin/bash
set -e
ROOT_DIR="$(cd "$(dirname "$0")" && pwd)"
mkdir -p "$ROOT_DIR/output/bin"

if command -v cmake >/dev/null 2>&1; then
    mkdir -p "$ROOT_DIR/build"
    cd "$ROOT_DIR/build"
    cmake -DCMAKE_BUILD_TYPE=Release "$ROOT_DIR"
    cmake --build . -j
else
    g++ -O3 -std=c++11 -Wall -Wextra -I"$ROOT_DIR/include" \
        "$ROOT_DIR/src/riekf.cpp" \
        "$ROOT_DIR/src/guards.cpp" \
        "$ROOT_DIR/src/pose_fusion.cpp" \
        "$ROOT_DIR/src/pose_fusion_c.cpp" \
        "$ROOT_DIR/examples/run_dataset.cpp" \
        -o "$ROOT_DIR/output/bin/pose_fusion_cli"
fi
echo "BUILD_OK"
