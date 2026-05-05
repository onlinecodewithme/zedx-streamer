#!/usr/bin/env bash
# ──────────────────────────────────────────────────────────────
# build.sh — builds both sender and receiver
# ──────────────────────────────────────────────────────────────
set -e
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

build_component() {
    local name="$1"
    local dir="$SCRIPT_DIR/$name"
    local build_dir="$dir/build"
    echo ""
    echo "════════════════════════════════════════"
    echo "  Building: $name"
    echo "════════════════════════════════════════"
    mkdir -p "$build_dir"
    cd "$build_dir"
    cmake .. -DCMAKE_BUILD_TYPE=Release
    make -j"$(nproc)"
    echo "  ✓ $name built → $build_dir/zed_${name}"
    cd "$SCRIPT_DIR"
}

build_component sender
build_component receiver

echo ""
echo "════════════════════════════════════════"
echo "  Build complete!"
echo ""
echo "  SENDER (run on the robot / camera host):"
echo "    ./sender/build/zed_sender [base_port] [fps] [bitrate_kbps]"
echo "    Default: port=30000, fps=30, bitrate=8000kbps"
echo "    Camera ports: 30000, 30002, 30004, 30006"
echo ""
echo "  RECEIVER (run on the remote workstation):"
echo "    ./receiver/build/zed_receiver <host-ip>:30000 <host-ip>:30002 ..."
echo "    Example: ./receiver/build/zed_receiver 192.168.1.100:30000 192.168.1.100:30002"
echo "════════════════════════════════════════"
