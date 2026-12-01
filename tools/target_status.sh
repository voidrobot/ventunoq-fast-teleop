#!/usr/bin/env bash
# Inspect Arduino VENTUNO Q target health, Qualcomm NPU/acceleration nodes,
# cameras (V4L2/USB), serial interfaces, Docker, and held BSP packages.

set -euo pipefail

TARGET_HOST="${VENTUNO_HOST:-ventuno-q}"
SSH_OPTS=(-o BatchMode=yes -o ConnectTimeout=5)

echo "[1/2] Checking SSH connectivity to ${TARGET_HOST}..."
if ! ssh "${SSH_OPTS[@]}" "${TARGET_HOST}" "true" >/dev/null 2>&1; then
    echo "Error: Cannot reach ${TARGET_HOST} via non-interactive SSH." >&2
    echo "Verify ~/.ssh/config and Ed25519 key authentication." >&2
    exit 1
fi

echo "[2/2] Collecting target status..."
ssh "${SSH_OPTS[@]}" "${TARGET_HOST}" '
set -euo pipefail

echo "=== Host & Kernel ==="
hostname
grep -E "^PRETTY_NAME=" /etc/os-release || true
uname -a

echo ""
echo "=== Disk Usage (/) ==="
df -h /

echo ""
echo "=== User & Groups ==="
id

echo ""
echo "=== Qualcomm Acceleration Nodes (NPU / GPU / DMA-Heap) ==="
ls -l /dev/fastrpc* /dev/dri/* /dev/dma_heap/* 2>/dev/null || echo "No acceleration nodes matched."

echo ""
echo "=== Video & Serial Devices ==="
ls -l /dev/video* 2>/dev/null || echo "No /dev/video* devices detected."
ls -l /dev/ttyACM* /dev/ttyUSB* /dev/ttyHS* 2>/dev/null || echo "No serial tty devices detected."

echo ""
echo "=== USB Devices ==="
if command -v lsusb >/dev/null 2>&1; then
    lsusb
else
    echo "lsusb: not installed"
fi

echo ""
echo "=== Docker Status ==="
if command -v docker >/dev/null 2>&1; then
    docker --version
    docker ps --format "table {{.Names}}\t{{.Status}}\t{{.Image}}" 2>/dev/null || echo "Docker daemon unavailable."
else
    echo "docker: not installed"
fi

echo ""
echo "=== Held BSP Packages ==="
apt-mark showhold 2>/dev/null || true
'
