#!/usr/bin/env bash
# Measure ROS 2 image topic FPS and timestamp drops via host-ros2 Docker.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
cd "${WS_ROOT}"

ROS_DOMAIN="${ROS_DOMAIN_ID:-0}"
PROBE_ARGS=()

usage() {
    cat <<EOF
Usage: $(basename "$0") [--domain <id>] [drop_probe.py options...]
  --domain <id>       ROS_DOMAIN_ID (default: ${ROS_DOMAIN})
  --fps <float>       Expected FPS (default: 30.0)
  --duration <float>  Measurement duration in seconds (default: 6.0)
  --topics <t1 ...>   Image topics to measure
  -h, --help          Show this help
EOF
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --domain) ROS_DOMAIN="$2"; shift 2 ;;
        -h|--help) usage; exit 0 ;;
        *) PROBE_ARGS+=("$1"); shift ;;
    esac
done

exec tools/host_ros2_run.sh --no-gpu --domain "${ROS_DOMAIN}" -- \
    python3 tools/internal/drop_probe.py "${PROBE_ARGS[@]}"
