#!/usr/bin/env bash
# View the target /teleop_debug/overlay/image/compressed (JPEG) 2D skeleton stream.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
cd "${WS_ROOT}"

TOPIC="/teleop_debug/overlay/image/compressed"
ROS_DOMAIN="${ROS_DOMAIN_ID:-0}"

usage() {
    cat <<EOF
Usage: $(basename "$0") [options]
  --topic <name>    CompressedImage topic (default: ${TOPIC})
  --domain <id>     ROS_DOMAIN_ID (default: ${ROS_DOMAIN})
  -h, --help        Show this help
EOF
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --topic) TOPIC="$2"; shift 2 ;;
        --domain) ROS_DOMAIN="$2"; shift 2 ;;
        -h|--help) usage; exit 0 ;;
        *) echo "Unknown option: $1" >&2; usage >&2; exit 1 ;;
    esac
done

export DISPLAY="${DISPLAY:-:0}"
if [[ -z "${XAUTHORITY:-}" || ! -r "${XAUTHORITY}" ]]; then
    XAUTH_CANDIDATE="$(ls /run/user/"$(id -u)"/.mutter-Xwaylandauth.* 2>/dev/null | head -n 1 || true)"
    if [[ -n "${XAUTH_CANDIDATE}" ]]; then
        export XAUTHORITY="${XAUTH_CANDIDATE}"
    fi
fi

exec tools/host_ros2_run.sh --domain "${ROS_DOMAIN}" -- \
    python3 tools/internal/view_overlay.py --topic "${TOPIC}"
