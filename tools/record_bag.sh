#!/usr/bin/env bash
# Record an RGB + IR stereo MCAP ros2 bag from a host-connected RealSense D455.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
cd "${WS_ROOT}"

PROFILE="848x480@30"
OUT_PATH=""
RECORD="true"
ROS_DOMAIN="${ROS_DOMAIN_ID:-0}"
DURATION=""
IR_AUTO_EXPOSURE=""
IR_EXPOSURE="0"
IR_GAIN="0"

usage() {
    cat <<EOF
Usage: $(basename "$0") [options]
  --profile <WxH@FPS>          Color/IR stream profile (default: ${PROFILE})
  --out <path>                 Output bag directory (default: dataset/rosbags/d455_<profile>_<timestamp>)
  --ir-exposure <us>           Manual IR exposure in microseconds (disables IR auto-exposure)
  --ir-gain <val>              Manual IR gain (16..248, used with manual IR exposure)
  --ir-auto-exposure <bool>    Explicitly set IR auto-exposure true/false (default: false if --ir-exposure > 0 else true)
  --preview-only               Open camera + preview without recording a bag
  --duration <sec>             Optional auto-stop duration in seconds (default: Ctrl-C)
  --domain <id>                ROS_DOMAIN_ID (default: ${ROS_DOMAIN})
  -h, --help                   Show this help
EOF
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --profile) PROFILE="$2"; shift 2 ;;
        --out) OUT_PATH="$2"; shift 2 ;;
        --ir-exposure) IR_EXPOSURE="$2"; shift 2 ;;
        --ir-gain) IR_GAIN="$2"; shift 2 ;;
        --ir-auto-exposure) IR_AUTO_EXPOSURE="$2"; shift 2 ;;
        --preview-only) RECORD="false"; shift ;;
        --duration) DURATION="$2"; shift 2 ;;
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

LAUNCH_ARGS=(
    "ros2" "launch" "tools/internal/record_bag.py"
    "profile:=${PROFILE}"
    "record:=${RECORD}"
    "ir_exposure:=${IR_EXPOSURE}"
    "ir_gain:=${IR_GAIN}"
)
if [[ -n "${IR_AUTO_EXPOSURE}" ]]; then
    LAUNCH_ARGS+=("ir_auto_exposure:=${IR_AUTO_EXPOSURE}")
fi
if [[ -n "${OUT_PATH}" ]]; then
    LAUNCH_ARGS+=("out:=${OUT_PATH}")
fi

if [[ -n "${DURATION}" ]]; then
    exec tools/host_ros2_run.sh --usb --domain "${ROS_DOMAIN}" -- \
        bash -c "timeout -s INT '${DURATION}s' ${LAUNCH_ARGS[*]} || true"
else
    exec tools/host_ros2_run.sh --usb --domain "${ROS_DOMAIN}" -- \
        "${LAUNCH_ARGS[@]}"
fi
