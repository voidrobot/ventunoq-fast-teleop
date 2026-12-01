#!/usr/bin/env bash
# One-stop host+target ros2 bag E2E test runner for ventunoq-fast-teleop.
# Orchestrates target teleop_live.launch.py, host ros2 bag play, and optional
# host 2D skeleton overlay / 3D SAPIEN visualizer, with deterministic cleanup.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
cd "${WS_ROOT}"

BAG_ARG="dataset/rosbags/d455_848x480_30"
USE_COLOR_DET="true"
ENABLE_OVERLAY=0
ENABLE_VISUALIZE=0
LOOP_FLAG="-l"
ROS_DOMAIN="${ROS_DOMAIN_ID:-0}"
HAND_CONFIG="schunk_svh_hand_right.yml"
RETARGETING_ADAPTER=""
UDP_PORT=9870
TARGET_HOST="${VENTUNO_HOST:-ventuno-q}"
TARGET_WS="/home/arduino/workspace/ventunoq-fast-teleop"

usage() {
    cat <<EOF
Usage: $(basename "$0") [options]
  --bag <path|name>        Bag directory or name under dataset/rosbags/ (default: d455_848x480_30)
  --no-color-detector      Disable RGB Stage 1 guide (IR-only 2-view detection)
  --overlay                Launch host 2D skeleton overlay viewer (tools/internal/view_overlay.py)
  --visualize              Launch host 3D SAPIEN viewer (teleop-visualize) and enable target UDP mirror
  --once                   Play bag once and exit (default: loop playback)
  --domain <id>            ROS_DOMAIN_ID for both host and target (default: ${ROS_DOMAIN})
  --hand-config <yml>          Robot hand retargeting YAML (default: ${HAND_CONFIG})
  --retargeting-adapter <name> Retargeting adapter override (e.g. dex_retargeting, dex_retargeting_one_euro)
  -h, --help                   Show this help
EOF
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --bag) BAG_ARG="$2"; shift 2 ;;
        --no-color-detector) USE_COLOR_DET="false"; shift ;;
        --overlay) ENABLE_OVERLAY=1; shift ;;
        --visualize) ENABLE_VISUALIZE=1; shift ;;
        --once) LOOP_FLAG=""; shift ;;
        --domain) ROS_DOMAIN="$2"; shift 2 ;;
        --hand-config) HAND_CONFIG="$2"; shift 2 ;;
        --retargeting-adapter) RETARGETING_ADAPTER="$2"; shift 2 ;;
        -h|--help) usage; exit 0 ;;
        *) echo "Unknown option: $1" >&2; usage >&2; exit 1 ;;
    esac
done

if [[ -d "${BAG_ARG}" ]]; then
    BAG_PATH="${BAG_ARG}"
elif [[ -d "dataset/rosbags/${BAG_ARG}" ]]; then
    BAG_PATH="dataset/rosbags/${BAG_ARG}"
else
    echo "Error: bag directory not found: ${BAG_ARG}" >&2
    exit 1
fi

HOST_PIDS=()
CLEANED=0
cleanup() {
    if [[ "${CLEANED}" -eq 1 ]]; then return; fi
    CLEANED=1
    echo ""
    echo "[play_bag_e2e] Stopping host and target processes..."
    for pid in "${HOST_PIDS[@]:-}"; do
        kill -INT "${pid}" 2>/dev/null || true
    done
    sleep 0.5
    for pid in "${HOST_PIDS[@]:-}"; do
        kill -9 "${pid}" 2>/dev/null || true
    done
    docker ps --filter ancestor=ventunoq-fast-teleop/tmp-ros2:jazzy -q \
        | xargs -r docker stop -t 2 >/dev/null 2>&1 || true
    tools/target_exec.sh --host "${TARGET_HOST}" \
        "pkill -INT -x component_conta 2>/dev/null || true; sleep 1; pkill -9 -x component_conta 2>/dev/null || true" >/dev/null 2>&1 || true
    echo "[play_bag_e2e] Cleanup complete."
}
trap cleanup EXIT INT TERM

# Resolve GUI environment when overlay or visualizer is requested
if [[ "${ENABLE_OVERLAY}" -eq 1 || "${ENABLE_VISUALIZE}" -eq 1 ]]; then
    export DISPLAY="${DISPLAY:-:0}"
    if [[ -z "${XAUTHORITY:-}" || ! -r "${XAUTHORITY}" ]]; then
        XAUTH_CANDIDATE="$(ls /run/user/"$(id -u)"/.mutter-Xwaylandauth.* 2>/dev/null | head -n 1 || true)"
        if [[ -n "${XAUTH_CANDIDATE}" ]]; then
            export XAUTHORITY="${XAUTH_CANDIDATE}"
        fi
    fi
fi

# Resolve host LAN IP reachable from target board when UDP visualizer is enabled
UDP_TARGET=""
if [[ "${ENABLE_VISUALIZE}" -eq 1 ]]; then
    TARGET_IP="$(ssh -G "${TARGET_HOST}" | awk '/^hostname / {print $2; exit}')"
    HOST_IP="$(ip route get "${TARGET_IP}" 2>/dev/null | awk '{for(i=1;i<=NF;i++) if($i=="src") {print $(i+1); exit}}')"
    if [[ -z "${HOST_IP}" ]]; then
        echo "Error: failed to determine host LAN IP toward ${TARGET_HOST} (${TARGET_IP})" >&2
        exit 1
    fi
    UDP_TARGET="${HOST_IP}:${UDP_PORT}"
    echo "[play_bag_e2e] Starting host 3D visualizer (UDP ${UDP_TARGET}, hand=${HAND_CONFIG})..."
    uv run teleop-visualize --port "${UDP_PORT}" --hand-config "${HAND_CONFIG}" &
    HOST_PIDS+=($!)
fi

if [[ "${ENABLE_OVERLAY}" -eq 1 ]]; then
    echo "[play_bag_e2e] Starting host 2D skeleton overlay viewer..."
    tools/host_ros2_run.sh --domain "${ROS_DOMAIN}" -- \
        python3 tools/internal/view_overlay.py &
    HOST_PIDS+=($!)
fi

UDP_ARG=""
if [[ -n "${UDP_TARGET}" ]]; then
    UDP_ARG="udp_target:=${UDP_TARGET}"
fi
ADAPTER_ARG=""
if [[ -n "${RETARGETING_ADAPTER}" ]]; then
    ADAPTER_ARG="retargeting_adapter:=${RETARGETING_ADAPTER}"
fi

# Start target teleop pipeline in external-input wait mode (enable_camera:=false)
echo "[play_bag_e2e] Starting target pipeline (rtmpose_hand_stereo, color_det=${USE_COLOR_DET}, adapter=${RETARGETING_ADAPTER:-default}, domain=${ROS_DOMAIN})..."
READY_FILE="/tmp/play_bag_e2e_${ROS_DOMAIN}.ready"
LOG_FILE="/tmp/play_bag_e2e_${ROS_DOMAIN}.log"
tools/target_exec.sh --host "${TARGET_HOST}" --cwd "${TARGET_WS}" "
rm -f '${READY_FILE}' '${LOG_FILE}'
source /opt/ros/jazzy/setup.bash && source colcon_ws/install/setup.bash
ROS_DOMAIN_ID=${ROS_DOMAIN} ros2 launch teleop_bringup teleop_live.launch.py \
  enable_camera:=false \
  use_color_detector:=${USE_COLOR_DET} \
  hand_config:=${HAND_CONFIG} \
  ${ADAPTER_ARG} \
  ${UDP_ARG} 2>&1 | tee '${LOG_FILE}'
" &
HOST_PIDS+=($!)

for _ in $(seq 1 40); do
    if tools/target_exec.sh --host "${TARGET_HOST}" \
        "grep -q 'HandRetargetingNode initialized' '${LOG_FILE}' 2>/dev/null" 2>/dev/null; then
        break
    fi
    sleep 0.5
done

# Select topic list matching detector configuration
TOPICS=()
if [[ "${USE_COLOR_DET}" == "true" ]]; then
    TOPICS=(
        /camera/camera/color/image_raw /camera/camera/color/camera_info
        /camera/camera/infra1/image_rect_raw /camera/camera/infra1/camera_info
        /camera/camera/infra2/image_rect_raw /camera/camera/infra2/camera_info
        /tf_static
    )
else
    TOPICS=(
        /camera/camera/infra1/image_rect_raw /camera/camera/infra1/camera_info
        /camera/camera/infra2/image_rect_raw /camera/camera/infra2/camera_info
        /tf_static
    )
fi

echo "[play_bag_e2e] Playing ${BAG_PATH} (${LOOP_FLAG:-once})..."
# Run in background + wait so bash dispatches SIGINT/SIGTERM traps immediately.
# shellcheck disable=SC2086
tools/host_ros2_run.sh --no-gpu --domain "${ROS_DOMAIN}" -- \
    ros2 bag play ${LOOP_FLAG} "${BAG_PATH}" --topics "${TOPICS[@]}" &
PLAY_PID=$!
HOST_PIDS+=("${PLAY_PID}")
wait "${PLAY_PID}" || true
