#!/usr/bin/env bash
# Run ROS 2 CLI, ros2 bag record/play, local RealSense camera, RViz2, or an interactive shell
# on the host PC via the workspace-scoped ephemeral Docker image with /workspace bind-mounted (rw).

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
IMAGE_NAME="${HOST_ROS2_IMAGE:-ventunoq-fast-teleop/tmp-ros2:jazzy}"

MODE="rviz"
RVIZ_CONFIG=""
ROS_DOMAIN="${ROS_DOMAIN_ID:-0}"
USE_GPU=1
USE_USB=0
RUN_TIMEOUT=""
CMD_ARGS=()

usage() {
    cat <<'EOF'
Usage:
  host_ros2_run.sh [--config <rviz_path>] [--domain <id>] [--no-gpu] [--usb] [--timeout <sec>]
  host_ros2_run.sh --check-topics [--domain <id>]
  host_ros2_run.sh --shell [--domain <id>] [--no-gpu] [--usb]
  host_ros2_run.sh [--domain <id>] [--no-gpu] [--usb] -- <command...>
EOF
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --config)
            RVIZ_CONFIG="$2"
            shift 2
            ;;
        --domain)
            ROS_DOMAIN="$2"
            shift 2
            ;;
        --check-topics)
            MODE="check_topics"
            shift
            ;;
        --shell)
            MODE="shell"
            shift
            ;;
        --no-gpu)
            USE_GPU=0
            shift
            ;;
        --usb)
            USE_USB=1
            shift
            ;;
        --timeout)
            RUN_TIMEOUT="$2"
            shift 2
            ;;
        --)
            MODE="exec"
            shift
            CMD_ARGS=("$@")
            break
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            echo "Unknown option: $1" >&2
            usage >&2
            exit 1
            ;;
    esac
done

if [[ "${MODE}" == "exec" && ${#CMD_ARGS[@]} -eq 0 ]]; then
    echo "Error: Missing command after '--'." >&2
    usage >&2
    exit 1
fi

if ! docker image inspect "${IMAGE_NAME}" >/dev/null 2>&1; then
    echo "Error: Image '${IMAGE_NAME}' not found. Run host_ros2_build.sh first." >&2
    exit 1
fi

# Resolve GUI environment from current shell or active user systemd session
if [[ -z "${DISPLAY:-}" ]] && command -v systemctl >/dev/null 2>&1; then
    while IFS='=' read -r k v; do
        case "$k" in
            DISPLAY) DISPLAY="$v" ;;
            XAUTHORITY) XAUTHORITY="${XAUTHORITY:-$v}" ;;
        esac
    done < <(systemctl --user show-environment 2>/dev/null | grep -E '^(DISPLAY|XAUTHORITY)=' || true)
fi

mkdir -p "${HOME}/.config/ros.org"

DOCKER_ARGS=(
    --rm
    --net=host
    --ipc=host
    -e "HOME=/tmp"
    -e "XDG_RUNTIME_DIR=/tmp"
    -e "RMW_IMPLEMENTATION=rmw_fastrtps_cpp"
    -e "FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/tools/docker/fastdds_shm_large.xml"
    -e "FASTDDS_DEFAULT_PROFILES_FILE=/workspace/tools/docker/fastdds_shm_large.xml"
    -e "ROS_DOMAIN_ID=${ROS_DOMAIN}"
    -v "${HOME}/.config/ros.org:/tmp/.config/ros.org:rw"
    -v "${WORKSPACE_ROOT}:/workspace:rw"
    -w "/workspace"
)

if [[ "${USE_USB}" -eq 1 ]]; then
    DOCKER_ARGS+=(
        --privileged
        -e "PYTHONDONTWRITEBYTECODE=1"
        -v "/dev/bus/usb:/dev/bus/usb"
    )
else
    DOCKER_ARGS+=(-u "$(id -u):$(id -g)")
fi

if [[ -t 0 && -t 1 ]]; then
    DOCKER_ARGS+=(-it)
elif [[ "${MODE}" == "shell" ]]; then
    DOCKER_ARGS+=(-i)
fi

if [[ "${MODE}" == "check_topics" ]]; then
    docker run "${DOCKER_ARGS[@]}" "${IMAGE_NAME}" \
        bash -c 'source /etc/host_ros2_bashrc && ros2 topic list -v'
    exit 0
fi

# Attach X11/XWayland + NVIDIA PRIME offload whenever DISPLAY is available
if [[ -n "${DISPLAY:-}" ]]; then
    if command -v xhost >/dev/null 2>&1; then
        DISPLAY="${DISPLAY}" XAUTHORITY="${XAUTHORITY:-}" xhost +local:docker >/dev/null 2>&1 || true
    fi
    DOCKER_ARGS+=(
        -e "DISPLAY=${DISPLAY}"
        -e "QT_X11_NO_MITSHM=1"
        -v "/tmp/.X11-unix:/tmp/.X11-unix:rw"
    )
    if [[ -n "${XAUTHORITY:-}" && -r "${XAUTHORITY}" ]]; then
        DOCKER_ARGS+=(
            -e "XAUTHORITY=/tmp/.Xauth"
            -v "${XAUTHORITY}:/tmp/.Xauth:ro"
        )
    fi
    if [[ "${USE_GPU}" -eq 1 ]]; then
        DOCKER_ARGS+=(
            --gpus all
            -e "NVIDIA_VISIBLE_DEVICES=all"
            -e "NVIDIA_DRIVER_CAPABILITIES=all"
            -e "__NV_PRIME_RENDER_OFFLOAD=1"
            -e "__GLX_VENDOR_LIBRARY_NAME=nvidia"
        )
    fi
elif [[ "${MODE}" == "rviz" ]]; then
    echo "Error: DISPLAY is not set and could not be detected from systemd user session." >&2
    exit 1
fi

if [[ "${MODE}" == "shell" ]]; then
    exec docker run "${DOCKER_ARGS[@]}" "${IMAGE_NAME}" bash --rcfile /etc/host_ros2_bashrc -i
fi

if [[ "${MODE}" == "exec" ]]; then
    exec docker run "${DOCKER_ARGS[@]}" "${IMAGE_NAME}" \
        bash -c 'source /etc/host_ros2_bashrc && exec "$@"' _ "${CMD_ARGS[@]}"
fi

# Default mode: launch RViz2
RVIZ_CMD="source /etc/host_ros2_bashrc && "
if [[ -n "${RUN_TIMEOUT}" ]]; then
    RVIZ_CMD+="timeout -k 2 ${RUN_TIMEOUT} "
fi
RVIZ_CMD+="rviz2"

if [[ -n "${RVIZ_CONFIG}" ]]; then
    if [[ "${RVIZ_CONFIG}" = /* ]]; then
        if [[ "${RVIZ_CONFIG}" == "${WORKSPACE_ROOT}/"* ]]; then
            CONTAINER_CFG="/workspace/${RVIZ_CONFIG#"${WORKSPACE_ROOT}/"}"
        else
            DOCKER_ARGS+=(-v "${RVIZ_CONFIG}:/tmp/custom.rviz:ro")
            CONTAINER_CFG="/tmp/custom.rviz"
        fi
    else
        if [[ ! -f "${WORKSPACE_ROOT}/${RVIZ_CONFIG}" ]]; then
            echo "Error: RViz config not found: ${WORKSPACE_ROOT}/${RVIZ_CONFIG}" >&2
            exit 1
        fi
        CONTAINER_CFG="/workspace/${RVIZ_CONFIG}"
    fi
    RVIZ_CMD+=" -d '${CONTAINER_CFG}'"
fi

exec docker run "${DOCKER_ARGS[@]}" "${IMAGE_NAME}" bash -c "${RVIZ_CMD}"
