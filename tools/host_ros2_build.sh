#!/usr/bin/env bash
# Build the workspace-scoped ephemeral ROS 2 Jazzy Docker image on the host PC.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DOCKER_DIR="$(cd "${SCRIPT_DIR}/docker" && pwd)"
IMAGE_NAME="${HOST_ROS2_IMAGE:-ventunoq-fast-teleop/tmp-ros2:jazzy}"

if ! command -v docker >/dev/null 2>&1; then
    echo "Error: docker is not installed on the host." >&2
    exit 1
fi

echo "Building ephemeral host ROS 2 image: ${IMAGE_NAME}"
docker build -t "${IMAGE_NAME}" -f "${DOCKER_DIR}/Dockerfile" "${DOCKER_DIR}"
docker images "${IMAGE_NAME}"
