#!/usr/bin/env bash
# Remove the workspace-scoped ephemeral ROS 2 image and its unused build cache.

set -euo pipefail

IMAGE_NAME="${HOST_ROS2_IMAGE:-ventunoq-fast-teleop/tmp-ros2:jazzy}"

if docker image inspect "${IMAGE_NAME}" >/dev/null 2>&1; then
    docker rmi "${IMAGE_NAME}"
else
    echo "Image '${IMAGE_NAME}' is already absent."
fi

docker image prune -f
docker builder prune -f
docker images
