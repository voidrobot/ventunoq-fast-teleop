FROM ros:jazzy-ros-base

LABEL com.voidrobot.workspace="ventunoq-fast-teleop" \
      com.voidrobot.lifecycle="ephemeral" \
      com.voidrobot.purpose="host-ros2-bag-camera-and-rviz2"

ENV DEBIAN_FRONTEND=noninteractive \
    RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    ROS_DOMAIN_ID=0

RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-jazzy-rviz2 \
    ros-jazzy-rqt-image-view \
    ros-jazzy-compressed-image-transport \
    ros-jazzy-rmw-fastrtps-cpp \
    ros-jazzy-rosidl-default-generators \
    ros-jazzy-rosbag2-storage-mcap \
    ros-jazzy-rosbag2-compression-zstd \
    ros-jazzy-realsense2-camera \
    libopencv-dev \
    python3-rich \
    && rm -rf /var/lib/apt/lists/*

RUN printf '%s\n' \
    'source /opt/ros/jazzy/setup.bash' \
    'if [ -f /workspace/colcon_ws/install/setup.bash ]; then source /workspace/colcon_ws/install/setup.bash; fi' \
    'export PS1="(host-ros2) \w\$ "' \
    > /etc/host_ros2_bashrc

WORKDIR /workspace

ENTRYPOINT ["/ros_entrypoint.sh"]
CMD ["rviz2"]
