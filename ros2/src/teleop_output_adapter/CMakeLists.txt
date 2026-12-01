cmake_minimum_required(VERSION 3.16)
project(teleop_output_adapter LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(teleop_interfaces REQUIRED)

add_library(teleop_output_adapter_components SHARED
  src/visualizer_output_node.cpp
  src/ros_joint_output_node.cpp
)
target_compile_options(teleop_output_adapter_components PRIVATE -Wall -Wextra -Wpedantic)

target_include_directories(teleop_output_adapter_components PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(teleop_output_adapter_components
  rclcpp
  rclcpp_components
  sensor_msgs
  std_msgs
  trajectory_msgs
  teleop_interfaces
)

rclcpp_components_register_node(teleop_output_adapter_components
  PLUGIN "teleop_output_adapter::VisualizerOutputNode"
  EXECUTABLE visualizer_output_node
)

rclcpp_components_register_node(teleop_output_adapter_components
  PLUGIN "teleop_output_adapter::RosJointOutputNode"
  EXECUTABLE ros_joint_output_node
)

install(TARGETS teleop_output_adapter_components
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

ament_export_include_directories(include)
ament_export_libraries(teleop_output_adapter_components)
ament_package()
