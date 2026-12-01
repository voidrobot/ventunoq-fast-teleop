cmake_minimum_required(VERSION 3.16)
project(teleop_action LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(NLopt REQUIRED)
find_package(pinocchio REQUIRED)
find_package(urdfdom REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(teleop_interfaces REQUIRED)

# 1. Pure C++17 retargeting core (zero ROS 2 runtime dependencies)
add_library(teleop_retargeting_core SHARED
  src/dex_retargeting_solver.cpp
)

target_include_directories(teleop_retargeting_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(teleop_retargeting_core
  PUBLIC
    Eigen3::Eigen
  PRIVATE
    NLopt::nlopt
    pinocchio::pinocchio
    urdfdom::urdfdom_model
    yaml-cpp
)
target_compile_options(teleop_retargeting_core PRIVATE -Wall -Wextra -Wpedantic)

# 2. Standalone C++ A/B CLI executable (zero ROS 2 dependency)
add_executable(dex_retarget_ab_cli
  src/dex_retarget_ab_cli.cpp
)
target_link_libraries(dex_retarget_ab_cli PRIVATE
  teleop_retargeting_core
  yaml-cpp
)
target_compile_options(dex_retarget_ab_cli PRIVATE -Wall -Wextra -Wpedantic)

# 3. ROS 2 rclcpp_components action node
add_library(teleop_action_component SHARED
  src/hand_retargeting_node.cpp
  src/retargeting_factory.cpp
  src/algorithms/dex_retargeting_adapter.cpp
  src/algorithms/dex_retargeting_one_euro_adapter.cpp
  src/algorithms/null_retargeting_adapter.cpp
)
target_compile_options(teleop_action_component PRIVATE -Wall -Wextra -Wpedantic)

target_include_directories(teleop_action_component
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
)

target_link_libraries(teleop_action_component
  teleop_retargeting_core
)

ament_target_dependencies(teleop_action_component
  ament_index_cpp
  rclcpp
  rclcpp_components
  teleop_interfaces
)

rclcpp_components_register_node(teleop_action_component
  PLUGIN "teleop_action::HandRetargetingNode"
  EXECUTABLE hand_retargeting_node
)

install(TARGETS teleop_retargeting_core teleop_action_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS dex_retarget_ab_cli
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY assets/
  DESTINATION share/${PROJECT_NAME}/assets
)

install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

ament_export_include_directories(include)
ament_export_libraries(teleop_retargeting_core teleop_action_component)
ament_package()
