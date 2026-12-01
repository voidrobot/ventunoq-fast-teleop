cmake_minimum_required(VERSION 3.16)
project(teleop_detection LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(BUILD_WITH_QIRP "Enable Qualcomm QIRP DMA-BUF Zero-Copy transport" ON)
set(ORT_STAGE_ROOT "" CACHE PATH "Optional site-packages dir containing onnxruntime/capi and onnxruntime_qnn")

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs calib3d)
find_package(OpenCV QUIET COMPONENTS freetype)
set(OPENCV_FREETYPE_LIBS)
if(TARGET opencv_freetype)
  list(APPEND OPENCV_FREETYPE_LIBS opencv_freetype)
endif()
find_package(Vulkan REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(teleop_interfaces REQUIRED)
find_package(tf2_ros REQUIRED)

# 1. Resolve onnxruntime C API headers (system path first, else build-dir extraction from NuGet)
set(GENERATED_INC_DIR "${CMAKE_BINARY_DIR}/_deps/include")
find_path(ORT_INCLUDE_DIR onnxruntime_c_api.h
  PATHS
    /usr/include/onnxruntime
    /opt/ros/$ENV{ROS_DISTRO}/include/onnxruntime
    "${GENERATED_INC_DIR}"
)
if(NOT ORT_INCLUDE_DIR OR NOT EXISTS "${ORT_INCLUDE_DIR}/onnxruntime_error_code.h")
  set(ORT_HDR_OUT "${GENERATED_INC_DIR}/onnxruntime_c_api.h")
  set(ORT_ERR_OUT "${GENERATED_INC_DIR}/onnxruntime_error_code.h")
  if(NOT EXISTS "${ORT_HDR_OUT}" OR NOT EXISTS "${ORT_ERR_OUT}")
    file(MAKE_DIRECTORY "${GENERATED_INC_DIR}")
    set(ORT_NUPKG "${CMAKE_BINARY_DIR}/_deps/ort_1.32.0.nupkg")
    file(DOWNLOAD
      "https://www.nuget.org/api/v2/package/Microsoft.ML.OnnxRuntime/1.32.0"
      "${ORT_NUPKG}"
      STATUS DL_ORT_STATUS
      TIMEOUT 120
      TLS_VERIFY ON
    )
    list(GET DL_ORT_STATUS 0 DL_ORT_CODE)
    if(NOT DL_ORT_CODE EQUAL 0)
      message(FATAL_ERROR "Failed to fetch ONNX Runtime 1.32.0 C API headers: ${DL_ORT_STATUS}")
    endif()
    execute_process(
      COMMAND python3 -c "import os,zipfile,sys; zf=zipfile.ZipFile(sys.argv[1]); out=sys.argv[2]; [open(os.path.join(out,os.path.basename(m)),'wb').write(zf.read(m)) for m in zf.namelist() if m.startswith('build/native/include/') and m.endswith('.h')]"
              "${ORT_NUPKG}" "${GENERATED_INC_DIR}"
      RESULT_VARIABLE EXTRACT_RC
    )
    file(REMOVE "${ORT_NUPKG}")
    if(NOT EXTRACT_RC EQUAL 0)
      message(FATAL_ERROR "Failed to extract ONNX Runtime C API headers")
    endif()
  endif()
  set(ORT_INCLUDE_DIR "${GENERATED_INC_DIR}" CACHE PATH "" FORCE)
endif()

set(QIRP_DEPS)
set(BOLT_DMA_LIBS)
if(BUILD_WITH_QIRP)
  find_package(lib_mem_dmabuf REQUIRED)
  find_package(qrb_ros_transport_image_type REQUIRED)
  find_package(realsense_qcom_bolt REQUIRED)
  list(APPEND QIRP_DEPS
    lib_mem_dmabuf
    qrb_ros_transport_image_type
  )
  list(APPEND BOLT_DMA_LIBS
    realsense_qcom_bolt::realsense_qcom_bolt_dma_image
  )
endif()

add_library(teleop_detection_components SHARED
  src/camera_calibration.cpp
  src/debug_overlay_publisher.cpp
  src/frame_input_adapter.cpp
  src/vk_preprocess_engine.cpp
  src/rtmpose_hand_stereo_backend.cpp
  src/hand_pose_node.cpp
)
target_compile_options(teleop_detection_components PRIVATE -Wall -Wextra -Wpedantic)

if(BUILD_WITH_QIRP)
  target_compile_definitions(teleop_detection_components PUBLIC BUILD_WITH_QIRP)
endif()
if(OPENCV_FREETYPE_LIBS)
  target_compile_definitions(teleop_detection_components PRIVATE HAVE_OPENCV_FREETYPE)
endif()

target_include_directories(teleop_detection_components
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  PRIVATE
    $<BUILD_INTERFACE:${ORT_INCLUDE_DIR}>
)

ament_target_dependencies(teleop_detection_components
  ament_index_cpp
  geometry_msgs
  ${QIRP_DEPS}
  rclcpp
  rclcpp_components
  sensor_msgs
  std_msgs
  teleop_interfaces
  tf2_ros
)

target_link_libraries(teleop_detection_components
  ${BOLT_DMA_LIBS}
  ${OpenCV_LIBS}
  ${OPENCV_FREETYPE_LIBS}
  Vulkan::Vulkan
  dl
)

set_target_properties(teleop_detection_components PROPERTIES
  INSTALL_RPATH "$ORIGIN:$ORIGIN/ort_qnn"
  BUILD_WITH_INSTALL_RPATH TRUE
)

rclcpp_components_register_node(teleop_detection_components
  PLUGIN "teleop_detection::HandPoseNode"
  EXECUTABLE hand_pose_node
)

install(TARGETS teleop_detection_components
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

# 2. Stage ORT + QNN runtime shared libraries into install/teleop_detection/lib/ort_qnn
# directly from pinned aarch64 PyPI wheels into build/_deps (zero .venv/uv dependency on target).
set(ORT_VERSION "1.32.0")
set(ORT_QNN_VERSION "2.8.0")
set(ORT_WHEEL_URL
  "https://files.pythonhosted.org/packages/4a/8f/1e43fb994513c7c7a9c6965272ef89d963c1bd4080993a6267bf913701d1/onnxruntime-1.32.0-cp312-cp312-manylinux_2_28_aarch64.whl"
)
set(ORT_QNN_WHEEL_URL
  "https://files.pythonhosted.org/packages/07/5f/a6cb6d2fe19fc70e0870e6034c8a172316858a2665296c6b73cc5be593f9/onnxruntime_qnn-2.8.0-cp312-cp312-manylinux_2_34_aarch64.whl"
)

if(ORT_STAGE_ROOT AND EXISTS "${ORT_STAGE_ROOT}/onnxruntime_qnn")
  file(GLOB _ORT_SO_FILES "${ORT_STAGE_ROOT}/onnxruntime/capi/libonnxruntime*.so*")
  file(GLOB _QNN_SO_FILES "${ORT_STAGE_ROOT}/onnxruntime_qnn/*.so*")
  install(FILES ${_ORT_SO_FILES} ${_QNN_SO_FILES}
    DESTINATION lib/ort_qnn
  )
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
  set(_ORT_QNN_CACHE_DIR "${CMAKE_BINARY_DIR}/_deps/ort_qnn_${ORT_VERSION}_${ORT_QNN_VERSION}")
  set(_ORT_QNN_STAMP "${_ORT_QNN_CACHE_DIR}/.extracted_ok")
  if(NOT EXISTS "${_ORT_QNN_STAMP}" OR
     NOT EXISTS "${_ORT_QNN_CACHE_DIR}/libonnxruntime.so.${ORT_VERSION}" OR
     NOT EXISTS "${_ORT_QNN_CACHE_DIR}/libQnnHtp.so")
    file(REMOVE_RECURSE "${_ORT_QNN_CACHE_DIR}")
    file(MAKE_DIRECTORY "${_ORT_QNN_CACHE_DIR}")
    set(_ORT_WHL "${CMAKE_BINARY_DIR}/_deps/onnxruntime-${ORT_VERSION}.whl")
    set(_QNN_WHL "${CMAKE_BINARY_DIR}/_deps/onnxruntime_qnn-${ORT_QNN_VERSION}.whl")
    message(STATUS "Fetching ONNX Runtime ${ORT_VERSION} + QNN ${ORT_QNN_VERSION} aarch64 runtime libraries...")
    file(DOWNLOAD "${ORT_WHEEL_URL}" "${_ORT_WHL}" STATUS _DL_ORT_ST TIMEOUT 120 TLS_VERIFY ON)
    list(GET _DL_ORT_ST 0 _DL_ORT_RC)
    if(NOT _DL_ORT_RC EQUAL 0)
      message(FATAL_ERROR "Failed to download onnxruntime ${ORT_VERSION} wheel: ${_DL_ORT_ST}")
    endif()
    file(DOWNLOAD "${ORT_QNN_WHEEL_URL}" "${_QNN_WHL}" STATUS _DL_QNN_ST TIMEOUT 120 TLS_VERIFY ON)
    list(GET _DL_QNN_ST 0 _DL_QNN_RC)
    if(NOT _DL_QNN_RC EQUAL 0)
      message(FATAL_ERROR "Failed to download onnxruntime-qnn ${ORT_QNN_VERSION} wheel: ${_DL_QNN_ST}")
    endif()
    execute_process(
      COMMAND python3 -c "import os,sys,zipfile
out=sys.argv[1]
for whl,prefix in [(sys.argv[2],'onnxruntime/capi/'),(sys.argv[3],'onnxruntime_qnn/')]:
    with zipfile.ZipFile(whl) as zf:
        for m in zf.namelist():
            if m.startswith(prefix) and '.so' in os.path.basename(m) and not m.endswith('/'):
                dst=os.path.join(out,os.path.basename(m))
                with open(dst,'wb') as f: f.write(zf.read(m))"
              "${_ORT_QNN_CACHE_DIR}" "${_ORT_WHL}" "${_QNN_WHL}"
      RESULT_VARIABLE _EXTRACT_QNN_RC
    )
    file(REMOVE "${_ORT_WHL}" "${_QNN_WHL}")
    if(NOT _EXTRACT_QNN_RC EQUAL 0)
      file(REMOVE_RECURSE "${_ORT_QNN_CACHE_DIR}")
      message(FATAL_ERROR "Failed to extract ORT/QNN shared libraries from wheels")
    endif()
    file(WRITE "${_ORT_QNN_STAMP}" "ok\n")
  endif()
  file(GLOB _STAGED_SO_FILES "${_ORT_QNN_CACHE_DIR}/*.so*")
  install(FILES ${_STAGED_SO_FILES}
    DESTINATION lib/ort_qnn
  )
endif()

# Ensure FastRPC libcdsprpc.so symlink exists inside lib/ort_qnn when BSP provides .so.1 only.
install(CODE "
  if(EXISTS \"/usr/lib/aarch64-linux-gnu/libcdsprpc.so.1\")
    set(_ORT_QNN_DIR \"\$ENV{DESTDIR}\${CMAKE_INSTALL_PREFIX}/lib/ort_qnn\")
    file(MAKE_DIRECTORY \"\${_ORT_QNN_DIR}\")
    set(_CDSPRPC_LINK \"\${_ORT_QNN_DIR}/libcdsprpc.so\")
    if(IS_SYMLINK \"\${_CDSPRPC_LINK}\" AND NOT EXISTS \"\${_CDSPRPC_LINK}\")
      file(REMOVE \"\${_CDSPRPC_LINK}\")
    endif()
    if(NOT EXISTS \"\${_CDSPRPC_LINK}\")
      file(CREATE_LINK \"/usr/lib/aarch64-linux-gnu/libcdsprpc.so.1\" \"\${_CDSPRPC_LINK}\" SYMBOLIC)
    endif()
  endif()
")

ament_export_include_directories(include)
ament_export_libraries(teleop_detection_components)
ament_export_dependencies(
  ament_index_cpp
  geometry_msgs
  rclcpp
  rclcpp_components
  sensor_msgs
  std_msgs
  teleop_interfaces
  tf2_ros
  ${QIRP_DEPS}
)
ament_package()
