# Teleoperation Pipeline 

C++ ROS 2 Jazzy packages for the on-target hand teleoperation pipeline on Arduino VENTUNO Q (`aarch64`): stereo hand pose estimation, robot hand retargeting, and joint target output. All nodes run in a single intra-process `ROS 2 component container` using `QIRP DMA-BUF zero-copy` image transport.

## Packages 

- `teleop_interfaces`:
  - `HandPose3D.msg`: 21-keypoint 3D/2D hand pose and pipeline latency telemetry.
  - `HandJointTargets.msg`: Internal `joint targets` contract between `teleop_action` and `teleop_output_adapter`.
- `teleop_detection`:
  - `HandPoseNode`: Runs `RTMPoseHandStereoBackend` (RGB Stage 1 hand detector guide + IR stereo Stage 2 2D hand pose estimator) using `Vulkan compute` (`Adreno 623`) preprocessing and `Qualcomm Hexagon HTP` inference. Supports `QirpDmaInputAdapter` and `StandardInputAdapter`.
  - `DebugOverlayPublisher`: Asynchronous worker publishing a `2D skeleton overlay` JPEG stream on `/teleop_debug/overlay/image/compressed` only when a subscriber is active.
- `teleop_action`:
  - `HandRetargetingNode`: Subscribes to `hand_pose_3d`, delegates to a configured `retargeting adapter` via `retargeting_factory`, and publishes `hand_joint_targets` (`HandJointTargets`).
  - `DexRetargetingSolver`: C++17 native `dex-retargeting` core (`Pinocchio` + `NLopt` `LD_SLSQP` + `Eigen3`) supporting `Vector`/`DexPilot`, mimic joints, and 7 bundled robot hand URDF/YAML assets.
- `teleop_output_adapter`:
  - `VisualizerOutputNode`: Streams `joint targets` (`qpos`) over POSIX connected-UDP JSON to the host `SAPIEN 3D viewer`.
  - `RosJointOutputNode`: Publishes `joint targets` as standard ROS 2 topics (`joint_state` | `ros2_control_forward` | `ros2_control_trajectory`).
- `teleop_bringup`:
  - `teleop_live.launch.py`: Launches `component_container_mt` with optional live `realsense_qcom_bolt` capture and selectable `output_adapters`.

## Target Build

External dependencies (`sdk/librealsense` `v2.59.1` RSUSB build and `ros2/extern/realsense-qcom-bolt`) and project packages (`ros2/src/`) share a single `colcon` workspace isolated under `colcon_ws/{build,install,log}` via [colcon.meta](colcon.meta).

At runtime, `rs2_backend` (`auto` | `v4l2` | `rsusb`) selects between the system `apt` V4L2 `librealsense2` (`<= 848p` default) and the local RSUSB build (`1280p` automatic) via `LD_LIBRARY_PATH`.

> [!NOTE]
> On Arduino VENTUNO Q (`TI TUSB73x0` xHCI + Linux `uvcvideo`), the kernel driver's fixed `5 x 32 KB` URB pool drops frames on `1280x720` bulk streams (~58 URB resubmissions per `1.84 MB` frame). The user-space `RSUSB` (`libusb`) backend bypasses `uvcvideo` with per-frame bulk transfers to eliminate `1280p` drops while keeping `v4l2` as the default for `<= 848p`.

```bash
# 1. Initial full sync and build (librealsense2 RSUSB + realsense_qcom_bolt + teleop_*)
tools/target_sync.sh \
  --remote-dir /home/arduino/workspace/ventunoq-fast-teleop

tools/target_exec.sh \
  --cwd /home/arduino/workspace/ventunoq-fast-teleop '
source /opt/ros/jazzy/setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=8 colcon --log-base colcon_ws/log build \
  --base-paths sdk ros2/src ros2/extern \
  --build-base colcon_ws/build --install-base colcon_ws/install \
  --metas ros2/colcon.meta
'

# 2. Incremental sync and build (project packages only)
tools/target_sync.sh \
  --remote-dir /home/arduino/workspace/ventunoq-fast-teleop \
  --path ros2/src

tools/target_exec.sh \
  --cwd /home/arduino/workspace/ventunoq-fast-teleop '
source /opt/ros/jazzy/setup.bash
colcon --log-base colcon_ws/log build \
  --base-paths ros2/src \
  --build-base colcon_ws/build --install-base colcon_ws/install \
  --metas ros2/colcon.meta
'
```

## Launch

```bash
# Live RealSense D455 capture with default ROS joint output
tools/target_exec.sh \
  --cwd /home/arduino/workspace/ventunoq-fast-teleop '
source /opt/ros/jazzy/setup.bash && source colcon_ws/install/setup.bash
ros2 launch teleop_bringup teleop_live.launch.py enable_camera:=true
'

# Live capture streaming UDP joint targets to the host SAPIEN 3D viewer
tools/target_exec.sh \
  --cwd /home/arduino/workspace/ventunoq-fast-teleop '
source /opt/ros/jazzy/setup.bash && source colcon_ws/install/setup.bash
ros2 launch teleop_bringup teleop_live.launch.py \
  enable_camera:=true \
  hand_config:=allegro_hand_v4_right.yml \
  output_adapters:=visualizer udp_target:=<host_ip>:9870
'
```

### Key Launch Arguments (`teleop_live.launch.py`)

| Argument | Default | Description |
| :--- | :--- | :--- |
| `enable_camera` | `false` | Load `realsense_qcom_bolt` (`false` waits for external bag replay) |
| `precision` | `w8a16` | Stage 2 Hexagon HTP precision (`w8a16` \| `fp16`) |
| `preprocess_backend` | `vulkan` | Image preprocessing backend (`vulkan` \| `cpu`) |
| `use_color_detector` | `true` | Enable RGB Stage 1 hand detector guide |
| `input_transport` | `auto` | Input adapter (`auto` \| `qirp_dma` \| `standard`) |
| `rs2_backend` | `auto` | RealSense backend (`auto` \| `v4l2` \| `rsusb`) |
| `color_profile` / `infra_profile` | `848x480x60` | D455 Color and IR stereo stream profiles |
| `ir_auto_exposure` / `ir_exposure` / `ir_gain` | `false` / `8000` / `32` | Manual IR exposure (`us`) and gain settings |
| `enable_latency_stats` | `true` | Record detected-hand E2E latencies in fixed ring buffers and print a shutdown summary (`Mean`/`P50`/`P95`) |
| `retargeting_adapter` | `""` | Override `config/teleop_action.yaml` adapter (`dex_retargeting_one_euro` \| `dex_retargeting` \| `null`) |
| `hand_config` | `""` | Override `config/teleop_action.yaml` hand YAML (YAML default: `schunk_svh_hand_right.yml`) |
| `retargeting_params_file` | `""` | Custom ROS 2 parameter YAML for `hand_retargeting_node` |
| `output_adapters` | `ros_joint` | Comma-separated output nodes (`ros_joint`, `visualizer`) |
| `ros_output_type` | `joint_state` | `RosJointOutputNode` topic type (`joint_state` \| `ros2_control_forward` \| `ros2_control_trajectory`) |
| `udp_target` | `""` | Destination `<host_ip>:<port>` for `VisualizerOutputNode` |

## Retargeting Adapters

Adapter selection and tuning parameters live in `ros2/src/teleop_action/config/teleop_action.yaml`:

| Adapter | Behavior |
| :--- | :--- |
| `dex_retargeting_one_euro` (default) | `DexRetargetingSolver` with built-in LPF bypassed and a velocity-deadzone One-Euro filter on `joint targets` (`min_cutoff=1.0`, `beta=1.5`, `d_cutoff=2.5`, `velocity_deadzone=2.0`) |
| `dex_retargeting` | `DexRetargetingSolver` using the hand YAML's built-in fixed low-pass filter (`alpha`) |
| `null` | Zero-cost pass-through stub for latency benchmarking |

## ORT/QNN Staging

During `teleop_detection` CMake configuration, `ONNX Runtime 1.32.0` and `QNN 2.8.0` (`aarch64`) shared libraries are fetched into `colcon_ws/build/_deps/` and staged into `colcon_ws/install/teleop_detection/lib/ort_qnn/`. C API headers (`onnxruntime_c_api.h`, `onnxruntime_error_code.h`) are fetched automatically into `_deps/include/`. The target requires no Python `.venv` or `uv` environment.

## Related Documentation

- Vision model download and `W8A16` quantization: [models/README.md](../models/README.md)
- Host bag recording, replay, overlay viewer, and IR exposure tuning: [tools/README.md](../tools/README.md)
- Host `SAPIEN 3D viewer`: [visualize/README.md](../visualize/README.md)
