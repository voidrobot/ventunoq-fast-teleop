# Live Demo Guide

End-to-end instructions to set up and run live hand teleoperation on **Arduino VENTUNO Q** with an Intel RealSense D455 and real-time visualization on an Ubuntu `x86_64` `host`.

## Prerequisites

### Target (`Arduino VENTUNO Q`)
- **Hardware**: Arduino VENTUNO Q with Intel RealSense D455 connected to USB 3.2
- **OS & Stack**: Ubuntu 24.04.5 LTS (`aarch64`), ROS 2 Jazzy, Qualcomm QIRP (`lib_mem_dmabuf`, `qrb_ros_transport_image_type`)

### Host (`x86_64`)
- **OS & Network**: Ubuntu Linux (`x86_64`) on the same LAN as the target
- **Tools**: Docker (no native ROS 2 required), `uv`, and key-based SSH configured with alias `ventuno-q` in `~/.ssh/config`

---

## One-Time Setup

Run all commands below from the repository root on the host.

### 1. Clone with Submodules

```bash
git clone --recursive <repository-url>
cd ventunoq-fast-teleop
```

### 2. Prepare and Deploy Vision Models

Download the models, export static shapes, generate the default `W8A16 static QDQ quantization` model, and sync `models/` to the target. See [models/README.md](../models/README.md) for calibration dataset details.

```bash
python3 models/download_rtmpose_hand.py
uv run --with onnx --with onnxsim python3 models/download_rtmpose_hand.py --make-static
uv run --with onnxruntime --with onnx --with numpy --with opencv-python-headless \
  python3 models/quantize_rtmpose_int8.py --dataset-dir <calibration_dataset_dir>
tools/target_sync.sh --path models
```

### 3. Sync and Build Target ROS 2 Workspace

Synchronize sources to `/home/arduino/workspace/ventunoq-fast-teleop` and build `librealsense`, `realsense-qcom-bolt`, and the `teleop_*` packages on the target (`ONNX Runtime` and `QNN` libraries stage automatically during CMake configuration). See [ros2/README.md](../ros2/README.md) for incremental builds.

```bash
tools/target_sync.sh
tools/target_exec.sh --cwd /home/arduino/workspace/ventunoq-fast-teleop '
source /opt/ros/jazzy/setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=8 colcon --log-base colcon_ws/log build \
  --base-paths sdk ros2/src ros2/extern \
  --build-base colcon_ws/build --install-base colcon_ws/install \
  --metas ros2/colcon.meta
'
```

### 4. Prepare Host Environment

Build the `host ROS 2 Docker image` once and sync the `SAPIEN 3D viewer` virtual environment:

```bash
tools/host_ros2_build.sh
uv sync
```

---

## Running the Live Demo

### Step 1: Verify Camera and Host LAN IP

Confirm that the target detects the D455 (`8086:0b5c`) and find the host LAN IP (`<HOST_IP>`) reachable from the target:

```bash
tools/target_exec.sh "lsusb | grep -i 8086"

TARGET_IP="$(ssh -G ventuno-q | awk '/^hostname / {print $2; exit}')"
ip route get "${TARGET_IP}" | awk '{for(i=1;i<=NF;i++) if($i=="src") {print $(i+1); exit}}'
```

*(Optional)* Tune `manual IR exposure` and gain for ambient lighting on the target:

```bash
tools/target_exec.sh --cwd /home/arduino/workspace/ventunoq-fast-teleop \
  "python3 tools/tune_ir_exposure.py --profile 848x480@60"
```

### Step 2: Start Host `SAPIEN 3D viewer` (Terminal 1)

```bash
uv run teleop-visualize --port 9870
```

The viewer automatically loads the robot hand URDF matching the target's `hand_config` when the first `joint targets` UDP packet arrives. Use `uv run teleop-visualize --list-hands` to list bundled hands. See [visualize/README.md](../visualize/README.md) for viewport controls.

### Step 3: Start Host `2D skeleton overlay` Viewer (Terminal 2, Optional)

```bash
tools/view_overlay.sh
```

Subscribes only to `/teleop_debug/overlay/image/compressed` (JPEG). If omitted, the target `2D skeleton overlay` worker stays idle at 0% CPU.

### Step 4: Launch Target Live Pipeline (Terminal 3)

Replace `<HOST_IP>` with the IP from Step 1:

```bash
tools/target_exec.sh --cwd /home/arduino/workspace/ventunoq-fast-teleop "
source /opt/ros/jazzy/setup.bash && source colcon_ws/install/setup.bash
ros2 launch teleop_bringup teleop_live.launch.py \
  enable_camera:=true \
  use_color_detector:=true \
  color_profile:=848x480x60 \
  infra_profile:=848x480x60 \
  ir_emitter_enabled:=0 \
  ir_auto_exposure:=false \
  ir_exposure:=8000 \
  ir_gain:=32 \
  frame_stride:=auto \
  hand_config:=schunk_svh_hand_right.yml \
  output_adapters:=ros_joint,visualizer \
  udp_target:=<HOST_IP>:9870
"
```

---

## Verifying Zero-Copy Execution

Confirm the following lines appear in the target launch output:

```text
[hand_pose_node]: HandPoseNode initialized (backend=rtmpose_hand_stereo_npu, ..., transport=qirp, stride=2, ...)
[hand_pose_node]: Stereo calibration ready (baseline=0.0951m, ...)
[hand_pose_node]: ColorGuideCalibration ready (camera_color_optical_frame -> left tx=0.0590m, -> right tx=-0.0361m)
[hand_pose_node]: First stereo+color pair bound (dmabuf_fd: L=111, R=112, C=123)
[hand_pose_node]: [profile:rtmpose_hand_stereo_npu] n=240 pre=1.64ms h2d=0.00ms npu=4.20ms post=0.10ms total=6.05ms vk_pose=60/60 drops=0
```

- Positive `dmabuf_fd` values for `L`, `R`, and `C` confirm all three streams bind via `QIRP DMA-BUF zero-copy`.
- `h2d=0.00ms`, `vk_pose=60/60`, and `drops=0` during hand tracking confirm `Vulkan compute` (`Adreno 623`) preprocessing and `Qualcomm Hexagon HTP` inference run without frame drops.

---

## Stopping Cleanly

Press `Ctrl+C` in each terminal. If the target `ROS 2 component container` remains active, send `SIGINT` first so the USB camera handle closes cleanly:

```bash
tools/target_exec.sh "pkill -INT -x component_conta 2>/dev/null || true"
```

---

## Offline Bag Replay

To test the pipeline on the target using a recorded D455 `.mcap` ros2 bag from the host, run:

```bash
tools/play_bag_e2e.sh --bag d455_848x480_30 --overlay --visualize
```

See [tools/README.md](../tools/README.md) for bag recording and headless regression options.

---

## Related Documentation

- Overview and architecture: [README.md](../README.md)
- Vision models and `W8A16 static QDQ quantization`: [models/README.md](../models/README.md)
- Target ROS 2 packages and launch arguments: [ros2/README.md](../ros2/README.md)
- `host ROS 2 Docker image` helpers and bag tools: [tools/README.md](../tools/README.md)
- Host `SAPIEN 3D viewer`: [visualize/README.md](../visualize/README.md)
