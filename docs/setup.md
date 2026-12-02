# Setup Guide

One-time `host` and `target` setup shared by the [Live Demo Guide](live-demo.md) and the [Rosbag Recording Guide](rosbag-recording.md).

- **Rosbag recording only**: Complete [Host Setup](#host-setup) (`Step 3` is optional if you do not run the `SAPIEN 3D viewer`).
- **Live demo or target E2E bag replay**: Complete both [Host Setup](#host-setup) and [Target Setup](#target-setup).

---

## Prerequisites

### Host (`x86_64`)
- **OS & Network**: Ubuntu Linux (`x86_64`) on the same LAN as the `target`
- **Tools**: Docker (no native ROS 2 required), `uv`, `rsync`, and key-based SSH configured with alias `ventuno-q` in `~/.ssh/config`:

```sshconfig
Host ventuno-q
  HostName <TARGET_IP>
  User arduino
  IdentityFile ~/.ssh/id_ed25519
```

> [!NOTE]
> **Assumed defaults**: The guides assume SSH alias `ventuno-q`, `target` user `arduino`, and `target` workspace path `/home/arduino/workspace/ventunoq-fast-teleop`. If your setup differs, override them as follows:
> - **Different SSH alias**: set `export VENTUNO_HOST=<your-alias>` before running `tools/target_sync.sh` (or pass `--host <your-alias>`), and use `ssh <your-alias>`.
> - **Different `target` user or path**: set `export VENTUNO_REMOTE_DIR=/home/<user>/workspace/ventunoq-fast-teleop` before running `tools/target_sync.sh` (or pass `--remote-dir <path>`), and pass `workspace_dir:=/home/<user>/workspace/ventunoq-fast-teleop` to `ros2 launch`.

### Target (`Arduino VENTUNO Q`)
- **Hardware**: Arduino VENTUNO Q with Intel RealSense D455 (or D435i) connected to USB 3.2
- **OS & Stack**: Ubuntu 24.04.5 LTS (`aarch64`), ROS 2 Jazzy, Qualcomm QIRP (`lib_mem_dmabuf`, `qrb_ros_transport_image_type`)

---

## Host Setup

### 1. Clone with Submodules (`Host`)

```bash
git clone --recursive https://github.com/voidrobot/ventunoq-fast-teleop.git
cd ventunoq-fast-teleop
```

### 2. Build the `host ROS 2 Docker image` (`Host`)

Required for `tools/record_bag.sh`, `tools/view_overlay.sh`, `tools/check_drop.sh`, and `tools/play_bag_e2e.sh`:

```bash
# Run on Host (from ventunoq-fast-teleop/)
tools/host_ros2_build.sh
```

### 3. Sync the `SAPIEN 3D viewer` Environment (`Host`)

Required for `uv run teleop-visualize` (skip if you only record ros2 bags):

```bash
# Run on Host (from ventunoq-fast-teleop/)
uv sync
```

---

## Target Setup

### 1. Prepare and Deploy Vision Models (`Host`)

Download the models, export static shapes, generate the default `W8A16 static QDQ quantization` model, and sync `models/` to the `target`. See [models/README.md](../models/README.md) for calibration dataset details.

```bash
# Run on Host (from ventunoq-fast-teleop/)
python3 models/download_rtmpose_hand.py
uv run --with onnx --with onnxsim python3 models/download_rtmpose_hand.py --make-static
uv run --with onnxruntime --with onnx --with numpy --with opencv-python-headless \
  python3 models/quantize_rtmpose_int8.py --dataset-dir <calibration_dataset_dir>
tools/target_sync.sh --path models
```

> [!NOTE]
> If you do not have a calibration dataset to generate `end2end_b2_w8a16.onnx`, skip `quantize_rtmpose_int8.py` and pass `precision:=fp16` to `ros2 launch`.

### 2. Sync and Build Target ROS 2 Workspace (`Host` → `Target`)

First, synchronize repository files from the `host` to `/home/arduino/workspace/ventunoq-fast-teleop` on the `target`:

```bash
# Run on Host (from ventunoq-fast-teleop/)
tools/target_sync.sh
```

Next, SSH into the `target` and build `librealsense`, `realsense-qcom-bolt`, and the `teleop_*` packages (`ONNX Runtime` and `QNN` libraries stage automatically during CMake configuration). See [ros2/README.md](../ros2/README.md) for incremental builds.

```bash
# Run on Target
ssh ventuno-q
cd ~/workspace/ventunoq-fast-teleop
source /opt/ros/jazzy/setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=8 colcon --log-base colcon_ws/log build \
  --base-paths sdk ros2/src ros2/extern \
  --build-base colcon_ws/build --install-base colcon_ws/install \
  --metas ros2/colcon.meta
```

---

## Next Steps

- Live camera teleoperation on `Arduino VENTUNO Q`: [Live Demo Guide](live-demo.md)
- Offline RealSense ros2 bag recording and replay: [Rosbag Recording Guide](rosbag-recording.md)
