# Live Demo Guide

End-to-end instructions to set up and run live hand teleoperation on **Arduino VENTUNO Q** with an Intel RealSense D455 (or D435i) and real-time visualization on an Ubuntu `x86_64` `host`.

## Prerequisites

### Target (`Arduino VENTUNO Q`)
- **Hardware**: Arduino VENTUNO Q with Intel RealSense D455 connected to USB 3.2
- **OS & Stack**: Ubuntu 24.04.5 LTS (`aarch64`), ROS 2 Jazzy, Qualcomm QIRP (`lib_mem_dmabuf`, `qrb_ros_transport_image_type`)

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
> **Assumed defaults**: The commands below assume SSH alias `ventuno-q`, `target` user `arduino`, and `target` workspace path `/home/arduino/workspace/ventunoq-fast-teleop`. If your setup differs, override them as follows:
> - **Different SSH alias**: set `export VENTUNO_HOST=<your-alias>` before running `tools/target_sync.sh` (or pass `--host <your-alias>`), and use `ssh <your-alias>`.
> - **Different `target` user or path**: set `export VENTUNO_REMOTE_DIR=/home/<user>/workspace/ventunoq-fast-teleop` before running `tools/target_sync.sh` (or pass `--remote-dir <path>`), and pass `workspace_dir:=/home/<user>/workspace/ventunoq-fast-teleop` to `ros2 launch` in Step 4.

---

## One-Time Setup

### 1. Clone with Submodules (`Host`)

```bash
git clone --recursive https://github.com/voidrobot/ventunoq-fast-teleop.git
cd ventunoq-fast-teleop
```

### 2. Prepare and Deploy Vision Models (`Host`)

Download the models, export static shapes, generate the default `W8A16 static QDQ quantization` model, and sync `models/` to the `target`. See [models/README.md](../models/README.md) for calibration dataset details.

```bash
python3 models/download_rtmpose_hand.py
uv run --with onnx --with onnxsim python3 models/download_rtmpose_hand.py --make-static
uv run --with onnxruntime --with onnx --with numpy --with opencv-python-headless \
  python3 models/quantize_rtmpose_int8.py --dataset-dir <calibration_dataset_dir>
tools/target_sync.sh --path models
```

> [!NOTE]
> If you do not have a calibration dataset to generate `end2end_b2_w8a16.onnx`, skip the `quantize_rtmpose_int8.py` step and pass `precision:=fp16` to `ros2 launch` in Step 4.

### 3. Sync and Build Target ROS 2 Workspace (`Host` → `Target`)

First, synchronize the repository files from the `host` to `/home/arduino/workspace/ventunoq-fast-teleop` on the `target`:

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

### 4. Prepare Host Environment (`Host`)

Build the `host ROS 2 Docker image` once and sync the `SAPIEN 3D viewer` virtual environment:

```bash
# Run on Host (from ventunoq-fast-teleop/)
tools/host_ros2_build.sh
uv sync
```

---

## Running the Live Demo

Open three terminals: two on the `host` (from the `ventunoq-fast-teleop/` directory) and one SSH session on the `target`.

### Step 1: Verify Camera and Host LAN IP

On the `target`, confirm that the RealSense camera is detected on USB (for example, D455 `8086:0b5c` or D435i `8086:0b3a`):

```bash
# Run on Target
ssh ventuno-q
lsusb | grep -i 8086
```

*(Optional)* Tune `manual IR exposure` and gain for ambient lighting on the `target`:

```bash
# Run on Target
cd ~/workspace/ventunoq-fast-teleop
python3 tools/tune_ir_exposure.py --profile 848x480@60
```

On the `host`, find the LAN IP (`<HOST_IP>`) reachable from the `target` (replace `<TARGET_IP>` with your `target`'s IPv4 address):

```bash
# Run on Host
ip route get <TARGET_IP> | awk '{for(i=1;i<=NF;i++) if($i=="src") {print $(i+1); exit}}'
```

### Step 2: Start Host `SAPIEN 3D viewer` (`Terminal 1 — Host`)

```bash
cd ventunoq-fast-teleop
uv run teleop-visualize --port 9870
```

The viewer automatically loads the robot hand URDF matching the `target`'s `hand_config` when the first `joint targets` UDP packet arrives. Run `uv run teleop-visualize --list-hands` to list all bundled robot hands. See [visualize/README.md](../visualize/README.md) for viewport controls.

### Step 3: Start Host `2D skeleton overlay` Viewer (`Terminal 2 — Host, Optional`)

```bash
cd ventunoq-fast-teleop
tools/view_overlay.sh
```

Subscribes only to `/teleop_debug/overlay/image/compressed` (JPEG). If omitted, the `target` `2D skeleton overlay` worker stays idle at 0% CPU.

### Step 4: Launch Target Live Pipeline (`Terminal 3 — Target`)

Replace `<HOST_IP>` with the IP address from Step 1 (and optionally adjust `hand_config`, `ir_exposure`, or `ir_gain`):

```bash
ssh ventuno-q
cd ~/workspace/ventunoq-fast-teleop
source /opt/ros/jazzy/setup.bash
source colcon_ws/install/setup.bash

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
```

---

## Verifying Zero-Copy Execution

Confirm the following lines appear in `Terminal 3 — Target`:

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

Press `Ctrl+C` in each terminal. Running `ros2 launch` directly inside an interactive SSH session (`Terminal 3`) forwards `SIGINT` to the `ROS 2 component container` so the USB camera handle closes cleanly.

If the `target` `ROS 2 component container` remains active after an unexpected disconnect, stop it with `SIGINT` on the `target`:

```bash
# Run on Target
pkill -INT -x component_conta 2>/dev/null || true
```

---

## Offline Bag Replay

To test the pipeline on the `target` using a recorded D455 `.mcap` ros2 bag from the `host`, run:

```bash
# Run on Host (from ventunoq-fast-teleop/)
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
