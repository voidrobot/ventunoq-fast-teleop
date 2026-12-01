# Helper Tools

Host-side command-line utilities for recording and replaying RealSense D455 ros2 bags, viewing the 2D skeleton overlay, measuring frame drops, and tuning manual IR exposure. Offloading visualization and diagnostics to the host avoids display rendering overhead on Arduino VENTUNO Q and keeps the target headless.

## Prerequisites

The `.sh` entrypoints run inside the `host ROS 2 Docker image` (`ventunoq-fast-teleop/tmp-ros2:jazzy`) so you do not need to install ROS 2 natively on the host just for bag playback, RViz2, or image viewing. Build the image once before use (`tune_ir_exposure.py` runs standalone without ROS 2 or Docker):

```bash
tools/host_ros2_build.sh
```

## Entrypoints

### Recording, Replay, and Diagnostics

| Script | Role | Key Options |
| :--- | :--- | :--- |
| `tune_ir_exposure.py` | Standalone D455 `manual IR exposure` and gain tuner (`pyrealsense2` on host, `ctypes` `librealsense2.so` on target) | `--profile`, `--max-exposure`, `--max-gain`, `--roi-ratio`, `--warmup`, `--verify-frames`, `--lib` |
| `record_bag.sh` | Record USB D455 Color + IR stereo `.mcap` ros2 bags | `--profile`, `--out`, `--ir-exposure`, `--ir-gain`, `--ir-auto-exposure`, `--preview-only`, `--duration`, `--domain` |
| `play_bag_e2e.sh` | End-to-end bag replay with target pipeline and optional 2D/3D viewers | `--bag`, `--no-color-detector`, `--overlay`, `--visualize`, `--once`, `--domain`, `--hand-config`, `--retargeting-adapter` |
| `view_overlay.sh` | View target `2D skeleton overlay` (`/teleop_debug/overlay/image/compressed`) | `--topic`, `--domain` |
| `check_drop.sh` | Measure ROS 2 image topic FPS and timestamp drops | `--domain`, `--fps`, `--duration`, `--topics` |

### Host ROS 2 Docker and Target SSH Helpers

| Script / Dir | Role |
| :--- | :--- |
| `docker/` | `Dockerfile` and `fastdds_shm_large.xml` for `ventunoq-fast-teleop/tmp-ros2:jazzy` |
| `host_ros2_build.sh` / `host_ros2_run.sh` / `host_ros2_clean.sh` | Build, run commands inside, and remove the `host ROS 2 Docker image` |
| `target_sync.sh` / `target_exec.sh` / `target_status.sh` | Non-interactive rsync deploy, remote SSH command execution, and target health check for `ventuno-q` |

## Internal Scripts (`tools/internal/`)

Invoked automatically inside Docker by the entrypoints above:

- `internal/record_bag.py`: ROS 2 launch file for D455 capture, `rqt_image_view`, and `ros2 bag record` (handles manual vs. auto IR exposure).
- `internal/d455_ir_grayscale.json`: D455 IR auto-exposure preset (applied only when `ir_auto_exposure=true`).
- `internal/view_overlay.py`: `CompressedImage` JPEG decoder and OpenCV display node.
- `internal/drop_probe.py`: Image topic FPS and frame-drop probe.

## Usage

```bash
# 1. Tune manual IR exposure and gain before recording (host) or live capture (target)
uv run --with pyrealsense2 tools/tune_ir_exposure.py --profile 848x480@30
python3 tools/tune_ir_exposure.py --profile 848x480@60  # on target

# 2. Record a D455 Color + IR stereo bag with locked manual IR exposure
tools/record_bag.sh \
  --profile 848x480@30 \
  --out dataset/rosbags/d455_848x480_30 \
  --ir-exposure 15000 --ir-gain 35

# 3. Run end-to-end bag replay with 2D skeleton overlay and SAPIEN 3D viewer
tools/play_bag_e2e.sh --bag d455_848x480_30 --overlay --visualize

# 4. Run a single headless regression pass with an explicit retargeting adapter
tools/play_bag_e2e.sh \
  --bag d455_848x480_30 --once --domain 50 \
  --retargeting-adapter dex_retargeting_one_euro

# 5. View the live 2D skeleton overlay stream alone
tools/view_overlay.sh
```

## Related Documentation

- Target ROS 2 build and live launch: [ros2/README.md](../ros2/README.md)
- Host `SAPIEN 3D viewer`: [visualize/README.md](../visualize/README.md)
