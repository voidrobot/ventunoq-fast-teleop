# ventunoq-fast-teleop

**Low-latency, zero-copy vision-based robot hand teleoperation on Arduino VENTUNO Q**

[![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros&logoColor=white)](ros2/README.md)
[![Target](https://img.shields.io/badge/Target-Arduino%20VENTUNO%20Q%20(QCS8275)-00979D)](ros2/README.md)
[![Accelerators](https://img.shields.io/badge/Accelerators-Hexagon%20HTP%20%7C%20Adreno%20623%20Vulkan-3253DC)](models/README.md)
[![Camera](https://img.shields.io/badge/Camera-Intel%20RealSense%20D455-0071C5)](ros2/README.md)
<!-- SLOT: YouTube Demo Badge (uncomment once video is published)
[![Live Demo](https://img.shields.io/badge/YouTube-Live%20Demo-FF0000?logo=youtube&logoColor=white)](https://youtu.be/<VIDEO_ID>)
-->

`ventunoq-fast-teleop` demonstrates an end-to-end Qualcomm **QIRP DMA-BUF zero-copy** vision pipeline powered by [`realsense-qcom-bolt`](ros2/extern/realsense-qcom-bolt). It captures 3 synchronized Intel RealSense D455 streams (`RGB` + `IR stereo`) at 60 Hz inside a single `ROS 2 component container`, preprocesses frames directly via `Vulkan compute` on `Adreno 623`, runs `W8A16 static QDQ quantization` inference on `Qualcomm Hexagon HTP`, and solves robot hand retargeting at 30 Hz with **under 30 ms end-to-end latency from frame capture**—while keeping the target completely headless.

<!--
SLOT A — HERO DEMO MEDIA
Recommended asset: 10-15s loop GIF or clickable YouTube thumbnail showing:
  (1) Live hand motion in front of D455
  (2) Host SAPIEN 3D viewer moving in sync
Suggested path: docs/media/hero_demo.gif (or YouTube thumbnail link)

[![Watch the Live Demo](docs/media/hero_demo.gif)](https://youtu.be/<VIDEO_ID>)
-->

> [!NOTE]
> Live demo video (YouTube) and visual media assets are in preparation.

---

## Key Highlights

- **Zero-Copy Camera Transport**: Streams `RGB` and `IR stereo` frames via `QIRP DMA-BUF zero-copy` inside a single `ROS 2 component container`, eliminating CPU frame copies.
- **GPU-to-NPU Heterogeneous Inference**: Runs `Vulkan compute` preprocessing on `Adreno 623` directly over `QIRP DMA-BUF`, feeding `W8A16 static QDQ quantization` models on `Qualcomm Hexagon HTP`.
- **Sub-30 ms End-to-End Latency**: Delivers `joint targets` in under `30 ms` from camera frame capture through zero-copy transport and hardware-accelerated inference.

---

## Architecture

All target nodes run inside a single ROS 2 container, sharing frames and messages via zero-copy intra-process communication.

![System Architecture](asset/architecture.png)

---

## Performance

Measured on **Arduino VENTUNO Q (`QCS8275`)** with **Intel RealSense D435i** (`848×480 @ 60 Hz`, `30 Hz` inference, `W8A16`, `n=2,739` detected frames, `drops=0`):

| Stage | Processing (Mean / P95) | End-to-End (Mean / P95) | Description |
| :--- | :--- | :--- | :--- |
| Frame Transfer (`Xfer`) | — | `17.6 ms` / `19.7 ms` | Camera capture to `QIRP DMA-BUF zero-copy` receipt |
| Hand Pose (`Pose`) | `5.4 ms` / `8.0 ms` | `23.0 ms` / `25.6 ms` | GPU preprocessing + NPU inference + 3D triangulation |
| Retargeting (`Rtgt`) | `0.2 ms` / `0.4 ms` | `24.3 ms` / `27.5 ms` | 3D hand pose to robot `joint targets` |

> [!NOTE]
> End-to-end latency is anchored to the camera's hardware capture timestamp (`FRAME_TIMESTAMP`, synchronized to the host OS system clock via `librealsense2` `GLOBAL_TIME` with UVC metadata)—not the host arrival or callback time. Thus, `Xfer` includes full USB transfer and driver latency, and `Rtgt` end-to-end includes intra-process callback scheduling round-trip latency.

---

## Supported Robot Hands

Includes ready-to-use configurations (left and right) for 7 robot hands:

- `ability_hand`
- `allegro_hand_v4`
- `allegro_hand_v6`
- `inspire_hand`
- `leap_hand`
- `schunk_svh_hand` (default)
- `shadow_hand`

Outputs standard ROS 2 `joint targets` and optional UDP streaming for host 3D visualization.

<!--
SLOT C — 3D VIEWER SHOWCASE
Recommended asset: Capture of the host SAPIEN 3D viewer rendering a bundled robot hand
Suggested path: docs/media/3d_viewer_showcase.png

![SAPIEN 3D Viewer](docs/media/3d_viewer_showcase.png)
-->

---

## Getting Started & Documentation

### Guides

- [Setup Guide](docs/setup.md): One-time `host` and `target` prerequisites, model deployment, and workspace builds.
- [Live Demo Guide](docs/live-demo.md): Step-by-step live camera teleoperation on `Arduino VENTUNO Q`.
- [Rosbag Recording Guide](docs/rosbag-recording.md): Recording, verifying, and replaying synchronized RealSense `RGB` + `IR stereo` ros2 bags.

### Repository Modules

- [`models/`](models/README.md): Model download, static-shape export, and `W8A16 static QDQ quantization`.
- [`ros2/`](ros2/README.md): Target ROS 2 pipeline packages, build, and launch.
- [`tools/`](tools/README.md): `host ROS 2 Docker image` helpers, bag recording/replay, and `manual IR exposure` tuning.
- [`visualize/`](visualize/README.md): Standalone host 3D robot hand viewer.

---

## Acknowledgments

- [realsense-qcom-bolt](https://github.com/voidrobot/realsense-qcom-bolt): QIRP DMA-BUF zero-copy ROS 2 camera wrapper.
- [librealsense](https://github.com/realsenseai/librealsense): Intel RealSense SDK.
- [OpenMMLab MMPose](https://github.com/open-mmlab/mmpose): Hand detection and 2D pose estimation models.
- [dex-retargeting](https://github.com/dexsuite/dex-retargeting): Robot hand retargeting, 3D viewer design, and robot hand assets (MIT License).
