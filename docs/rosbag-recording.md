# Rosbag Recording Guide

Instructions to record synchronized Intel RealSense D455 (or D435i) `RGB` + `IR stereo` `.mcap` ros2 bags on an Ubuntu `x86_64` `host`, verify frame integrity, and optionally replay them against **Arduino VENTUNO Q**.

## Prerequisites

- **Recording only**: Complete [Host Setup](setup.md#host-setup) (`Step 1` and `Step 2`; `uv` is optional for `manual IR exposure` tuning).
- **Target E2E replay (Step 5)**: Complete the full [Setup Guide](setup.md) (`Host Setup` + `Target Setup`).

---

## Step 1: Connect the Camera to the Host

Connect the Intel RealSense camera directly to a **USB 3.0+** port on the `host` and verify detection (for example, D455 `8086:0b5c` or D435i `8086:0b3a`):

```bash
# Run on Host
lsusb | grep -i 8086
```

---

## Step 2: Tune `manual IR exposure` (Recommended)

Locking `manual IR exposure` and gain prevents dark or washed-out `IR stereo` frames under varying ambient light. Place your hand in the camera field of view and run the standalone tuner on the `host`:

```bash
# Run on Host (from ventunoq-fast-teleop/)
uv run --with pyrealsense2 tools/tune_ir_exposure.py --profile 848x480@30
```

Note the recommended `--ir-exposure` (microseconds) and `--ir-gain` values printed by the script.

---

## Step 3: Preview and Record the Bag

All commands below run on the `host` from `ventunoq-fast-teleop/` inside the `host ROS 2 Docker image`.

### Optional: Camera Preview Only

Check framing and lighting with `rqt_image_view` without writing a bag:

```bash
tools/record_bag.sh --profile 848x480@30 --preview-only
```

Press `Ctrl+C` to stop the preview.

### Record a Synchronized `.mcap` Bag

Run `tools/record_bag.sh` with the tuned `manual IR exposure` and gain (recording starts 2 seconds after camera initialization; press `Ctrl+C` to stop, or pass `--duration <sec>` for automatic stop):

```bash
tools/record_bag.sh \
  --profile 848x480@30 \
  --out dataset/rosbags/d455_848x480_30 \
  --ir-exposure 15000 \
  --ir-gain 35
```

- **Recorded topics (7)**:
  - `/camera/camera/color/image_raw`, `/camera/camera/color/camera_info`
  - `/camera/camera/infra1/image_rect_raw`, `/camera/camera/infra1/camera_info`
  - `/camera/camera/infra2/image_rect_raw`, `/camera/camera/infra2/camera_info`
  - `/tf_static`
- **IR exposure behavior**: Passing `--ir-exposure <us>` (> 0) disables IR auto-exposure and applies the manual exposure/gain. Omitting `--ir-exposure` leaves IR auto-exposure enabled with `tools/internal/d455_ir_grayscale.json`. The IR dot projector (`emitter_enabled`) is always disabled (`0`).
- **Output location**: Bags are stored under `dataset/rosbags/` (default name: `dataset/rosbags/d455_<profile>_<timestamp>`), which is excluded from Git and `tools/target_sync.sh`.

Run `tools/record_bag.sh --help` for all options (`--profile`, `--out`, `--duration`, `--domain`).

---

## Step 4: Verify Bag Integrity and Frame Drops

### Check Bag Metadata

Confirm that all 7 topics are present and message counts match the recording duration and FPS:

```bash
# Run on Host (from ventunoq-fast-teleop/)
tools/host_ros2_run.sh --no-gpu -- ros2 bag info dataset/rosbags/d455_848x480_30
```

### Optional: Measure Replay FPS and Timestamp Drops

Play the bag in one `host` terminal and probe topic FPS/drops in a second `host` terminal:

```bash
# Terminal 1 — Host
cd ventunoq-fast-teleop
tools/host_ros2_run.sh --no-gpu -- ros2 bag play -l dataset/rosbags/d455_848x480_30
```

```bash
# Terminal 2 — Host
cd ventunoq-fast-teleop
tools/check_drop.sh --fps 30
```

Press `Ctrl+C` in `Terminal 1` when finished.

---

## Step 5: Replay Against the Target Pipeline (Optional)

Requires the full [Setup Guide](setup.md). Run the one-stop end-to-end replay script from the `host` to stream the recorded bag over LAN to `Arduino VENTUNO Q` with both the `2D skeleton overlay` and `SAPIEN 3D viewer`:

```bash
# Run on Host (from ventunoq-fast-teleop/)
tools/play_bag_e2e.sh --bag d455_848x480_30 --overlay --visualize
```

For a single headless regression pass on an isolated `ROS_DOMAIN_ID`:

```bash
tools/play_bag_e2e.sh \
  --bag d455_848x480_30 --once --domain 50 \
  --hand-config schunk_svh_hand_right.yml \
  --retargeting-adapter dex_retargeting_one_euro
```

---

## Related Documentation

- Host and target one-time setup: [Setup Guide](setup.md)
- Live camera teleoperation: [Live Demo Guide](live-demo.md)
- Helper scripts reference: [tools/README.md](../tools/README.md)
