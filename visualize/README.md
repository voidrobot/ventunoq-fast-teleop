# 3D Viewer 

Standalone `uv` package on the `x86_64` host for real-time 3D visualization of `joint targets` (`qpos`) streamed over UDP by `VisualizerOutputNode` (`teleop_output_adapter`) on Arduino VENTUNO Q, requiring no ROS 2 installation on the host. Running the `SAPIEN 3D viewer` on the host keeps Arduino VENTUNO Q headless and free of rendering overhead. The viewer design and bundled robot hand assets are adapted from [dex-retargeting](https://github.com/dexsuite/dex-retargeting) (`v0.5.0`, MIT License; see [assets/ORIGIN.md](assets/ORIGIN.md)).

## Bundled Assets (`visualize/assets/`)

- Contains URDF, mesh (GLB/STL/OBJ/DAE), and 28 YAML configurations for 7 robot hand families: `ability_hand`, `allegro_hand_v4`, `allegro_hand_v6`, `inspire_hand`, `leap_hand`, `schunk_hand`, and `shadow_hand`.
- Excluded from `target_sync.sh`. For upstream provenance and license details, see [assets/ORIGIN.md](assets/ORIGIN.md).

## Usage

### Live UDP Receiver

```bash
# Pre-load a robot hand at startup (recommended)
uv run teleop-visualize --port 9870 --hand-config schunk_svh_hand_right.yml

# Omit --hand-config to load the hand automatically from the first UDP packet
uv run teleop-visualize --port 9870

# List all bundled hand YAML configurations
uv run teleop-visualize --list-hands
```

For target-side UDP launch options (`output_adapters:=visualizer udp_target:=<host_ip>:9870`), see [ros2/README.md](../ros2/README.md).

### Local Mock Mode

Test viewer camera poses, lighting, and hand motion without a target:

```bash
# Built-in mock sender (streams synthetic UDP to 127.0.0.1:<port>)
uv run teleop-visualize --mock --hand-config schunk_svh_hand_right.yml --mock-pattern wave

# Standalone mock sender in a separate terminal (pattern: wave | grasp | zero)
uv run teleop-visualize-mock --port 9870 --hand-config schunk_svh_hand_right.yml --pattern grasp
```

### Headless Verification

```bash
uv run teleop-visualize \
  --port 9870 --headless --max-frames 30 --timeout 15 \
  --save-frame test_output/visualize_live_check.png
```

### Launching over SSH (Xwayland)

```bash
export DISPLAY=:0
export XAUTHORITY=$(ls /run/user/$(id -u)/.mutter-Xwaylandauth.* | head -n 1)
uv run teleop-visualize --port 9870 --hand-config schunk_svh_hand_right.yml
```

## CLI Options

- `teleop-visualize`: `--host` (`0.0.0.0`), `--port` (`9870`), `--hand-config`, `--headless`, `--show-ui`, `--max-frames` (`0`), `--timeout` (`0.0`), `--save-frame`, `--list-hands`, `--mock`, `--mock-pattern` (`wave`), `--mock-fps` (`60.0`)
- `teleop-visualize-mock`: `--host` (`127.0.0.1`), `--port` (`9870`), `--hand-config`, `--fps` (`60.0`), `--pattern` (`wave` | `grasp` | `zero`), `--freq` (`0.5`), `--duration` (`0.0`)

## Viewport Controls

### Mouse and Keyboard

| Input | Action |
| :--- | :--- |
| Right-drag | Rotate camera (free-look; orbits focused link after `F`) |
| Middle-drag | Pan camera |
| Scroll wheel | Zoom in / out |
| `W` / `A` / `S` / `D` | Move camera forward / left / back / right |
| `Shift` + mouse or `WASD` | Fine adjustment (`0.1x` speed) |
| Left-click | Select link or object |
| `F` | Focus camera on selected link |
| `Esc` | Clear selection |

### Control Panel (`--show-ui`)

SAPIEN built-in ImGui panels are hidden by default for a clean 3D viewport. Pass `--show-ui` to display them:

| Section | Item | Purpose |
| :--- | :--- | :--- |
| Movement Speed | `Move`, `Rotate`, `Scroll` | Adjust keyboard, rotation, and zoom sensitivity |
| Camera | `FOV Y`, `Orthographic`, `Ortho Scale` | Adjust field of view (`1°–179°`) and projection mode |
| Camera | `Copy Camera Settings` | Copy current `fovy` and `sapien.Pose(p, q)` to the clipboard |
| Display | `Resolution`, `Target` | Switch viewport resolution and render target (`Color`, `Normal`, `Depth`, `Segmentation`) |
| Selection | `Show Joint Axes`, `Show Coordinate Frame`, `Opacity` | Toggle joint/link axes and link opacity |
| Bottom | `Screenshot` | Save the viewport to `sapien_screenshot_<N>.png` |

### Saving a Default Camera Pose

1. Adjust the view in `--mock` mode using the mouse, `WASD`, and `Shift`.
2. Click `Control` -> `Camera` -> `Copy Camera Settings`.
3. Update `cam_pose` in [viewer.py](src/teleop_visualize/viewer.py) with the copied `sapien.Pose(p, q)`.
