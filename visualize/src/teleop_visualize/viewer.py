"""Real-time SAPIEN 3D robot hand viewer driven by UDP telemetry."""

from __future__ import annotations

from contextlib import nullcontext
from dataclasses import dataclass
from pathlib import Path
import time

import numpy as np
from PIL import Image
import sapien
from sapien.asset import create_dome_envmap
from sapien.utils import Viewer
from sapien.utils.viewer.control_window import ControlWindow

from teleop_visualize.assets import build_joint_index_map, resolve_hand_assets
from teleop_visualize.mock_sender import DEFAULT_HAND_CONFIG, MockSenderConfig, MockTelemetryThread
from teleop_visualize.udp_receiver import TelemetryPacket, UdpTelemetryReceiver


@dataclass(frozen=True)
class _HandDisplayPreset:
    scale: float
    root_z: float


_HAND_DISPLAY_PRESETS: dict[str, _HandDisplayPreset] = {
    "ability": _HandDisplayPreset(scale=1.5, root_z=-0.15),
    "allegro_hand_v4": _HandDisplayPreset(scale=1.4, root_z=-0.05),
    "allegro_hand_v6": _HandDisplayPreset(scale=1.4, root_z=-0.13),
    "inspire": _HandDisplayPreset(scale=1.0, root_z=-0.15),
    "leap": _HandDisplayPreset(scale=1.4, root_z=-0.15),
    "svh": _HandDisplayPreset(scale=1.5, root_z=-0.13),
    "schunk": _HandDisplayPreset(scale=1.5, root_z=-0.13),
    "shadow": _HandDisplayPreset(scale=0.9, root_z=-0.20),
}
_DEFAULT_HAND_PRESET = _HandDisplayPreset(scale=1.0, root_z=-0.15)


def _lookup_hand_preset(urdf_stem: str) -> _HandDisplayPreset:
    lowered = urdf_stem.lower()
    for key, preset in _HAND_DISPLAY_PRESETS.items():
        if key in lowered:
            return preset
    return _DEFAULT_HAND_PRESET


@dataclass
class ViewerConfig:
    host: str = "0.0.0.0"
    port: int = 9870
    hand_config: str = ""
    headless: bool = False
    max_frames: int = 0
    timeout_s: float = 0.0
    save_frame: str = ""
    prefer_glb: bool = True
    show_ui: bool = False
    mock: bool = False
    mock_pattern: str = "wave"
    mock_fps: float = 60.0


def _add_checkerboard_ground(
    scene: sapien.Scene,
    altitude: float = -0.2,
    half_size: float = 50.0,
    cell_size: float = 0.10,
) -> sapien.Entity:
    """Add a subtle matte checkerboard ground plane with deterministic world-space UV tiling."""
    tex_size = 128
    half = tex_size // 2
    dark = np.array([26, 33, 46, 255], dtype=np.uint8)
    light = np.array([37, 46, 63, 255], dtype=np.uint8)
    tex_arr = np.empty((tex_size, tex_size, 4), dtype=np.uint8)
    tex_arr[:half, :half] = dark
    tex_arr[half:, half:] = dark
    tex_arr[:half, half:] = light
    tex_arr[half:, :half] = light

    texture = sapien.render.RenderTexture2D(
        tex_arr,
        "R8G8B8A8Unorm",
        mipmap_levels=8,
        filter_mode="linear",
        address_mode="repeat",
        srgb=True,
    )

    ground_mat = sapien.render.RenderMaterial()
    ground_mat.base_color = [1.0, 1.0, 1.0, 1.0]
    ground_mat.set_base_color_texture(texture)
    ground_mat.metallic = 0.0
    ground_mat.roughness = 0.9
    ground_mat.specular = 0.8

    uv_extent = half_size / (2.0 * cell_size)
    vertices = np.array(
        [
            [-half_size, -half_size, 0.0],
            [half_size, -half_size, 0.0],
            [half_size, half_size, 0.0],
            [-half_size, half_size, 0.0],
        ],
        dtype=np.float32,
    )
    triangles = np.array([[0, 1, 2], [0, 2, 3]], dtype=np.uint32)
    normals = np.array([[0.0, 0.0, 1.0]] * 4, dtype=np.float32)
    uvs = np.array(
        [
            [-uv_extent, -uv_extent],
            [uv_extent, -uv_extent],
            [uv_extent, uv_extent],
            [-uv_extent, uv_extent],
        ],
        dtype=np.float32,
    )

    render_comp = sapien.render.RenderBodyComponent()
    render_comp.attach(
        sapien.render.RenderShapeTriangleMesh(vertices, triangles, normals, uvs, ground_mat)
    )
    ground = sapien.Entity()
    ground.name = "checkerboard_ground"
    ground.add_component(render_comp)
    ground.set_pose(sapien.Pose(p=[0.0, 0.0, altitude]))
    scene.add_entity(ground)
    return ground


def _create_scene() -> sapien.Scene:
    sapien.render.set_viewer_shader_dir("default")
    sapien.render.set_camera_shader_dir("default")

    scene = sapien.Scene()
    scene.set_timestep(1.0 / 60.0)

    # Subtle matte checkerboard ground for depth perception
    _add_checkerboard_ground(scene, altitude=-0.2, half_size=50.0, cell_size=0.10)

    # Three-point lighting + brighter neutral dome environment map
    scene.add_directional_light(np.array([1.0, 1.0, -1.0]), np.array([3.6, 3.6, 3.6]))
    scene.add_point_light(np.array([2.0, 2.0, 2.0]), np.array([2.6, 2.6, 2.6]), shadow=False)
    scene.add_point_light(np.array([2.0, -2.0, 2.0]), np.array([2.6, 2.6, 2.6]), shadow=False)
    scene.set_environment_map(
        create_dome_envmap(sky_color=[0.35, 0.35, 0.38], ground_color=[0.28, 0.28, 0.30])
    )
    return scene


class _RobotHandRig:
    def __init__(self, scene: sapien.Scene, hand_config: str, prefer_glb: bool = True) -> None:
        self.hand_config = hand_config
        assets = resolve_hand_assets(hand_config, prefer_glb=prefer_glb)
        self.urdf_path = assets.urdf_path
        preset = _lookup_hand_preset(self.urdf_path.stem)
        loader = scene.create_urdf_loader()
        loader.fix_root_link = True
        loader.scale = preset.scale
        self.robot = loader.load(str(self.urdf_path))
        self.robot.set_root_pose(sapien.Pose(p=[0.0, 0.0, preset.root_z]))
        self.sapien_joint_names = [j.get_name() for j in self.robot.get_active_joints()]
        self.qpos = np.zeros(len(self.sapien_joint_names), dtype=np.float32)
        self._joint_map: list[tuple[int, int]] | None = None
        self._last_incoming_names: tuple[str, ...] = ()

    def apply_packet(self, pkt: TelemetryPacket) -> None:
        if pkt.joint_names != self._last_incoming_names:
            self._joint_map = build_joint_index_map(self.sapien_joint_names, pkt.joint_names)
            self._last_incoming_names = pkt.joint_names
        if not self._joint_map:
            return
        for inc_idx, sap_idx in self._joint_map:
            if inc_idx < len(pkt.qpos):
                self.qpos[sap_idx] = float(pkt.qpos[inc_idx])
        self.robot.set_qpos(self.qpos)


class _CameraOnlyControlWindow(ControlWindow):
    """Keep SAPIEN mouse/WASD camera controls while hiding all ImGui panels."""

    def get_ui_windows(self):
        return []


def _configure_viewer_scene(
    viewer: Viewer,
    scene: sapien.Scene,
    cam_pose: sapien.Pose,
) -> None:
    """Bind scene to interactive SAPIEN Viewer and restore control/camera settings."""
    viewer.set_scene(scene)
    viewer.control_window.show_origin_frame = False
    viewer.control_window.move_speed = 0.01
    viewer.control_window.toggle_camera_lines(False)
    viewer.set_camera_pose(cam_pose)


def run_viewer(cfg: ViewerConfig) -> int:
    """Run the real-time UDP-driven SAPIEN 3D robot hand viewer."""
    scene = _create_scene()
    rig: _RobotHandRig | None = None

    if cfg.hand_config:
        rig = _RobotHandRig(scene, cfg.hand_config, prefer_glb=cfg.prefer_glb)
        print(
            f"[visualize] Pre-loaded hand '{cfg.hand_config}' "
            f"(urdf={rig.urdf_path.name}, dof={len(rig.sapien_joint_names)})",
            flush=True,
        )

    cam_pose = sapien.Pose([0.50, 0.0, 0.0], [0.0, 0.0, 0.0, -1.0])
    viewer = None
    camera = None
    if cfg.headless:
        camera = scene.add_camera(
            name="headless_cam",
            width=600,
            height=600,
            fovy=1.0,
            near=0.1,
            far=10.0,
        )
        camera.set_local_pose(cam_pose)
    else:
        viewer = Viewer() if cfg.show_ui else Viewer(plugins=[_CameraOnlyControlWindow()])
        _configure_viewer_scene(viewer, scene, cam_pose)

    print(
        f"[visualize] Listening on UDP {cfg.host}:{cfg.port} "
        f"(mode={'headless' if cfg.headless else 'interactive'})...",
        flush=True,
    )

    rendered_frames = 0
    win_frames = 0
    win_vision_sum = 0.0
    win_retarget_sum = 0.0
    start_t = time.monotonic()
    last_log_t = start_t
    last_rgba: np.ndarray | None = None

    mock_ctx = (
        MockTelemetryThread(
            MockSenderConfig(
                host="127.0.0.1",
                port=cfg.port,
                hand_config=cfg.hand_config or DEFAULT_HAND_CONFIG,
                fps=cfg.mock_fps,
                pattern=cfg.mock_pattern,
            )
        )
        if cfg.mock
        else nullcontext()
    )

    with UdpTelemetryReceiver(host=cfg.host, port=cfg.port) as rx, mock_ctx:
        try:
            while True:
                if viewer is not None and viewer.closed:
                    break
                if cfg.timeout_s > 0.0 and (time.monotonic() - start_t) >= cfg.timeout_s:
                    print(
                        f"[visualize] Timeout reached ({cfg.timeout_s:.1f}s), "
                        f"frames={rendered_frames}",
                        flush=True,
                    )
                    break

                pkt = rx.drain_latest(wait_timeout_s=0.015)
                if pkt is not None:
                    if rig is None:
                        target_cfg = pkt.hand_config or "schunk_svh_hand_right.yml"
                        rig = _RobotHandRig(scene, target_cfg, prefer_glb=cfg.prefer_glb)
                        if viewer is not None:
                            cur_cam_pose = viewer.window.get_camera_pose()
                            _configure_viewer_scene(viewer, scene, cur_cam_pose)
                        print(
                            f"[visualize] Auto-loaded hand '{target_cfg}' "
                            f"(urdf={rig.urdf_path.name}, dof={len(rig.sapien_joint_names)})",
                            flush=True,
                        )
                    rig.apply_packet(pkt)
                    rendered_frames += 1
                    win_frames += 1
                    win_vision_sum += pkt.vision_ms
                    win_retarget_sum += pkt.retarget_ms

                scene.update_render()
                if viewer is not None:
                    viewer.render()
                elif camera is not None and pkt is not None:
                    camera.take_picture()
                    rgba = camera.get_picture("Color")
                    last_rgba = (np.clip(rgba, 0.0, 1.0) * 255.0).astype(np.uint8)

                now = time.monotonic()
                elapsed = now - last_log_t
                if elapsed >= 2.0 and win_frames > 0:
                    fps = win_frames / elapsed
                    avg_v = win_vision_sum / win_frames
                    avg_r = win_retarget_sum / win_frames
                    print(
                        f"[visualize] rx={rx.rx_total} rendered={rendered_frames} "
                        f"dropped_stale={rx.dropped_stale} ({fps:.1f} FPS, "
                        f"vision={avg_v:.2f} ms, retarget={avg_r:.2f} ms)",
                        flush=True,
                    )
                    last_log_t = now
                    win_frames = 0
                    win_vision_sum = 0.0
                    win_retarget_sum = 0.0

                if cfg.max_frames > 0 and rendered_frames >= cfg.max_frames:
                    break
        except KeyboardInterrupt:
            pass

    if cfg.save_frame and last_rgba is not None:
        out_path = Path(cfg.save_frame)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        Image.fromarray(last_rgba[:, :, :3]).save(out_path)
        print(f"[visualize] Saved rendered frame to {out_path}", flush=True)

    print(
        f"[visualize] Done: rendered_frames={rendered_frames}, "
        f"rx_total={rx.rx_total}, dropped_stale={rx.dropped_stale}, "
        f"parse_errors={rx.parse_errors}",
        flush=True,
    )
    return 0 if (cfg.max_frames == 0 or rendered_frames >= cfg.max_frames) else 1
