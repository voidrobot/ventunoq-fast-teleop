"""Mock UDP telemetry sender that simulates a target board for visualizer debugging."""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
import socket
import sys
import threading
import time
import xml.etree.ElementTree as ET

from teleop_visualize.assets import resolve_hand_assets

DEFAULT_HAND_CONFIG = "schunk_svh_hand_right.yml"
VALID_PATTERNS = ("wave", "grasp", "zero")


@dataclass(frozen=True)
class UrdfJointSpec:
    name: str
    lower: float
    upper: float
    mimic_joint: str | None = None
    mimic_multiplier: float = 1.0
    mimic_offset: float = 0.0


@dataclass(frozen=True)
class MockSenderConfig:
    host: str = "127.0.0.1"
    port: int = 9870
    hand_config: str = DEFAULT_HAND_CONFIG
    fps: float = 60.0
    pattern: str = "wave"
    freq_hz: float = 0.5
    duration_s: float = 0.0


def parse_urdf_active_joints(urdf_path: Path) -> list[UrdfJointSpec]:
    """Parse active non-fixed joints, limits, and mimic relations from a URDF XML file."""
    tree = ET.parse(urdf_path)
    root = tree.getroot()
    joints: list[UrdfJointSpec] = []

    for elem in root.findall("joint"):
        jtype = elem.attrib.get("type", "fixed")
        if jtype not in ("revolute", "prismatic", "continuous"):
            continue
        name = elem.attrib.get("name", "").strip()
        if not name:
            continue

        lower = -0.5
        upper = 0.5
        limit_elem = elem.find("limit")
        if limit_elem is not None:
            try:
                lower = float(limit_elem.attrib.get("lower", str(lower)))
                upper = float(limit_elem.attrib.get("upper", str(upper)))
            except ValueError:
                pass
        if upper < lower:
            lower, upper = upper, lower

        mimic_joint: str | None = None
        mimic_multiplier = 1.0
        mimic_offset = 0.0
        mimic_elem = elem.find("mimic")
        if mimic_elem is not None:
            mimic_joint = mimic_elem.attrib.get("joint")
            try:
                mimic_multiplier = float(mimic_elem.attrib.get("multiplier", "1.0"))
                mimic_offset = float(mimic_elem.attrib.get("offset", "0.0"))
            except ValueError:
                pass

        joints.append(
            UrdfJointSpec(
                name=name,
                lower=lower,
                upper=upper,
                mimic_joint=mimic_joint,
                mimic_multiplier=mimic_multiplier,
                mimic_offset=mimic_offset,
            )
        )
    return joints


def compute_mock_qpos(
    joints: list[UrdfJointSpec],
    elapsed_s: float,
    pattern: str = "wave",
    freq_hz: float = 0.5,
) -> list[float]:
    """Compute synthetic joint positions respecting URDF limits and mimic constraints."""
    values: dict[str, float] = {}
    independent_idx = 0

    for spec in joints:
        if spec.mimic_joint is not None:
            continue
        span = spec.upper - spec.lower
        if pattern == "zero" or span <= 1e-9:
            val = min(max(0.0, spec.lower), spec.upper)
        elif pattern == "grasp":
            phase = 0.5 * (1.0 - math.cos(2.0 * math.pi * freq_hz * elapsed_s))
            val = spec.lower + phase * span * 0.85
        else:
            # Smooth phase-shifted sine wave across independent joints
            phase = 0.5 * (
                1.0 + math.sin(2.0 * math.pi * freq_hz * elapsed_s + independent_idx * 0.45)
            )
            val = spec.lower + phase * span * 0.85
        values[spec.name] = val
        independent_idx += 1

    # Resolve mimic joints (iterative pass handles chained mimic dependencies)
    for _ in range(3):
        for spec in joints:
            if spec.mimic_joint is None or spec.name in values:
                continue
            if spec.mimic_joint in values:
                raw = values[spec.mimic_joint] * spec.mimic_multiplier + spec.mimic_offset
                values[spec.name] = min(max(raw, spec.lower), spec.upper)

    return [values.get(spec.name, min(max(0.0, spec.lower), spec.upper)) for spec in joints]


def run_mock_sender(
    cfg: MockSenderConfig,
    stop_event: threading.Event | None = None,
    quiet: bool = False,
) -> int:
    """Send synthetic UDP JSON telemetry packets matching the target board protocol."""
    assets = resolve_hand_assets(cfg.hand_config, prefer_glb=False)
    joints = parse_urdf_active_joints(assets.urdf_path)
    if not joints:
        raise RuntimeError(f"No active joints found in URDF: {assets.urdf_path}")

    joint_names = [j.name for j in joints]
    period_s = 1.0 / max(cfg.fps, 1.0)
    target_addr = (cfg.host, cfg.port)

    if not quiet:
        print(
            f"[mock_sender] Streaming '{cfg.hand_config}' ({len(joint_names)} DoF, "
            f"pattern={cfg.pattern}, {cfg.fps:.1f} FPS) -> udp://{cfg.host}:{cfg.port}",
            flush=True,
        )

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    start_t = time.monotonic()
    seq = 0
    try:
        while stop_event is None or not stop_event.is_set():
            now = time.monotonic()
            elapsed = now - start_t
            if cfg.duration_s > 0.0 and elapsed >= cfg.duration_s:
                break

            qpos = compute_mock_qpos(joints, elapsed, pattern=cfg.pattern, freq_hz=cfg.freq_hz)
            payload = {
                "seq": seq,
                "stamp_ns": time.time_ns(),
                "hand_config": cfg.hand_config,
                "vision_ms": 4.2,
                "retarget_ms": 0.05,
                "joint_names": joint_names,
                "qpos": [round(v, 5) for v in qpos],
            }
            sock.sendto(json.dumps(payload, separators=(",", ":")).encode("utf-8"), target_addr)
            seq += 1

            next_t = start_t + seq * period_s
            sleep_s = next_t - time.monotonic()
            if sleep_s > 0.0:
                if stop_event is not None:
                    stop_event.wait(sleep_s)
                else:
                    time.sleep(sleep_s)
    except KeyboardInterrupt:
        pass
    finally:
        sock.close()

    if not quiet:
        print(f"[mock_sender] Stopped after sending {seq} packets.", flush=True)
    return 0


class MockTelemetryThread:
    """Context manager running run_mock_sender in a background daemon thread."""

    def __init__(self, cfg: MockSenderConfig) -> None:
        self._cfg = cfg
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def __enter__(self) -> MockTelemetryThread:
        self._thread = threading.Thread(
            target=run_mock_sender,
            args=(self._cfg, self._stop, False),
            name="teleop-mock-sender",
            daemon=True,
        )
        self._thread.start()
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="teleop-visualize-mock",
        description="Simulate Arduino VENTUNO Q UDP telemetry for debugging teleop-visualize.",
    )
    parser.add_argument(
        "--host",
        default="127.0.0.1",
        help="Destination UDP host IP (default: 127.0.0.1).",
    )
    parser.add_argument(
        "--port",
        type=int,
        default=9870,
        help="Destination UDP port (default: 9870).",
    )
    parser.add_argument(
        "--hand-config",
        default=DEFAULT_HAND_CONFIG,
        help=f"Hand config YAML name to simulate (default: {DEFAULT_HAND_CONFIG}).",
    )
    parser.add_argument(
        "--fps",
        type=float,
        default=60.0,
        help="Telemetry transmit rate in Hz (default: 60.0).",
    )
    parser.add_argument(
        "--pattern",
        choices=VALID_PATTERNS,
        default="wave",
        help="Synthetic motion pattern: wave, grasp, or zero (default: wave).",
    )
    parser.add_argument(
        "--freq",
        type=float,
        default=0.5,
        help="Motion oscillation frequency in Hz (default: 0.5).",
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=0.0,
        help="Stop after N seconds if non-zero (0 = run until Ctrl-C).",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    cfg = MockSenderConfig(
        host=args.host,
        port=args.port,
        hand_config=args.hand_config,
        fps=args.fps,
        pattern=args.pattern,
        freq_hz=args.freq,
        duration_s=args.duration,
    )
    return run_mock_sender(cfg)


if __name__ == "__main__":
    sys.exit(main())
