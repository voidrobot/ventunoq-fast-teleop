"""CLI entrypoint for host-side real-time SAPIEN 3D robot hand visualizer."""

from __future__ import annotations

import argparse
import sys

from teleop_visualize.assets import list_available_configs
from teleop_visualize.mock_sender import VALID_PATTERNS
from teleop_visualize.viewer import ViewerConfig, run_viewer


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="teleop-visualize",
        description="Real-time ROS-free SAPIEN 3D robot hand viewer for ventunoq-fast-teleop UDP telemetry.",
    )
    parser.add_argument(
        "--host",
        default="0.0.0.0",
        help="Local IP address to bind UDP receiver (default: 0.0.0.0).",
    )
    parser.add_argument(
        "--port",
        type=int,
        default=9870,
        help="Local UDP port to receive telemetry packets (default: 9870).",
    )
    parser.add_argument(
        "--hand-config",
        default="",
        help="Optional hand config YAML to pre-load before the first UDP packet arrives.",
    )
    parser.add_argument(
        "--headless",
        action="store_true",
        help="Run offscreen SAPIEN rendering without opening a GUI window.",
    )
    parser.add_argument(
        "--show-ui",
        action="store_true",
        help="Show SAPIEN built-in ImGui panels (hidden by default for a clean 3D viewport).",
    )
    parser.add_argument(
        "--max-frames",
        type=int,
        default=0,
        help="Exit after rendering N UDP frames (0 = run until closed/interrupted).",
    )
    parser.add_argument(
        "--timeout",
        type=float,
        default=0.0,
        help="Exit after N seconds if non-zero (useful for automated checks).",
    )
    parser.add_argument(
        "--save-frame",
        default="",
        help="Optional PNG path to save the last rendered frame (with --headless).",
    )
    parser.add_argument(
        "--list-hands",
        action="store_true",
        help="List all bundled hand configuration YAML files and exit.",
    )
    parser.add_argument(
        "--mock",
        action="store_true",
        help="Debug mode: spawn internal mock_sender to stream synthetic UDP motion locally.",
    )
    parser.add_argument(
        "--mock-pattern",
        choices=VALID_PATTERNS,
        default="wave",
        help="Synthetic motion pattern for --mock mode (default: wave).",
    )
    parser.add_argument(
        "--mock-fps",
        type=float,
        default=60.0,
        help="UDP transmit rate in Hz for --mock mode (default: 60.0).",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)

    if args.list_hands:
        for name in list_available_configs():
            print(name)
        return 0

    cfg = ViewerConfig(
        host=args.host,
        port=args.port,
        hand_config=args.hand_config,
        headless=args.headless,
        show_ui=args.show_ui,
        max_frames=args.max_frames,
        timeout_s=args.timeout,
        save_frame=args.save_frame,
        mock=args.mock,
        mock_pattern=args.mock_pattern,
        mock_fps=args.mock_fps,
    )
    return run_viewer(cfg)


if __name__ == "__main__":
    sys.exit(main())
