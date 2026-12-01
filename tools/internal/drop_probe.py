#!/usr/bin/env python3
"""Lightweight ROS 2 image subscriber for measuring camera FPS and frame drops."""

from __future__ import annotations

import argparse
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image


DEFAULT_TOPICS = (
    "/camera/camera/color/image_raw",
    "/camera/camera/infra1/image_rect_raw",
    "/camera/camera/infra2/image_rect_raw",
)


class FrameDropProbe(Node):
    def __init__(self, topics: list[str], expected_fps: float) -> None:
        super().__init__("frame_drop_probe")
        self.expected_ms = 1000.0 / max(expected_fps, 1.0)
        self.stats: dict[str, dict] = {}
        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        for topic in topics:
            self.stats[topic] = {
                "n": 0,
                "drops": 0,
                "last_ts": None,
                "max_dt": 0.0,
                "t_first": None,
                "t_last": None,
                "w": 0,
                "h": 0,
            }
            self.create_subscription(
                Image,
                topic,
                lambda msg, t=topic: self._on_image(t, msg),
                qos,
            )

    def _on_image(self, topic: str, msg: Image) -> None:
        now = time.monotonic()
        s = self.stats[topic]
        ts_ms = msg.header.stamp.sec * 1000.0 + msg.header.stamp.nanosec * 1e-6
        if s["t_first"] is None:
            s["t_first"] = now
            s["w"] = msg.width
            s["h"] = msg.height
        s["t_last"] = now
        if s["last_ts"] is not None:
            dt = ts_ms - s["last_ts"]
            if dt > s["max_dt"]:
                s["max_dt"] = dt
            if dt > self.expected_ms * 1.5:
                s["drops"] += max(1, int(round(dt / self.expected_ms)) - 1)
        s["last_ts"] = ts_ms
        s["n"] += 1

    def print_report(self) -> int:
        total_drops = 0
        for topic, s in self.stats.items():
            span = (
                (s["t_last"] - s["t_first"])
                if (s["t_first"] and s["t_last"] and s["t_last"] > s["t_first"])
                else 0.0
            )
            hz = (s["n"] - 1) / span if span > 0.0 else 0.0
            total_drops += s["drops"]
            print(
                f"  {topic:38s} {s['w']:4d}x{s['h']:<4d} "
                f"n={s['n']:4d} hz={hz:5.2f} drops={s['drops']:3d} max_dt={s['max_dt']:6.1f}ms",
                flush=True,
            )
        return 0 if (total_drops == 0 and all(s["n"] > 0 for s in self.stats.values())) else 1


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Measure image topic FPS and timestamp drops.")
    parser.add_argument("--fps", type=float, default=30.0)
    parser.add_argument("--duration", type=float, default=6.0)
    parser.add_argument("--topics", nargs="+", default=list(DEFAULT_TOPICS))
    args, _ = parser.parse_known_args(argv)

    rclpy.init()
    node = FrameDropProbe(args.topics, args.fps)
    start = time.monotonic()
    try:
        while rclpy.ok() and (time.monotonic() - start) < args.duration:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    rc = node.print_report()
    node.destroy_node()
    rclpy.shutdown()
    return rc


if __name__ == "__main__":
    sys.exit(main())
