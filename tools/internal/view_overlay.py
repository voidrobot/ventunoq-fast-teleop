#!/usr/bin/env python3
"""Lightweight host viewer for /teleop_debug/overlay/image/compressed (JPEG)."""

from __future__ import annotations

import argparse
import sys

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import CompressedImage


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="View target compressed 2D skeleton overlay")
    parser.add_argument(
        "--topic",
        default="/teleop_debug/overlay/image/compressed",
        help="CompressedImage topic to subscribe",
    )
    args, ros_args = parser.parse_known_args(argv)

    rclpy.init(args=ros_args)
    node = Node("teleop_overlay_viewer")
    win_name = f"VENTUNO Q Overlay ({args.topic})"
    cv2.namedWindow(win_name, cv2.WINDOW_NORMAL)

    def on_image(msg: CompressedImage) -> None:
        buf = np.frombuffer(msg.data, dtype=np.uint8)
        img = cv2.imdecode(buf, cv2.IMREAD_COLOR)
        if img is not None:
            cv2.imshow(win_name, img)
            cv2.waitKey(1)

    qos = QoSProfile(
        depth=2,
        reliability=QoSReliabilityPolicy.RELIABLE,
        durability=QoSDurabilityPolicy.VOLATILE,
    )
    node.create_subscription(CompressedImage, args.topic, on_image, qos)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
