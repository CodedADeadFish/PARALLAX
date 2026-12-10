#!/usr/bin/env python3
import sys
from pathlib import Path

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


class MapSaver(Node):
    def __init__(self, output: Path):
        super().__init__("portable_map_saver")
        self.output = output
        self.saved = False
        qos = QoSProfile(depth=1)
        qos.reliability = ReliabilityPolicy.RELIABLE
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.subscription = self.create_subscription(OccupancyGrid, "/map", self.save, qos)

    def save(self, message: OccupancyGrid):
        if self.saved:
            return
        self.saved = True
        width, height = message.info.width, message.info.height
        pgm = self.output.with_suffix(".pgm")
        yaml = self.output.with_suffix(".yaml")
        pixels = bytearray()
        for value in message.data:
            pixels.append(205 if value < 0 else 0 if value >= 65 else 254 if value <= 25 else 128)
        with pgm.open("wb") as stream:
            stream.write(f"P5\n{width} {height}\n255\n".encode())
            for row in range(height - 1, -1, -1):
                start = row * width
                stream.write(pixels[start : start + width])
        origin = message.info.origin.position
        yaml.write_text(
            f"image: {pgm.name}\nresolution: {message.info.resolution}\n"
            f"origin: [{origin.x}, {origin.y}, 0.0]\nnegate: 0\n"
            "occupied_thresh: 0.65\nfree_thresh: 0.25\n",
            encoding="utf-8",
        )
        self.get_logger().info(f"Saved {pgm} and {yaml}")


def main():
    if len(sys.argv) != 2:
        raise SystemExit("usage: save_map.py /workspace/maps/name")
    rclpy.init()
    node = MapSaver(Path(sys.argv[1]))
    deadline = node.create_timer(0.1, lambda: None)
    end_time = node.get_clock().now().nanoseconds + 15_000_000_000
    while rclpy.ok() and not node.saved and node.get_clock().now().nanoseconds < end_time:
        rclpy.spin_once(node, timeout_sec=0.2)
    deadline.cancel()
    node.destroy_node()
    rclpy.shutdown()
    if not node.saved:
        raise SystemExit("timed out waiting for /map")


if __name__ == "__main__":
    main()
