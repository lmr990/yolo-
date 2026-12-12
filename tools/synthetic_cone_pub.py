#!/usr/bin/env python3
"""Publish a synthetic narrow corridor as /urinay/cone_map for backend tests."""

from __future__ import annotations

import rclpy
from driverless_msgs.msg import ConeWithId, ConeWithIdArray
from rclpy.node import Node
from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile,
                       QoSReliabilityPolicy)

QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=1,
    durability=QoSDurabilityPolicy.VOLATILE,
)


class Synth(Node):
    def __init__(self) -> None:
        super().__init__("synthetic_cone_pub")
        self.pub = self.create_publisher(ConeWithIdArray, "/urinay/cone_map", QOS)
        self.i = 0
        self.timer = self.create_timer(0.1, self.tick)

    def tick(self) -> None:
        msg = ConeWithIdArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "track"
        for x in (1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0):
            for side, y in (("blue", 0.45), ("yellow", -0.45)):
                cone = ConeWithId()
                cone.id = int(x * 10) + (0 if side == "blue" else 1)
                cone.position.x = float(x)
                cone.position.y = float(y)
                cone.position.z = 0.0
                msg.cones.append(cone)
        self.pub.publish(msg)
        self.i += 1


def main() -> None:
    rclpy.init(args=None)
    node = Synth()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
