#!/usr/bin/env python3
"""Republish a growing SLAM map in fixed bounds for the Nav2 static layer."""

from copy import deepcopy
import math

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy


def fit_map_to_bounds(source: OccupancyGrid, size_m: float = 6.0) -> OccupancyGrid:
    """Center-crop/pad a map without changing its metric coordinates."""
    result = OccupancyGrid()
    result.header = deepcopy(source.header)
    result.header.frame_id = "map"
    result.info = deepcopy(source.info)
    resolution = source.info.resolution
    if resolution <= 0.0:
        raise ValueError("Map resolution must be positive")
    width = round(size_m / resolution)
    result.info.width = width
    result.info.height = width
    result.info.origin.position.x = -size_m / 2.0
    result.info.origin.position.y = -size_m / 2.0
    result.info.origin.position.z = 0.0
    result.info.origin.orientation.w = 1.0
    result.data = [-1] * (width * width)

    target_x = math.floor(
        (source.info.origin.position.x - result.info.origin.position.x) / resolution
    )
    target_y = math.floor(
        (source.info.origin.position.y - result.info.origin.position.y) / resolution
    )
    source_x = max(0, -target_x)
    source_y = max(0, -target_y)
    target_x = max(0, target_x)
    target_y = max(0, target_y)
    copy_width = min(source.info.width - source_x, width - target_x)
    copy_height = min(source.info.height - source_y, width - target_y)
    if copy_width <= 0 or copy_height <= 0:
        return result

    for row in range(copy_height):
        source_start = (source_y + row) * source.info.width + source_x
        target_start = (target_y + row) * width + target_x
        result.data[target_start:target_start + copy_width] = source.data[
            source_start:source_start + copy_width
        ]
    return result


class BoundedMapPublisher(Node):
    """Keep Nav2's static map dimensions stable as SLAM grows or corrects it."""

    def __init__(self) -> None:
        super().__init__("bounded_map_publisher")
        self.declare_parameter("size_m", 6.0)
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.publisher = self.create_publisher(OccupancyGrid, "/map_for_navigation", qos)
        self.subscription = self.create_subscription(
            OccupancyGrid, "/map", self.map_callback, qos
        )

    def map_callback(self, message: OccupancyGrid) -> None:
        self.publisher.publish(
            fit_map_to_bounds(message, self.get_parameter("size_m").value)
        )


def main() -> None:
    rclpy.init()
    node = BoundedMapPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
