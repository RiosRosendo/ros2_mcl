#!/usr/bin/env python3
"""
Publishes a static OccupancyGrid map with rooms and corridors.
Map: 10 m x 10 m, 0.05 m/pixel (200x200 cells).
  0   = free
  100 = occupied
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy
import numpy as np
from nav_msgs.msg import OccupancyGrid


# Transient Local = "latched": late subscribers still receive the last message.
# RViz2 and nav2_map_server both expect this QoS for /map.
_MAP_QOS = QoSProfile(
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    reliability=ReliabilityPolicy.RELIABLE,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)


class MapPublisher(Node):
    def __init__(self):
        super().__init__('map_publisher')
        self.pub = self.create_publisher(OccupancyGrid, '/map', _MAP_QOS)
        self.map_msg = self._build_map()
        # Publish immediately and then every 2 s (latch-like behaviour)
        self.publish_map()
        self.create_timer(2.0, self.publish_map)
        self.get_logger().info('Map publisher ready (10 m × 10 m, res=0.05 m)')

    # ------------------------------------------------------------------
    def _build_map(self) -> OccupancyGrid:
        W, H = 200, 200          # pixels
        res  = 0.05              # m / pixel

        grid = np.zeros((H, W), dtype=np.int8)  # all free

        def wall(r0, r1, c0, c1):
            grid[r0:r1, c0:c1] = 100

        # Outer boundary
        wall(0,   H,   0,   2)   # left
        wall(0,   H, W-2,  W)   # right
        wall(0,   2,   0,   W)   # bottom
        wall(H-2, H,   0,   W)   # top

        # Horizontal divider at row 100, cols 2..130  (gap 60-70)
        wall(98, 102,   2,  60)
        wall(98, 102,  70, 130)

        # Vertical divider at col 100, rows 2..98  (gap 40-55)
        wall(2,  40, 98, 102)
        wall(55, 98, 98, 102)

        # Vertical divider at col 150, rows 102..198  (gap 130-145)
        wall(102, 130, 148, 152)
        wall(145, 198, 148, 152)

        # Small obstacle in bottom-right room
        wall(30, 50, 120, 130)

        msg = OccupancyGrid()
        msg.header.frame_id = 'map'
        msg.info.resolution = res
        msg.info.width  = W
        msg.info.height = H
        msg.info.origin.position.x = 0.0
        msg.info.origin.position.y = 0.0
        msg.info.origin.position.z = 0.0
        msg.info.origin.orientation.w = 1.0
        msg.data = grid.flatten().tolist()
        return msg

    def publish_map(self):
        self.map_msg.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(self.map_msg)


def main(args=None):
    rclpy.init(args=args)
    node = MapPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
