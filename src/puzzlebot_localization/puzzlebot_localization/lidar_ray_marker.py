#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point


class LidarRayMarker(Node):

    def __init__(self):
        super().__init__('lidar_ray_marker')
        self.sub = self.create_subscription(
            LaserScan, '/scan', self._scan_cb, qos_profile_sensor_data)
        self.pub = self.create_publisher(Marker, '/lidar_rays', 10)

    def _scan_cb(self, msg: LaserScan):
        marker = Marker()
        marker.header = msg.header
        marker.ns = 'lidar_rays'
        marker.id = 0
        marker.type = Marker.LINE_LIST
        marker.action = Marker.ADD
        marker.scale.x = 0.005  # line width in metres

        # Green rays, slight transparency
        marker.color.r = 0.0
        marker.color.g = 1.0
        marker.color.b = 0.0
        marker.color.a = 0.7

        origin = Point(x=0.0, y=0.0, z=0.0)

        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or r < msg.range_min or r > msg.range_max:
                continue
            angle = msg.angle_min + i * msg.angle_increment
            end = Point()
            end.x = r * math.cos(angle)
            end.y = r * math.sin(angle)
            end.z = 0.0
            marker.points.append(origin)
            marker.points.append(end)

        self.pub.publish(marker)


def main():
    rclpy.init()
    node = LidarRayMarker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
