#!/usr/bin/env python3
"""
2D differential-drive robot simulator.

Subscribes:  /cmd_vel  (geometry_msgs/Twist)
             /map      (nav_msgs/OccupancyGrid)

Publishes:   /odom     (nav_msgs/Odometry)       -- with small drift noise
             /scan     (sensor_msgs/LaserScan)    -- ray-cast on the map
             /true_pose (geometry_msgs/PoseStamped) -- ground-truth for comparison

TF:  odom -> base_link
"""

import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy
import numpy as np

from geometry_msgs.msg import Twist, Quaternion, TransformStamped, PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster


class RobotSimulator(Node):
    def __init__(self):
        super().__init__('robot_simulator')

        # ── Parameters ──────────────────────────────────────────────
        self.declare_parameter('start_x', 1.0)
        self.declare_parameter('start_y', 1.0)
        self.declare_parameter('start_theta', 0.0)
        self.declare_parameter('lidar_max_range', 3.5)
        self.declare_parameter('lidar_beams', 360)
        self.declare_parameter('odom_lin_noise', 0.005)   # m per step
        self.declare_parameter('odom_ang_noise', 0.002)   # rad per step

        sx = self.get_parameter('start_x').value
        sy = self.get_parameter('start_y').value
        st = self.get_parameter('start_theta').value

        # Ground-truth pose
        self.true_x     = sx
        self.true_y     = sy
        self.true_theta = st

        # Noisy odometry pose (what the robot "thinks" its position is)
        self.odom_x     = sx
        self.odom_y     = sy
        self.odom_theta = st

        self.lin_noise = self.get_parameter('odom_lin_noise').value
        self.ang_noise = self.get_parameter('odom_ang_noise').value
        self.lidar_max = self.get_parameter('lidar_max_range').value
        self.n_beams   = self.get_parameter('lidar_beams').value

        self.vx     = 0.0
        self.vtheta = 0.0

        self.map_data = None
        self.map_info = None

        # ── Subscribers / Publishers ─────────────────────────────────
        self.create_subscription(Twist,        '/cmd_vel', self.cmd_cb,  10)
        map_qos = QoSProfile(
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.create_subscription(OccupancyGrid, '/map', self.map_cb, map_qos)

        self.odom_pub      = self.create_publisher(Odometry,     '/odom',      10)
        self.scan_pub      = self.create_publisher(LaserScan,    '/scan',      10)
        self.true_pose_pub = self.create_publisher(PoseStamped,  '/true_pose', 10)
        self.tf_br         = TransformBroadcaster(self)

        self.dt = 0.1
        self.create_timer(self.dt, self.update)
        self.get_logger().info('Robot simulator ready — send /cmd_vel to move')

    # ── Callbacks ───────────────────────────────────────────────────
    def cmd_cb(self, msg: Twist):
        self.vx     = msg.linear.x
        self.vtheta = msg.angular.z

    def map_cb(self, msg: OccupancyGrid):
        self.map_info = msg.info
        self.map_data = np.array(msg.data, dtype=np.int8).reshape(
            msg.info.height, msg.info.width)

    # ── Main update loop ────────────────────────────────────────────
    def update(self):
        dt = self.dt

        # Update true pose (perfect integration)
        self.true_theta = _wrap(self.true_theta + self.vtheta * dt)
        self.true_x    += self.vx * math.cos(self.true_theta) * dt
        self.true_y    += self.vx * math.sin(self.true_theta) * dt

        # Update odometry pose with small additive noise
        rng = np.random
        self.odom_theta = _wrap(self.odom_theta + self.vtheta * dt
                                + rng.normal(0, self.ang_noise))
        self.odom_x    += (self.vx * math.cos(self.odom_theta) * dt
                           + rng.normal(0, self.lin_noise))
        self.odom_y    += (self.vx * math.sin(self.odom_theta) * dt
                           + rng.normal(0, self.lin_noise))

        now = self.get_clock().now().to_msg()
        self._publish_odom(now)
        self._publish_scan(now)
        self._publish_true_pose(now)
        self._publish_tf(now)

    # ── Publishers ──────────────────────────────────────────────────
    def _publish_odom(self, now):
        msg = Odometry()
        msg.header.stamp    = now
        msg.header.frame_id = 'odom'
        msg.child_frame_id  = 'base_link'
        msg.pose.pose.position.x    = self.odom_x
        msg.pose.pose.position.y    = self.odom_y
        msg.pose.pose.orientation   = _quat(self.odom_theta)
        msg.twist.twist.linear.x    = self.vx
        msg.twist.twist.angular.z   = self.vtheta
        self.odom_pub.publish(msg)

    def _publish_scan(self, now):
        if self.map_data is None:
            return

        msg = LaserScan()
        msg.header.stamp     = now
        msg.header.frame_id  = 'base_link'
        msg.angle_min        = -math.pi
        msg.angle_max        =  math.pi - (2 * math.pi / self.n_beams)
        msg.angle_increment  =  2 * math.pi / self.n_beams
        msg.time_increment   =  0.0
        msg.range_min        =  0.1
        msg.range_max        =  self.lidar_max

        res = self.map_info.resolution
        ox  = self.map_info.origin.position.x
        oy  = self.map_info.origin.position.y
        mw  = self.map_info.width
        mh  = self.map_info.height

        ranges = []
        for i in range(self.n_beams):
            angle = msg.angle_min + i * msg.angle_increment + self.true_theta
            r = _raycast(self.true_x, self.true_y, angle,
                         self.lidar_max, res, ox, oy, mw, mh, self.map_data)
            # tiny range noise
            r = max(msg.range_min, r + np.random.normal(0, 0.01))
            ranges.append(float(r))

        msg.ranges = ranges
        self.scan_pub.publish(msg)

    def _publish_true_pose(self, now):
        msg = PoseStamped()
        msg.header.stamp    = now
        msg.header.frame_id = 'map'
        msg.pose.position.x    = self.true_x
        msg.pose.position.y    = self.true_y
        msg.pose.orientation   = _quat(self.true_theta)
        self.true_pose_pub.publish(msg)

    def _publish_tf(self, now):
        t = TransformStamped()
        t.header.stamp    = now
        t.header.frame_id = 'odom'
        t.child_frame_id  = 'base_link'
        t.transform.translation.x = self.odom_x
        t.transform.translation.y = self.odom_y
        t.transform.translation.z = 0.0
        t.transform.rotation      = _quat(self.odom_theta)
        self.tf_br.sendTransform(t)


# ── Helpers ─────────────────────────────────────────────────────────
def _raycast(px, py, angle, max_range, res, ox, oy, mw, mh, grid) -> float:
    """DDA ray-cast on OccupancyGrid; returns distance to first occupied cell."""
    cos_a = math.cos(angle)
    sin_a = math.sin(angle)
    step  = res * 0.9           # slightly less than one cell to avoid skipping thin walls

    x, y = px, py
    n_steps = int(max_range / step)
    for _ in range(n_steps):
        x += cos_a * step
        y += sin_a * step
        mx = int((x - ox) / res)
        my = int((y - oy) / res)
        if mx < 0 or mx >= mw or my < 0 or my >= mh:
            return max_range
        if grid[my, mx] > 50:
            dist = math.hypot(x - px, y - py)
            return dist
    return max_range


def _quat(yaw) -> Quaternion:
    q = Quaternion()
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


def _wrap(a: float) -> float:
    return ((a + math.pi) % (2 * math.pi)) - math.pi


def main(args=None):
    rclpy.init(args=args)
    node = RobotSimulator()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
