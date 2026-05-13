#!/usr/bin/env python3
"""
Monte Carlo Localization (MCL) node.

Subscribes:
  /map   (nav_msgs/OccupancyGrid)   – known map
  /odom  (nav_msgs/Odometry)        – wheel odometry (motion model)
  /scan  (sensor_msgs/LaserScan)    – LIDAR (sensor model)

Publishes:
  /particle_cloud  (geometry_msgs/PoseArray)          – all particles
  /estimated_pose  (geometry_msgs/PoseStamped)        – weighted-mean pose

TF:  map -> odom  (so RViz can show everything in the map frame)

Algorithm loop (triggered on every /scan message):
  1. Motion update  – propagate particles with odometry + Gaussian noise
  2. Sensor update  – weight particles by LIDAR likelihood
  3. Resample       – systematic resampling
  4. Estimate pose  – weighted mean (circular mean for angle)
"""

import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy
import numpy as np

from geometry_msgs.msg import (
    Pose, PoseArray, PoseStamped, Quaternion, TransformStamped,
)
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster


class MCLNode(Node):
    def __init__(self):
        super().__init__('mcl_node')

        # ── Parameters ──────────────────────────────────────────────
        self.declare_parameter('num_particles',     500)
        self.declare_parameter('motion_noise_xy',   0.03)   # m (translation)
        self.declare_parameter('motion_noise_theta', 0.05)  # rad (rotation)
        self.declare_parameter('sensor_sigma',      0.25)   # m (beam std dev)
        self.declare_parameter('lidar_max_range',   3.5)    # m
        self.declare_parameter('num_beams',         36)     # sub-sampled beams

        self.N           = self.get_parameter('num_particles').value
        self.noise_xy    = self.get_parameter('motion_noise_xy').value
        self.noise_theta = self.get_parameter('motion_noise_theta').value
        self.sigma       = self.get_parameter('sensor_sigma').value
        self.lidar_max   = self.get_parameter('lidar_max_range').value
        self.num_beams   = self.get_parameter('num_beams').value

        # ── State ────────────────────────────────────────────────────
        self.map_data:  np.ndarray | None = None
        self.map_info                     = None
        self.particles: np.ndarray | None = None   # shape (N, 3): [x, y, θ]
        self.weights:   np.ndarray | None = None   # shape (N,)
        self.prev_odom                    = None   # (x, y, θ)
        self.initialized                  = False

        # ── Subscribers ──────────────────────────────────────────────
        map_qos = QoSProfile(
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.create_subscription(OccupancyGrid, '/map', self._map_cb, map_qos)
        self.create_subscription(Odometry,      '/odom', self._odom_cb, 10)
        self.create_subscription(LaserScan,     '/scan', self._scan_cb, 10)

        # ── Publishers ───────────────────────────────────────────────
        self.particle_pub = self.create_publisher(PoseArray,    '/particle_cloud', 10)
        self.pose_pub     = self.create_publisher(PoseStamped,  '/estimated_pose', 10)
        self.tf_br        = TransformBroadcaster(self)

        self.get_logger().info('MCL node started — waiting for /map ...')

    # ── Map callback ─────────────────────────────────────────────────
    def _map_cb(self, msg: OccupancyGrid):
        self.map_info = msg.info
        self.map_data = np.array(msg.data, dtype=np.int8).reshape(
            msg.info.height, msg.info.width)

        if not self.initialized:
            self._init_particles()
            self.initialized = True
            self.get_logger().info(
                f'Particles initialized: N={self.N} over free space')

    # ── Odometry callback (motion model) ─────────────────────────────
    def _odom_cb(self, msg: Odometry):
        if not self.initialized:
            return

        x     = msg.pose.pose.position.x
        y     = msg.pose.pose.position.y
        theta = _yaw_from_quat(msg.pose.pose.orientation)

        if self.prev_odom is None:
            self.prev_odom = (x, y, theta)
            return

        dx     = x - self.prev_odom[0]
        dy     = y - self.prev_odom[1]
        dtheta = _angle_diff(theta, self.prev_odom[2])
        self.prev_odom = (x, y, theta)

        # Skip if robot has not moved
        if abs(dx) < 1e-5 and abs(dy) < 1e-5 and abs(dtheta) < 1e-5:
            return

        self._motion_update(dx, dy, dtheta)

    # ── LIDAR callback (sensor model + resample + publish) ───────────
    def _scan_cb(self, msg: LaserScan):
        if not self.initialized or self.map_data is None:
            return

        # Sub-sample beams uniformly
        total = len(msg.ranges)
        step  = max(1, total // self.num_beams)
        idxs  = list(range(0, total, step))

        ranges = np.array(msg.ranges)[idxs]
        angles = np.array([msg.angle_min + i * msg.angle_increment for i in idxs])

        valid  = np.isfinite(ranges) & (ranges > msg.range_min) & (ranges < msg.range_max)
        if valid.sum() == 0:
            return

        self._sensor_update(angles[valid], ranges[valid], msg.range_max)
        self._resample()
        self._estimate_and_publish()

    # ── MCL steps ────────────────────────────────────────────────────
    def _init_particles(self):
        """Scatter particles uniformly over free cells."""
        free_yx = np.argwhere(self.map_data == 0)
        if len(free_yx) == 0:
            self.get_logger().error('No free space found in map!')
            return

        idx   = np.random.choice(len(free_yx), size=self.N, replace=True)
        cells = free_yx[idx]

        res = self.map_info.resolution
        ox  = self.map_info.origin.position.x
        oy  = self.map_info.origin.position.y

        self.particles = np.zeros((self.N, 3))
        self.particles[:, 0] = cells[:, 1] * res + ox + res / 2   # x (col)
        self.particles[:, 1] = cells[:, 0] * res + oy + res / 2   # y (row)
        self.particles[:, 2] = np.random.uniform(-math.pi, math.pi, self.N)
        self.weights = np.ones(self.N) / self.N

    def _motion_update(self, dx: float, dy: float, dtheta: float):
        """Odometry-based motion model (vectorised) with Gaussian noise."""
        N = self.N
        noise_x = np.random.normal(0.0, self.noise_xy,    N)
        noise_y = np.random.normal(0.0, self.noise_xy,    N)
        noise_t = np.random.normal(0.0, self.noise_theta, N)

        self.particles[:, 0] += dx + noise_x
        self.particles[:, 1] += dy + noise_y
        self.particles[:, 2]  = _wrap(self.particles[:, 2] + dtheta + noise_t)

        self._publish_particles()

    def _sensor_update(self, beam_angles: np.ndarray, z_meas: np.ndarray,
                       z_max: float):
        """
        Beam model (Gaussian likelihood).
        For every particle, ray-cast each beam and compare to measured range.
        Weight  ∝  ∏ exp(-½((z_meas - z_exp)/σ)²)
        """
        res = self.map_info.resolution
        ox  = self.map_info.origin.position.x
        oy  = self.map_info.origin.position.y
        mw  = self.map_info.width
        mh  = self.map_info.height
        grid = self.map_data

        log_w = np.zeros(self.N)

        for i in range(self.N):
            px, py, pth = self.particles[i]
            lw = 0.0
            for angle, z in zip(beam_angles, z_meas):
                z_exp = _raycast(px, py, pth + angle, z_max,
                                 res, ox, oy, mw, mh, grid)
                diff  = z - z_exp
                lw   -= 0.5 * (diff / self.sigma) ** 2
            log_w[i] = lw

        # Numerically stable normalisation
        log_w -= log_w.max()
        self.weights = np.exp(log_w)
        self.weights /= self.weights.sum()

    def _resample(self):
        """Systematic resampling — O(N), unbiased."""
        N   = self.N
        u0  = np.random.uniform(0, 1.0 / N)
        pos = u0 + np.arange(N) / N          # N evenly spaced positions in [0,1]
        cum = np.cumsum(self.weights)
        idx = np.searchsorted(cum, pos)
        idx = np.clip(idx, 0, N - 1)

        self.particles = self.particles[idx].copy()
        self.weights   = np.ones(N) / N

    def _estimate_and_publish(self):
        """Compute weighted-mean pose, publish, and broadcast TF."""
        w  = self.weights
        px = self.particles[:, 0]
        py = self.particles[:, 1]
        pt = self.particles[:, 2]

        x_est = float(np.dot(w, px))
        y_est = float(np.dot(w, py))
        # Circular (vector) mean for angle
        theta_est = float(math.atan2(np.dot(w, np.sin(pt)),
                                     np.dot(w, np.cos(pt))))

        now = self.get_clock().now().to_msg()

        # /estimated_pose
        pose_msg = PoseStamped()
        pose_msg.header.stamp    = now
        pose_msg.header.frame_id = 'map'
        pose_msg.pose.position.x    = x_est
        pose_msg.pose.position.y    = y_est
        pose_msg.pose.orientation   = _quat(theta_est)
        self.pose_pub.publish(pose_msg)

        # TF: map -> odom
        t = TransformStamped()
        t.header.stamp    = now
        t.header.frame_id = 'map'
        t.child_frame_id  = 'odom'
        t.transform.translation.x = x_est
        t.transform.translation.y = y_est
        t.transform.translation.z = 0.0
        t.transform.rotation      = _quat(theta_est)
        self.tf_br.sendTransform(t)

        self._publish_particles()

    def _publish_particles(self):
        if self.particles is None:
            return
        msg = PoseArray()
        msg.header.stamp    = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        for p in self.particles:
            pose = Pose()
            pose.position.x  = float(p[0])
            pose.position.y  = float(p[1])
            pose.orientation = _quat(float(p[2]))
            msg.poses.append(pose)
        self.particle_pub.publish(msg)


# ── Pure helpers (no ROS) ────────────────────────────────────────────
def _raycast(px: float, py: float, angle: float, max_range: float,
             res: float, ox: float, oy: float, mw: int, mh: int,
             grid: np.ndarray) -> float:
    """DDA ray-cast; returns Euclidean distance to first occupied cell."""
    cos_a = math.cos(angle)
    sin_a = math.sin(angle)
    step  = res * 0.9

    x, y = px, py
    for _ in range(int(max_range / step)):
        x += cos_a * step
        y += sin_a * step
        mx = int((x - ox) / res)
        my = int((y - oy) / res)
        if mx < 0 or mx >= mw or my < 0 or my >= mh:
            return max_range
        if grid[my, mx] > 50:
            return math.hypot(x - px, y - py)
    return max_range


def _yaw_from_quat(q) -> float:
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


def _quat(yaw: float) -> Quaternion:
    q = Quaternion()
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


def _angle_diff(a: float, b: float) -> float:
    d = a - b
    return ((d + math.pi) % (2 * math.pi)) - math.pi


def _wrap(arr: np.ndarray) -> np.ndarray:
    return ((arr + math.pi) % (2 * math.pi)) - math.pi


def main(args=None):
    rclpy.init(args=args)
    node = MCLNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
