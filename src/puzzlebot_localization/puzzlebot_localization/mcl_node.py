#!/usr/bin/env python3
"""
mcl_node.py — Monte Carlo Localization

Standard MCL loop (per scan):
  1. Score ALL N particles against /scan (sensor model)
  2. Estimate pose from all particles weighted by score
  3. Publish map→odom TF so RViz sees the robot on the map
  4. SUS-resample ALL N particles (high-score ones survive naturally)
  5. Apply odometry motion model + Gaussian noise
  6. Inject 5 % random particles (anti-collapse)
"""

import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    qos_profile_sensor_data,
    QoSDurabilityPolicy, QoSHistoryPolicy,
    QoSProfile, QoSReliabilityPolicy,
)
import tf2_ros
from geometry_msgs.msg import Pose, PoseArray, PoseStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32

from puzzlebot_localization.map_utils import (
    MAP_RESOLUTION,
    generate_obstacles_world_map,
    build_likelihood_field,
    sample_free_particles,
    score_particles,
    estimate_pose,
    propagate_particles,
)

WHEEL_RADIUS = 0.05    # metres
WHEEL_BASE   = 0.19    # metres


class MCLNode(Node):

    def __init__(self):
        super().__init__('mcl_node')

        # Parameters
        self.declare_parameter('n_particles',        500)
        self.declare_parameter('sigma_field_m',      0.2)
        self.declare_parameter('ray_step',             5)
        self.declare_parameter('sigma_xy',           0.002)
        self.declare_parameter('sigma_theta',        0.005)

        n_particles   = self.get_parameter('n_particles').value
        sigma_field_m = self.get_parameter('sigma_field_m').value
        self.ray_step      = self.get_parameter('ray_step').value
        self.sigma_xy      = self.get_parameter('sigma_xy').value
        self.sigma_theta   = self.get_parameter('sigma_theta').value

        # Load known map and build likelihood field
        self.get_logger().info('Loading obstacles world map...')
        self.world_map = generate_obstacles_world_map()

        self.get_logger().info(f'Building likelihood field (sigma={sigma_field_m} m)...')
        self.likelihood = build_likelihood_field(self.world_map, sigma_m=sigma_field_m)

        # Sample initial particle cloud from free space
        self.get_logger().info(f'Sampling {n_particles} particles...')
        self.particles = sample_free_particles(self.world_map, n_particles)
        self._n_particles = n_particles
        self.scores = np.zeros(n_particles)

        # Kidnap recovery
        self._zero_score_count = 0
        self._KIDNAP_THRESHOLD = 30

        # Skip first scans so the initial dispersed state is visible in RViz
        self.declare_parameter('startup_skip_scans', 20)
        self._startup_skip  = self.get_parameter('startup_skip_scans').value
        self._startup_count = 0

        # Odometry accumulators
        self._wr = 0.0
        self._wl = 0.0
        self._delta_s     = 0.0
        self._delta_theta = 0.0

        # TF broadcaster (map → odom) and listener (odom → base_footprint)
        self._tf_broadcaster = tf2_ros.TransformBroadcaster(self)
        self._tf_buffer      = tf2_ros.Buffer()
        self._tf_listener    = tf2_ros.TransformListener(self._tf_buffer, self)

        # Publishers
        self.particle_pub = self.create_publisher(PoseArray,   '/particles', 10)
        self.pose_pub     = self.create_publisher(PoseStamped, '/mcl_pose',  10)

        # Known map on /map — TRANSIENT_LOCAL so RViz receives it even after this
        # node has already published
        _map_qos = QoSProfile(
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
        )
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', _map_qos)
        self._publish_map()

        # Subscriptions
        self.create_subscription(LaserScan, '/scan',
                                 self._scan_callback, qos_profile_sensor_data)
        self.create_subscription(Float32, '/wr', self._wr_callback, 10)
        self.create_subscription(Float32, '/wl', self._wl_callback, 10)

        # Particle cloud at 5 Hz
        self.create_timer(0.2, self._publish_particles)

        # 20 Hz odometry integration
        self._odom_dt = 1.0 / 20.0
        self.create_timer(self._odom_dt, self._integrate_odometry)

        self.get_logger().info(
            'MCLNode ready — /scan | /wr /wl → /particles /mcl_pose | map→odom TF'
        )
        self.get_logger().info(
            f'Skipping first {self._startup_skip} scans — observe initial dispersed cloud'
        )

    # ── Odometry callbacks ─────────────────────────────────────────────────────

    def _wr_callback(self, msg: Float32):
        self._wr = float(msg.data)

    def _wl_callback(self, msg: Float32):
        self._wl = float(msg.data)

    def _integrate_odometry(self):
        """20 Hz dead-reckoning accumulator."""
        v     = WHEEL_RADIUS * (self._wr + self._wl) / 2.0
        omega = WHEEL_RADIUS * (self._wr - self._wl) / WHEEL_BASE
        self._delta_s     += v     * self._odom_dt
        self._delta_theta += omega * self._odom_dt

    # ── Main MCL loop (per scan) ───────────────────────────────────────────────

    def _scan_callback(self, msg: LaserScan):
        # Let initial dispersed cloud be visible before MCL starts converging
        if self._startup_count < self._startup_skip:
            self._startup_count += 1
            if self._startup_count == self._startup_skip:
                self.get_logger().info('Startup complete — MCL now running')
            return

        ranges = np.array(msg.ranges, dtype=np.float64)

        # Count valid rays (used for kidnap threshold scaling)
        step_idx = np.arange(0, len(ranges), self.ray_step)
        r_sub    = ranges[step_idx]
        valid    = (np.isfinite(r_sub)
                    & (r_sub >= msg.range_min)
                    & (r_sub < msg.range_max * 0.99))
        n_valid  = int(valid.sum())

        # Step 1 — score ALL particles
        self.scores = score_particles(
            self.particles, ranges,
            msg.angle_min, msg.angle_increment,
            self.likelihood,
            self.world_map,
            range_min=msg.range_min,
            range_max=msg.range_max,
            ray_step=self.ray_step,
        )

        best_score = float(self.scores.max()) if len(self.scores) > 0 else -1e9

        self.get_logger().info(
            f'[MCL] valid_rays={n_valid}  best={best_score:.1f}  '
            f'kidnap_count={self._zero_score_count}',
            throttle_duration_sec=2.0,
        )

        # Kidnap recovery: fire when every particle scores at the noise floor.
        # For log-likelihoods, -4.0/ray corresponds to p≈0.018 (below the 0.05
        # noise floor), meaning the sensor sees nothing consistent with any pose.
        kidnap_thresh = -4.0 * max(n_valid, 1)
        if n_valid > 5 and best_score < kidnap_thresh:
            self._zero_score_count += 1
            if self._zero_score_count >= self._KIDNAP_THRESHOLD:
                self.get_logger().warn('[MCL] Kidnap recovery — reinitialising particles')
                self.particles = sample_free_particles(self.world_map, self._n_particles)
                self.scores    = np.zeros(self._n_particles)
                self._delta_s     = 0.0
                self._delta_theta = 0.0
                self._zero_score_count = 0
            return
        else:
            self._zero_score_count = 0

        # Step 2 — estimate pose from ALL particles weighted by score
        x, y, theta = estimate_pose(self.particles, self.scores)

        best_idx = int(np.argmax(self.scores))
        bp = self.particles[best_idx]
        self.get_logger().info(
            f'[MCL] best=({bp[0]:.2f},{bp[1]:.2f},{math.degrees(bp[2]):.0f}°)'
            f' score={self.scores[best_idx]:.2f}'
            f'  est=({x:.2f},{y:.2f},{math.degrees(theta):.0f}°)',
            throttle_duration_sec=1.0,
        )

        # Step 3 — publish pose + map→odom TF
        self._publish_pose(x, y, theta, msg.header.stamp)

        # Consume accumulated odometry
        delta_s, delta_theta = self._delta_s, self._delta_theta
        self._delta_s     = 0.0
        self._delta_theta = 0.0

        # Step 4+5 — SUS resample ALL particles (no pre-filtering), then move
        self.particles = propagate_particles(
            self.particles, self.scores,
            delta_s, delta_theta,
            sigma_xy=self.sigma_xy,
            sigma_theta=self.sigma_theta,
            n_out=self._n_particles,
        )

        # Step 6 — inject 5 % random particles to prevent complete collapse
        n_inject = max(1, int(self._n_particles * 0.05))
        self.particles[-n_inject:] = sample_free_particles(self.world_map, n_inject)

        self.scores = np.zeros(len(self.particles))

    # ── Publishing ─────────────────────────────────────────────────────────────

    def _publish_pose(self, x, y, theta, stamp):
        msg = PoseStamped()
        msg.header.stamp    = stamp
        msg.header.frame_id = 'map'
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.position.z = 0.0
        msg.pose.orientation.z = float(np.sin(theta / 2.0))
        msg.pose.orientation.w = float(np.cos(theta / 2.0))
        self.pose_pub.publish(msg)
        self._broadcast_map_odom_tf(float(x), float(y), float(theta), stamp)

    def _broadcast_map_odom_tf(self, x_mcl, y_mcl, theta_mcl, stamp):
        """
        Publish map → odom as:  T_map_odom = T_map_base * inv(T_odom_base)

        T_map_base   comes from MCL (x_mcl, y_mcl, theta_mcl)
        T_odom_base  comes from the odom→base_footprint TF published by the controller
        """
        try:
            t = self._tf_buffer.lookup_transform(
                'odom', 'base_footprint', rclpy.time.Time())
        except Exception:
            return  # TF tree not ready yet

        x_ob     = t.transform.translation.x
        y_ob     = t.transform.translation.y
        qz       = t.transform.rotation.z
        qw       = t.transform.rotation.w
        theta_ob = 2.0 * math.atan2(qz, qw)

        # Inverse of T_odom_base
        c_ob = math.cos(theta_ob)
        s_ob = math.sin(theta_ob)
        bx = -c_ob * x_ob - s_ob * y_ob
        by =  s_ob * x_ob - c_ob * y_ob

        # Compose T_map_base * T_base_odom
        c_mb     = math.cos(theta_mcl)
        s_mb     = math.sin(theta_mcl)
        x_mo     = x_mcl + c_mb * bx - s_mb * by
        y_mo     = y_mcl + s_mb * bx + c_mb * by
        theta_mo = theta_mcl - theta_ob

        tf_msg = TransformStamped()
        tf_msg.header.stamp    = stamp
        tf_msg.header.frame_id = 'map'
        tf_msg.child_frame_id  = 'odom'
        tf_msg.transform.translation.x = x_mo
        tf_msg.transform.translation.y = y_mo
        tf_msg.transform.translation.z = 0.0
        tf_msg.transform.rotation.z = math.sin(theta_mo / 2.0)
        tf_msg.transform.rotation.w = math.cos(theta_mo / 2.0)
        self._tf_broadcaster.sendTransform(tf_msg)

    def _publish_particles(self):
        msg = PoseArray()
        msg.header.stamp    = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        for x, y, theta in self.particles:
            p = Pose()
            p.position.x = float(x)
            p.position.y = float(y)
            p.position.z = 0.0
            p.orientation.z = float(np.sin(theta / 2.0))
            p.orientation.w = float(np.cos(theta / 2.0))
            msg.poses.append(p)
        self.particle_pub.publish(msg)

    def _publish_map(self):
        """Publish the known occupancy map once on /map with TRANSIENT_LOCAL durability."""
        H, W = self.world_map.shape
        msg = OccupancyGrid()
        msg.header.stamp    = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.info.resolution = float(MAP_RESOLUTION)
        msg.info.width      = W
        msg.info.height     = H
        msg.info.origin.position.x = -(W * MAP_RESOLUTION) / 2.0
        msg.info.origin.position.y = -(H * MAP_RESOLUTION) / 2.0
        msg.info.origin.orientation.w = 1.0
        # 0=obstacle→100 occupied, 255=free→0 free.
        # OccupancyGrid row 0 is at origin.y (bottom); array row 0 is y=+max (top).
        occ = np.where(self.world_map == 0, np.int8(100), np.int8(0))
        msg.data = np.flipud(occ).flatten().tolist()
        self.map_pub.publish(msg)
        self.get_logger().info('/map published (%d×%d px, %.2f m/px)' % (W, H, MAP_RESOLUTION))


def main():
    rclpy.init()
    node = MCLNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
