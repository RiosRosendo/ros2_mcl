#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from rclpy.constants import S_TO_NS
from rclpy.time import Time
from std_msgs.msg import Float64MultiArray, Float32
from geometry_msgs.msg import TwistStamped, TransformStamped
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
import numpy as np
from tf2_ros import TransformBroadcaster


def _quat_from_yaw(yaw: float):
    """Quaternion (x, y, z, w) from a yaw angle — avoids tf_transformations."""
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


class SimpleController(Node):

    def __init__(self):
        super().__init__("simple_controller")
        self.declare_parameter("wheel_radius", 0.05)
        self.declare_parameter("wheel_separation", 0.19)

        self.wheel_radius_ = self.get_parameter("wheel_radius").get_parameter_value().double_value
        self.wheel_separation_ = self.get_parameter("wheel_separation").get_parameter_value().double_value

        self.get_logger().info("Using wheel radius: %.4f" % self.wheel_radius_)
        self.get_logger().info("Using wheel separation: %.4f" % self.wheel_separation_)

        self.left_wheel_prev_pos_ = 0.0
        self.right_wheel_prev_pos_ = 0.0
        self.x_ = 0.0
        self.y_ = 0.0
        self.theta_ = 0.0

        self.wheel_cmd_pub_ = self.create_publisher(
            Float64MultiArray, "simple_velocity_controller/commands", 10)
        self.vel_sub_ = self.create_subscription(
            TwistStamped, "puzzlebot_controller/cmd_vel", self.velCallback, 10)
        self.joint_sub_ = self.create_subscription(
            JointState, "joint_states", self.jointCallback, 10)
        self.odom_pub_ = self.create_publisher(Odometry, "puzzlebot_controller/odom", 10)

        # Bug fix: publish wheel angular velocities for the MCL node (/wr, /wl)
        self.wr_pub_ = self.create_publisher(Float32, "/wr", 10)
        self.wl_pub_ = self.create_publisher(Float32, "/wl", 10)

        # Speed conversion matrix: [v, w]^T = M * [wr, wl]^T
        self.speed_conversion_ = np.array([
            [self.wheel_radius_ / 2, self.wheel_radius_ / 2],
            [self.wheel_radius_ / self.wheel_separation_,
             -self.wheel_radius_ / self.wheel_separation_]
        ])
        self.get_logger().info("Speed conversion matrix:\n%s" % self.speed_conversion_)

        # Odometry message
        self.odom_msg_ = Odometry()
        self.odom_msg_.header.frame_id = "odom"
        self.odom_msg_.child_frame_id = "base_footprint"
        self.odom_msg_.pose.pose.orientation.w = 1.0

        # TF broadcaster
        self.br_ = TransformBroadcaster(self)
        self.transform_stamped_ = TransformStamped()
        self.transform_stamped_.header.frame_id = "odom"
        self.transform_stamped_.child_frame_id = "base_footprint"

        self.prev_time_ = self.get_clock().now()

    def velCallback(self, msg):
        robot_speed = np.array([[msg.twist.linear.x],
                                [msg.twist.angular.z]])
        wheel_speed = np.matmul(np.linalg.inv(self.speed_conversion_), robot_speed)

        wheel_speed_msg = Float64MultiArray()
        wheel_speed_msg.data = [wheel_speed[1, 0], wheel_speed[0, 0]]
        self.wheel_cmd_pub_.publish(wheel_speed_msg)

    def jointCallback(self, msg):
        dp_left  = msg.position[0] - self.left_wheel_prev_pos_
        dp_right = msg.position[1] - self.right_wheel_prev_pos_
        dt = Time.from_msg(msg.header.stamp) - self.prev_time_

        self.left_wheel_prev_pos_  = msg.position[0]
        self.right_wheel_prev_pos_ = msg.position[1]
        self.prev_time_ = Time.from_msg(msg.header.stamp)

        dt_s = dt.nanoseconds / S_TO_NS
        if dt_s <= 0.0:
            return

        fi_left  = dp_left  / dt_s   # left  wheel angular velocity (rad/s)
        fi_right = dp_right / dt_s   # right wheel angular velocity (rad/s)

        linear  = self.wheel_radius_ * (fi_right + fi_left)  / 2.0
        angular = self.wheel_radius_ * (fi_right - fi_left) / self.wheel_separation_

        d_s     = self.wheel_radius_ * (dp_right + dp_left) / 2.0
        d_theta = self.wheel_radius_ * (dp_right - dp_left) / self.wheel_separation_
        self.theta_ += d_theta
        self.x_ += d_s * math.cos(self.theta_)
        self.y_ += d_s * math.sin(self.theta_)

        qx, qy, qz, qw = _quat_from_yaw(self.theta_)
        now = self.get_clock().now().to_msg()

        self.odom_msg_.header.stamp = now
        self.odom_msg_.pose.pose.position.x = self.x_
        self.odom_msg_.pose.pose.position.y = self.y_
        self.odom_msg_.pose.pose.orientation.x = qx
        self.odom_msg_.pose.pose.orientation.y = qy
        self.odom_msg_.pose.pose.orientation.z = qz
        self.odom_msg_.pose.pose.orientation.w = qw
        self.odom_msg_.twist.twist.linear.x  = linear
        self.odom_msg_.twist.twist.angular.z = angular
        self.odom_pub_.publish(self.odom_msg_)

        self.transform_stamped_.header.stamp = now
        self.transform_stamped_.transform.translation.x = self.x_
        self.transform_stamped_.transform.translation.y = self.y_
        self.transform_stamped_.transform.rotation.x = qx
        self.transform_stamped_.transform.rotation.y = qy
        self.transform_stamped_.transform.rotation.z = qz
        self.transform_stamped_.transform.rotation.w = qw
        self.br_.sendTransform(self.transform_stamped_)

        # Publish wheel angular velocities for the MCL motion model
        wr_msg = Float32(); wr_msg.data = float(fi_right)
        wl_msg = Float32(); wl_msg.data = float(fi_left)
        self.wr_pub_.publish(wr_msg)
        self.wl_pub_.publish(wl_msg)


def main():
    rclpy.init()
    simple_controller = SimpleController()
    rclpy.spin(simple_controller)
    simple_controller.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
