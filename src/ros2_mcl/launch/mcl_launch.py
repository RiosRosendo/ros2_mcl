"""
MCL Demo Launch  — Ignition Gazebo 6 + ROS2 Humble

Starts:
  1. Ignition Gazebo   — robot + world (GUI visible)
  2. ros_gz_bridge     — /cmd_vel  /odom  /scan
  3. map_publisher     — /map  (OccupancyGrid that matches the Gazebo world)
  4. odom_tf_publisher — TF odom → base_link
  5. mcl_node          — particle filter; publishes /particle_cloud /estimated_pose
  6. RViz2             — visualisation (map + particles + poses)

Drive the robot in a separate terminal:
  ros2 run teleop_twist_keyboard teleop_twist_keyboard
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, ExecuteProcess, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('ros2_mcl')
    world_file  = os.path.join(pkg, 'worlds', 'mcl_world.sdf')
    rviz_config = os.path.join(pkg, 'config',  'mcl.rviz')

    gz_sim_share = get_package_share_directory('ros_gz_sim')

    # ── 1. Ignition Gazebo ────────────────────────────────────────────
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gz_sim_share, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={
            'gz_args': f'-r {world_file}',   # -r = run (start physics immediately)
            'gz_version': '6',
        }.items(),
    )

    # ── 2. ROS-Gazebo bridge ──────────────────────────────────────────
    # /cmd_vel  : ROS → Ignition  (teleop → robot)
    # /model/mcl_robot/odometry : Ignition → ROS (remapped to /odom)
    # /scan     : Ignition → ROS
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        arguments=[
            '/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
            '/model/mcl_robot/odometry@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
            '/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan',
        ],
        remappings=[
            ('/model/mcl_robot/odometry', '/odom'),
        ],
        output='screen',
    )

    # ── 3. Map publisher ──────────────────────────────────────────────
    map_publisher = Node(
        package='ros2_mcl',
        executable='map_publisher',
        name='map_publisher',
        output='screen',
    )

    # ── 4. TF: odom → base_link  (reads /odom from bridge) ───────────
    odom_tf = Node(
        package='ros2_mcl',
        executable='odom_tf_publisher',
        name='odom_tf_publisher',
        output='screen',
    )

    # ── 5. MCL node ───────────────────────────────────────────────────
    mcl = Node(
        package='ros2_mcl',
        executable='mcl_node',
        name='mcl_node',
        output='screen',
        parameters=[{
            'num_particles':      500,
            'motion_noise_xy':    0.03,
            'motion_noise_theta': 0.05,
            'sensor_sigma':       0.25,
            'lidar_max_range':    3.5,
            'num_beams':          36,
        }],
    )

    # ── 6. RViz2 ──────────────────────────────────────────────────────
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        output='screen',
    )

    # Delay bridge + ROS nodes slightly so Gazebo finishes loading first
    delayed = TimerAction(
        period=3.0,
        actions=[bridge, map_publisher, odom_tf, mcl, rviz],
    )

    return LaunchDescription([gazebo, delayed])
