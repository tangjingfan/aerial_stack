"""Aerial navigation stack: planner and velocity controller, same interface as the ground stack.

in:  /state_estimation (nav_msgs/Odometry), /registered_scan (PointCloud2, map frame),
     /way_point (geometry_msgs/PointStamped)
out: /cmd_vel (geometry_msgs/TwistStamped)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(get_package_share_directory("ego_planner"), "config", "aerial.yaml")
    return LaunchDescription([
        Node(
            package="ego_planner",
            executable="ego_planner_node",
            name="ego_planner_node",
            output="screen",
            parameters=[config],
            remappings=[
                ("odom_world", "/state_estimation"),
                ("grid_map/odom", "/state_estimation"),
                ("grid_map/cloud", "/registered_scan"),
                ("way_point", "/way_point"),
            ],
        ),
        Node(
            package="ego_planner",
            executable="cmd_vel_controller",
            name="cmd_vel_controller",
            output="screen",
            parameters=[config],
            remappings=[("state_estimation", "/state_estimation"), ("cmd_vel", "/cmd_vel")],
        ),
    ])
