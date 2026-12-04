"""Aerial navigation stack: planner and velocity controller, same interface as the ground stack.

in:  /state_estimation (nav_msgs/Odometry), /registered_scan (PointCloud2, map frame),
     /way_point (geometry_msgs/PointStamped)
out: /cmd_vel (geometry_msgs/TwistStamped)

min_z and max_z limit the flight height, for example to one floor of a building.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = os.path.join(get_package_share_directory("ego_planner"), "config", "aerial.yaml")
    limits = {f"grid_map/{name}": ParameterValue(LaunchConfiguration(name), value_type=float)
              for name in ("min_z", "max_z")}
    return LaunchDescription([
        DeclareLaunchArgument("min_z", default_value="-1000.0"),
        DeclareLaunchArgument("max_z", default_value="1000.0"),
        Node(
            package="ego_planner",
            executable="ego_planner_node",
            name="ego_planner_node",
            output="screen",
            parameters=[config, limits],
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
