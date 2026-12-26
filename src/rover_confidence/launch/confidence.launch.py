"""How sure the robot is of its position. Needs the lidar, SLAM's map and /people/tracks."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node


def generate_launch_description():
    # No simulated clock: the node only compares message stamps.
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            Node(package="rover_confidence", executable="confidence_node", output="screen"),
        ]
    )
