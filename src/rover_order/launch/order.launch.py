"""Orders a trip's stops. Needs Nav2's planner, the places and /people/tracks."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node


def generate_launch_description():
    # No simulated clock: nothing here depends on time.
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            Node(package="rover_order", executable="order_node", output="screen"),
        ]
    )
