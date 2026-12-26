"""Stops the robot when it pushes against something its sensors do not see."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node


def generate_launch_description():
    # Wall time throughout: nothing here needs the simulator's clock.
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            Node(package="rover_bumper", executable="bumper_node", output="screen"),
        ]
    )
