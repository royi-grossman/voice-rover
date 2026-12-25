from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node


def generate_launch_description():
    # Without use_sim_time: the node needs no simulated clock, and following it costs a core's share.
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            Node(package="rover_replay", executable="recorder_node", output="screen"),
        ]
    )
