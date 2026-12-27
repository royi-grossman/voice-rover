"""The black box: a rosbag2 recorder in snapshot mode and the node that tells it when to save."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # The node itself needs no simulated clock; the recorder it starts stamps with it.
    sim_time = ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            Node(
                package="rover_blackbox",
                executable="blackbox_node",
                output="screen",
                parameters=[{"recorder_sim_time": sim_time}],
            ),
        ]
    )
