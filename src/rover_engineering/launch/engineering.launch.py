from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node


def generate_launch_description():
    # Not on the simulator's clock: the node has no use for it, and hearing it hundreds of
    # times a second costs a Python node several percent of a core.
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            Node(
                package="rover_engineering",
                executable="engineering_node",
                output="screen",
            ),
        ]
    )
