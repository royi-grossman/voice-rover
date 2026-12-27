from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    tree = str(Path(get_package_share_directory("rover_round")) / "trees" / "round.xml")
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            # Off unless a port is given: Groot2 can also pause and change a tree it watches.
            DeclareLaunchArgument(
                "groot_port",
                default_value=EnvironmentVariable("ROVER_GROOT_PORT", default_value="0"),
            ),
            Node(
                package="rover_round",
                executable="round_node",
                output="screen",
                parameters=[
                    {
                        "use_sim_time": ParameterValue(
                            LaunchConfiguration("use_sim_time"), value_type=bool
                        ),
                        "tree": tree,
                        "groot_port": ParameterValue(
                            LaunchConfiguration("groot_port"), value_type=int
                        ),
                    }
                ],
            ),
        ]
    )
