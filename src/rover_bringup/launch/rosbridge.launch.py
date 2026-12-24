"""rosbridge for the operator console.

Anything that can open the port can drive the robot: publish it on localhost only.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    sim_time = ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument("rosbridge_port", default_value="9090"),
            Node(
                package="rosbridge_server",
                executable="rosbridge_websocket",
                output="screen",
                parameters=[
                    {
                        "use_sim_time": sim_time,
                        "port": ParameterValue(
                            LaunchConfiguration("rosbridge_port"), value_type=int
                        ),
                    }
                ],
            ),
        ]
    )
