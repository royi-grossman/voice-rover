"""rosbridge for the operator console.

Anything that can open the port can drive the robot, so it listens on localhost only unless told
otherwise. In a container it has to listen on all interfaces (ROSBRIDGE_ADDRESS=0.0.0.0, set in
compose.yaml), and there the port is published on the host's localhost only.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    sim_time = ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument("rosbridge_port", default_value="9090"),
            DeclareLaunchArgument(
                "rosbridge_address",
                default_value=EnvironmentVariable("ROSBRIDGE_ADDRESS", default_value="127.0.0.1"),
            ),
            Node(
                package="rosbridge_server",
                executable="rosbridge_websocket",
                output="screen",
                parameters=[
                    {
                        "use_sim_time": sim_time,
                        "address": LaunchConfiguration("rosbridge_address"),
                        "port": ParameterValue(
                            LaunchConfiguration("rosbridge_port"), value_type=int
                        ),
                    }
                ],
            ),
        ]
    )
