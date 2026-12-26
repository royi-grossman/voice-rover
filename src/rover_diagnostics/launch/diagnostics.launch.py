from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    sim_time = ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)
    arm = LaunchConfiguration("arm")
    config = Path(get_package_share_directory("rover_diagnostics"), "config")
    parts = [str(config / "aggregator.yaml")]
    with_arm = [*parts, str(config / "aggregator_arm.yaml")]
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument("arm", default_value="false"),
            Node(
                package="rover_diagnostics",
                executable="diagnostics_node",
                output="screen",
                parameters=[
                    {"use_sim_time": sim_time, "arm": ParameterValue(arm, value_type=bool)}
                ],
            ),
            *[
                Node(
                    package="diagnostic_aggregator",
                    executable="aggregator_node",
                    name="diagnostic_aggregator",
                    output="screen",
                    parameters=parameters,
                    condition=condition(arm),
                )
                for condition, parameters in ((UnlessCondition, parts), (IfCondition, with_arm))
            ],
        ]
    )
