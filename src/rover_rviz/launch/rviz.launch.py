"""RViz beside a running robot: ros2 launch rover_rviz rviz.launch.py, or rviz:=true for all."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    sim_time = {
        "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)
    }
    config = Path(get_package_share_directory("rover_rviz")) / "rviz/rover.rviz"
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            Node(package="rover_rviz", executable="markers", parameters=[sim_time]),
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=["-d", str(config)],
                parameters=[sim_time],
                output="screen",
            ),
        ]
    )
