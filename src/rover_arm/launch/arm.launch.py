"""The arm: controllers, MoveIt as its planner, and the node that handles boxes."""

from pathlib import Path

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

CONFIG = Path(get_package_share_directory("rover_arm")) / "config"


def generate_launch_description() -> LaunchDescription:
    urdf = Path(get_package_share_directory("rover_description")) / "urdf/rover.urdf.xacro"
    description = xacro.process_file(str(urdf), mappings={"arm": "true"}).toxml()
    sim_time = {
        "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)
    }
    moveit = yaml.safe_load((CONFIG / "moveit.yaml").read_text())["move_group"]["ros__parameters"]
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument(
                "arm_config",
                default_value=str(CONFIG / "arm.yaml"),
                description="Parameters of the node, laid over arm.yaml: other boxes, for example",
            ),
            Node(
                package="controller_manager",
                executable="spawner",
                output="screen",
                arguments=[
                    "arm_controller",
                    "--controller-manager-timeout",
                    "120",
                    # They start with the next steps of the simulator, which may take its time. An
                    # answer that comes late counts as a failure, and asking again as an error, so
                    # the wait for the answer is the longer one.
                    "--switch-timeout",
                    "60",
                    "--service-call-timeout",
                    "70",
                ],
            ),
            Node(
                package="moveit_ros_move_group",
                executable="move_group",
                output="screen",
                parameters=[
                    moveit,
                    {
                        "robot_description": description,
                        "robot_description_semantic": (CONFIG / "rover.srdf").read_text(),
                    },
                    sim_time,
                ],
            ),
            Node(
                package="rover_arm",
                executable="arm_node",
                output="screen",
                parameters=[str(CONFIG / "arm.yaml"), LaunchConfiguration("arm_config"), sim_time],
            ),
        ]
    )
