"""Explorer, place learning (with apriltag_ros) and mission. Needs SLAM, Nav2 and the camera."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

PARTS = [
    ("rover_explore", "explorer.launch.py"),
    ("rover_places", "places.launch.py"),
    ("rover_mission", "mission.launch.py"),
]


def generate_launch_description() -> LaunchDescription:
    arguments = {"use_sim_time": LaunchConfiguration("use_sim_time")}.items()
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            *[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        str(Path(get_package_share_directory(package)) / "launch" / name)
                    ),
                    launch_arguments=arguments,
                )
                for package, name in PARTS
            ],
        ]
    )
