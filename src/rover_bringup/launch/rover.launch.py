"""The whole robot in simulation.

Subsystems are listed in SUBSYSTEMS: each is a launch file
that is included when it is installed and its switch is on. Anything else can be tried without
editing this file through extra_launch:=/path/to/file.launch.py.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, LaunchConfigurationNotEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# (launch argument, package, launch file)
SUBSYSTEMS = [
    ("navigation", "rover_navigation", "navigation.launch.py"),
    ("perception", "rover_people", "people.launch.py"),
    ("autonomy", "rover_mission", "autonomy.launch.py"),
    ("heatmap", "rover_heatmap", "heatmap.launch.py"),
    ("zones", "rover_zones", "zones.launch.py"),
    ("history", "rover_history", "history.launch.py"),
    ("inventory", "rover_inventory", "inventory.launch.py"),
    ("diagnostics", "rover_diagnostics", "diagnostics.launch.py"),
    ("engineering", "rover_engineering", "engineering.launch.py"),
    ("notify", "rover_notify", "notify.launch.py"),
    ("schedule", "rover_schedule", "schedule.launch.py"),
    ("nightwatch", "rover_nightwatch", "nightwatch.launch.py"),
    ("lights", "rover_lights", "lights.launch.py"),
    ("lookout", "rover_lookout", "lookout.launch.py"),
    ("recording", "rover_replay", "replay.launch.py"),
    ("round", "rover_round", "round.launch.py"),
    ("blackbox", "rover_blackbox", "blackbox.launch.py"),
    ("teleop", "rover_teleop", "teleop.launch.py"),
    ("confidence", "rover_confidence", "confidence.launch.py"),
    ("order", "rover_order", "order.launch.py"),
    ("sweep", "rover_sweep", "sweep.launch.py"),
    ("bumper", "rover_bumper", "bumper.launch.py"),
    ("speech", "rover_voice", "voice.launch.py"),
    ("rosbridge", "rover_bringup", "rosbridge.launch.py"),
]


def include(path, **kwargs):
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path), **kwargs)


def share_launch(package, name):
    return str(Path(get_package_share_directory(package)) / "launch" / name)


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("headless", default_value="true", description="No Gazebo GUI"),
            DeclareLaunchArgument(
                "ground_truth",
                default_value="false",
                description="Bridge the true robot pose, for benchmarks only",
            ),
            DeclareLaunchArgument("people", default_value="true", description="Walking people"),
            DeclareLaunchArgument(
                "layout",
                default_value="warehouse",
                description="The hall: warehouse, or warehouse_large (2.3 times the floor)",
            ),
            DeclareLaunchArgument(
                "world_quality",
                default_value="low",
                choices=["low", "high"],
                description="high: textures, lights and shadows (needs a GPU)",
            ),
            DeclareLaunchArgument(
                "chase_view",
                default_value="false",
                description="A camera behind the robot, shown in the operator console only",
            ),
            DeclareLaunchArgument(
                "arm", default_value="false", description="An arm that delivers boxes from a table"
            ),
            DeclareLaunchArgument(
                "map3d", default_value="false", description="3D map from the depth camera"
            ),
            include(
                share_launch("rover_bringup", "map3d.launch.py"),
                condition=IfCondition(LaunchConfiguration("map3d")),
                launch_arguments={"use_sim_time": "true"}.items(),
            ),
            DeclareLaunchArgument(
                "kidnap_watch",
                default_value="false",
                description="Notice that the robot was moved and find it on its map again",
            ),
            include(
                share_launch("rover_relocalise", "relocalise.launch.py"),
                condition=IfCondition(LaunchConfiguration("kidnap_watch")),
                launch_arguments={"use_sim_time": "true"}.items(),
            ),
            DeclareLaunchArgument(
                "sensor_watch",
                default_value="false",
                description="Stop or slow down when a sensor goes silent",
            ),
            include(
                share_launch("rover_sensorwatch", "sensorwatch.launch.py"),
                condition=IfCondition(LaunchConfiguration("sensor_watch")),
                launch_arguments={"use_sim_time": "true"}.items(),
            ),
            DeclareLaunchArgument(
                "predict_people",
                default_value="false",
                description="Keep out of the way that walking people are about to take",
            ),
            DeclareLaunchArgument(
                "forget_traces",
                default_value="false",
                description="No traces of people in the depth camera's obstacles",
            ),
            DeclareLaunchArgument("rviz", default_value="false", description="RViz (rover_rviz)"),
            include(
                share_launch("rover_rviz", "rviz.launch.py"),
                condition=IfCondition(LaunchConfiguration("rviz")),
                launch_arguments={"use_sim_time": "true"}.items(),
            ),
            DeclareLaunchArgument("language", default_value="en", description="en or de"),
            DeclareLaunchArgument("extra_launch", default_value=""),
            DeclareLaunchArgument(
                "map", default_value="", description="Name of a saved map to start on (rover_maps)"
            ),
            Node(
                package="rover_maps",
                executable="maps",
                arguments=["load", LaunchConfiguration("map")],
                output="screen",
                condition=LaunchConfigurationNotEquals("map", ""),
            ),
            *[DeclareLaunchArgument(arg, default_value="true") for arg, _, _ in SUBSYSTEMS],
            include(share_launch("rover_gazebo", "sim.launch.py")),
            *[
                include(
                    share_launch(package, name),
                    condition=IfCondition(LaunchConfiguration(arg)),
                    launch_arguments={"use_sim_time": "true"}.items(),
                )
                for arg, package, name in SUBSYSTEMS
            ],
            include(
                share_launch("rover_arm", "arm.launch.py"),
                condition=IfCondition(LaunchConfiguration("arm")),
                launch_arguments={"use_sim_time": "true"}.items(),
            ),
            include(
                LaunchConfiguration("extra_launch"),
                condition=LaunchConfigurationNotEquals("extra_launch", ""),
            ),
        ]
    )
