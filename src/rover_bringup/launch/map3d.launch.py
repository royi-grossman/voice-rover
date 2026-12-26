"""A 3D map of what the depth camera sees, built by OctoMap. Off by default: it costs CPU.

The robot's own sensor only: /camera/points, placed in the map by the pose SLAM estimates.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

PARAMETERS = {
    "frame_id": "map",
    "base_frame_id": "base_footprint",
    "resolution": 0.1,  # m, edge of a voxel
    "sensor_model.max_range": 3.5,  # m; farther points are too coarse
    "point_cloud_min_z": 0.05,  # m, leaves the floor out
    "point_cloud_max_z": 2.5,
}


def generate_launch_description():
    sim_time = ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            Node(
                package="octomap_server",
                executable="octomap_server_node",
                name="octomap_server",
                output="screen",
                parameters=[PARAMETERS, {"use_sim_time": sim_time}],
                remappings=[("cloud_in", "/camera/points")],
            ),
        ]
    )
