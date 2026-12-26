"""rosbridge for the operator console.

Anything that can open the port can drive the robot, so it listens on localhost only unless told
otherwise. In a container it has to listen on all interfaces (ROSBRIDGE_ADDRESS=0.0.0.0, set in
compose.yaml), and there the port is published on the host's localhost only.

A web page open in a local browser can reach the port as well, so rosbridge allows only the
console's topics and no services or actions: the microphone topic can be published, not read.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# What the console uses (console/src/ros/types.ts); console/tests compares the two.
PUBLISHED_TOPICS = [
    "/record/request",
    "/sim/place_box",
    "/teleop/wish",
    "/voice/audio_in",
    "/voice/command",
    "/voice/text_in",
    "/zones/request",
]
SUBSCRIBED_TOPICS = [
    "/arm/state",
    "/arm/view",
    "/battery_state",
    "/camera/image_raw/compressed",
    "/detections",
    "/engineering/view",
    "/film/chase_view/compressed",
    "/heatmap/moving",
    "/heatmap/robot",
    "/history/list",
    "/inventory/found",
    "/inventory/list",
    "/diagnostics_agg",
    "/local_costmap/costmap",
    "/lookout/report",
    "/map",
    "/map_updates",
    "/mission/status",
    "/octomap_point_cloud_centers",
    "/night_patrol/report",
    "/people/tracks",
    "/places",
    "/plan",
    "/record/status",
    "/scan",
    "/sim/boxes",
    "/tf",
    "/tf_static",
    "/voice/audio_out",
    "/voice/command",
    "/voice/say",
    "/voice/spoken",
    "/voice/transcript",
    "/zones/list",
]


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
                        # rosbridge reads each of these as one string: "['/a', '/b']".
                        "topics_pub_glob": str(PUBLISHED_TOPICS),
                        "topics_sub_glob": str(SUBSCRIBED_TOPICS),
                        "services_glob": "[]",
                        "actions_glob": "[]",
                    }
                ],
            ),
        ]
    )
