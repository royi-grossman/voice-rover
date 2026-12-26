"""Speech to text, intent parsing and speech synthesis."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    sim_time = ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)
    arguments = [
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("language", default_value="en", description="en or de"),
        DeclareLaunchArgument("recogniser", default_value=""),
        DeclareLaunchArgument("voice", default_value="en_US-ljspeech-medium"),
    ]
    language = LaunchConfiguration("language")
    parameters = {
        "stt_node": {"language": language, "recogniser": LaunchConfiguration("recogniser")},
        "intent_node": {"language": language},
        "stop_node": {},
        "tts_node": {"language": language, "voice": LaunchConfiguration("voice")},
    }
    nodes = [
        Node(
            package="rover_voice",
            executable=name,
            output="screen",
            parameters=[{"use_sim_time": sim_time, **extra}],
        )
        for name, extra in parameters.items()
    ]
    return LaunchDescription(arguments + nodes)
