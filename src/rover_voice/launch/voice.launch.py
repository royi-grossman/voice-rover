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
        DeclareLaunchArgument("whisper_model", default_value="base.en"),
        DeclareLaunchArgument("voice", default_value="en_US-ljspeech-medium"),
    ]
    parameters = {
        "stt_node": {"whisper_model": LaunchConfiguration("whisper_model")},
        "intent_node": {},
        "stop_node": {},
        "tts_node": {"voice": LaunchConfiguration("voice")},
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
