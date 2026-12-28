"""Wheels and camera motor: starts their controllers, and the node that hands on velocities."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "odometry_topic",
                default_value="wheel/odometry",
                description="The simulator diverts it: its encoders are too good to be true",
            ),
            Node(
                package="controller_manager",
                executable="spawner",
                output="screen",
                arguments=[
                    "joint_state_broadcaster",
                    "wheel_controller",
                    "head_controller",
                    "--controller-manager-timeout",
                    "120",
                    # The simulator can stand still for seconds while it loads.
                    "--switch-timeout",
                    "60",
                    # An answer that comes late counts as a failure, and asking again as an error.
                    "--service-call-timeout",
                    "60",
                    "--controller-ros-args",
                    ["-r ~/odom:=", LaunchConfiguration("odometry_topic")],
                ],
            ),
            Node(package="rover_base", executable="command_stamper", output="screen"),
        ]
    )
