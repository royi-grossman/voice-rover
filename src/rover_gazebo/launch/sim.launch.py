"""Gazebo with the warehouse, the robot, the walking people and the ROS bridge."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetLaunchConfiguration,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from rover_gazebo import cameras, world_gen
from rover_gazebo import layout as layout_lib

SHARE = Path(get_package_share_directory("rover_gazebo"))


def setup(context):
    layout_file = str(layout_lib.find(LaunchConfiguration("layout").perform(context), SHARE))
    layout = layout_lib.load(layout_file)
    people = LaunchConfiguration("people").perform(context).lower() == "true"
    headless = LaunchConfiguration("headless").perform(context).lower() == "true"
    quality = LaunchConfiguration("world_quality").perform(context).lower()
    arm = LaunchConfiguration("arm").perform(context).lower() == "true"
    film = LaunchConfiguration("film").perform(context).lower() == "true"
    chase_view = LaunchConfiguration("chase_view").perform(context).lower() == "true"
    film_settings = cameras.load(SHARE / "config/film.yaml")
    wanted = ()
    if film:
        wanted = cameras.names(film_settings, LaunchConfiguration("film_cameras").perform(context))
    if chase_view:
        wanted += (cameras.LIVE,)
    world = world_gen.generate(
        layout,
        Path("/tmp/rover_world"),
        people=people,
        quality=quality,
        cameras_wanted=wanted,
        share=SHARE,
        arm=arm,
    )

    flags = "-s -r --headless-rendering" if headless else "-r"
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(Path(get_package_share_directory("ros_gz_sim")) / "launch" / "gz_sim.launch.py")
        ),
        launch_arguments={"gz_args": f"{flags} {world}", "on_exit_shutdown": "true"}.items(),
    )

    xacro_file = Path(get_package_share_directory("rover_description")) / "urdf/rover.urdf.xacro"
    description = ParameterValue(
        Command(
            [
                "xacro ",
                str(xacro_file),
                " ground_truth:=",
                LaunchConfiguration("ground_truth"),
                f" world_quality:={quality} arm:={str(arm).lower()}",
                f" controllers_extra:={SHARE / 'config/controllers_sim.yaml'}",
            ]
        ),
        value_type=str,
    )
    sim_time = {"use_sim_time": True}
    start = layout["start"]

    nodes = [
        # The simulator takes every core it can get; speech recognition and control must not wait
        # for it. When the CPU is short, simulated time slows down instead.
        GroupAction([SetLaunchConfiguration("launch-prefix", "nice -n 10"), gazebo]),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[sim_time, {"robot_description": description}],
        ),
        Node(
            package="ros_gz_sim",
            executable="create",
            arguments=[
                "-name",
                "rover",
                "-topic",
                "robot_description",
                "-x",
                str(start["x"]),
                "-y",
                str(start["y"]),
                "-z",
                "0.01",
                "-Y",
                str(start["yaw"]),
            ],
        ),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            name="bridge",
            parameters=[sim_time, {"config_file": str(SHARE / "config/bridge.yaml")}],
        ),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            name="ground_truth_bridge",
            parameters=[sim_time, {"config_file": str(SHARE / "config/bridge_ground_truth.yaml")}],
            condition=IfCondition(LaunchConfiguration("ground_truth")),
        ),
        # Gazebo tells the time on every step, 250 times a second. Every node listens, and a Python
        # node spends a tenth of a CPU core on it: four of five messages are dropped. 20 ms is less
        # than the shortest period of any timer.
        Node(
            package="topic_tools",
            executable="drop",
            name="clock",
            arguments=["sim/clock", "4", "5", "clock"],
        ),
        # image_transport publisher, so that compressed topics exist for the console.
        Node(
            package="ros_gz_image",
            executable="image_bridge",
            arguments=["/camera/image_raw"],
            parameters=[sim_time],
        ),
        # The lamps of the robot: the driver of its LED strips, in the simulator.
        Node(package="rover_gazebo", executable="lamps", output="screen"),
        Node(
            package="rover_gazebo",
            executable="sensor_model",
            parameters=[sim_time, {"seed": int(LaunchConfiguration("seed").perform(context))}],
        ),
        Node(
            package="rover_gazebo",
            executable="battery",
            parameters=[
                sim_time,
                str(SHARE / "config/battery.yaml"),
                {
                    "layout": layout_file,
                    "level": ParameterValue(LaunchConfiguration("battery_level"), value_type=float),
                },
            ],
        ),
    ]
    nodes.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(Path(get_package_share_directory("rover_base")) / "launch/base.launch.py")
            ),
            # Exact, which no real robot is: sensor_model makes wheel/odometry of it.
            launch_arguments={"odometry_topic": "sim/wheel_odometry"}.items(),
        )
    )
    nodes.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(Path(get_package_share_directory("rover_sensors")) / "launch/sensors.launch.py")
            )
        )
    )
    if people:
        nodes.append(
            Node(package="rover_gazebo", executable="people_driver", arguments=[layout_file])
        )
        if quality == "high":
            nodes.append(
                Node(package="rover_gazebo", executable="figures", arguments=[layout_file])
            )
    if arm:
        # Somebody at the pick-up table, told what to do from the console.
        nodes.append(
            Node(
                package="rover_gazebo",
                executable="box_placer",
                output="screen",
                arguments=[layout_file],
            )
        )
    if wanted:
        # Film equipment, outside the robot's software: images under /film/.
        nodes.append(
            Node(
                package="ros_gz_image",
                executable="image_bridge",
                name="film_bridge",
                arguments=[f"/film/{name}" for name in wanted],
                parameters=[
                    sim_time,
                    {
                        f"film.{cameras.LIVE}.compressed.jpeg_quality": film_settings["live"][
                            "image"
                        ]["jpeg_quality"]
                    },
                ],
            )
        )
        nodes += [
            Node(
                package="rover_gazebo",
                executable="film_chase",
                name=f"film_{name}",
                arguments=[layout_file, "--camera", name],
            )
            for name in ("chase", cameras.LIVE)
            if name in wanted
        ]
    return nodes


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("headless", default_value="true", description="No Gazebo GUI"),
            DeclareLaunchArgument(
                "ground_truth", default_value="false", description="Benchmarks only"
            ),
            DeclareLaunchArgument("people", default_value="true"),
            DeclareLaunchArgument("arm", default_value="false", description="Arm, table, boxes"),
            DeclareLaunchArgument(
                "world_quality",
                default_value="low",
                choices=["low", "high"],
                description="high: meshes, lights and shadows (needs a GPU); same for the sensors",
            ),
            DeclareLaunchArgument("film", default_value="false", description="Video cameras"),
            DeclareLaunchArgument(
                "film_cameras",
                default_value="all",
                description="Comma-separated names of config/film.yaml, or all",
            ),
            DeclareLaunchArgument(
                "chase_view",
                default_value="false",
                description="A light camera behind the robot, for the operator console",
            ),
            DeclareLaunchArgument(
                "battery_level", default_value="1.0", description="Charge at the start, 0 to 1"
            ),
            DeclareLaunchArgument("seed", default_value="1", description="Odometry and IMU noise"),
            DeclareLaunchArgument(
                "layout",
                default_value="warehouse",
                description="warehouse, warehouse_large or the path of another layout file",
            ),
            OpaqueFunction(function=setup),
        ]
    )
