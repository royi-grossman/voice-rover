"""Several robots in one hall, each with its own sensors, SLAM, Nav2 and mission in its own namespace.

    ros2 launch rover_fleet fleet.launch.py layout:=warehouse_large

Every robot runs the launch files a single one uses. Two things are done for a whole group at once:
topics that are absolute somewhere in the configuration (/scan, /tf) are remapped into the
namespace, and the parameter files, whose keys are plain node names, are written out once more under
the namespace.
"""

from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetLaunchConfiguration,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace, SetParametersFromFile, SetRemap
from launch_ros.parameter_descriptions import ParameterValue

from rover_gazebo import layout as layout_lib
from rover_gazebo import world_gen

OUT = Path("/tmp/rover_fleet")
SIM_TIME = {"use_sim_time": True}
# Named with a leading slash by somebody: a namespace alone does not move them.
ABSOLUTE = (
    "/tf", "/tf_static", "/scan", "/map", "/map_metadata", "/camera/image_raw", "/camera/camera_info",
    "/camera/points", "/odometry/filtered", "/diagnostics", "/diagnostics/ekf", "/speed_limit",
    "/zones/keepout_info", "/zones/slow_info",
)  # fmt: skip
CONFIGS = (
    ("rover_navigation", ("nav2.yaml", "docking.yaml", "ekf.yaml", "slam.yaml")),
    ("rover_explore", ("explorer.yaml",)),
    ("rover_places", ("apriltag.yaml", "places.yaml")),
    ("rover_mission", ("mission.yaml",)),
    ("rover_people", ("people.yaml",)),
)
STACK = (
    ("rover_navigation", "navigation.launch.py"),
    ("rover_mission", "autonomy.launch.py"),
)


def share(package: str) -> Path:
    return Path(get_package_share_directory(package))


def include(package: str, name: str, **arguments) -> IncludeLaunchDescription:
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share(package) / "launch" / name)),
        launch_arguments={"use_sim_time": "true", **arguments}.items(),
    )


def namespaced_parameters(robot: str) -> str:
    """One file with the parameters of every node of the stack, under the robot's namespace."""
    nodes = {}
    for package, files in CONFIGS:
        for file in files:
            nodes |= yaml.safe_load((share(package) / "config" / file).read_text())
    path = OUT / f"{robot}.yaml"
    path.write_text(yaml.safe_dump({robot: nodes}))
    return str(path)


def bridge_file(robot: str, truth: bool) -> str:
    """The bridge of a single robot with its simulator topics under the prefix, without the clock."""
    config = share("rover_gazebo") / "config"
    topics = yaml.safe_load((config / "bridge.yaml").read_text())
    if truth:
        topics += yaml.safe_load((config / "bridge_ground_truth.yaml").read_text())
    topics = [t for t in topics if t["ros_topic_name"] != "clock"]
    for topic in topics:
        topic["gz_topic_name"] = f"/{robot}{topic['gz_topic_name']}"
    path = OUT / f"{robot}_bridge.yaml"
    path.write_text(yaml.safe_dump(topics))
    return str(path)


def one_robot(robot: str, start: dict, number: int, layout_file: str, truth: bool, seed: int):
    xacro = share("rover_description") / "urdf/rover.urdf.xacro"
    description = Command(
        ["xacro ", str(xacro), f" ground_truth:={str(truth).lower()} sim_prefix:={robot}/ ",
         "world_quality:=", LaunchConfiguration("world_quality")]
    )  # fmt: skip
    body = f"rover_{number}"
    driver = share("rover_gazebo") / "config"
    return GroupAction(
        [
            PushRosNamespace(robot),
            *[SetRemap(topic, f"/{robot}{topic}") for topic in ABSOLUTE],
            SetParametersFromFile(namespaced_parameters(robot)),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                parameters=[
                    SIM_TIME,
                    {"robot_description": ParameterValue(description, value_type=str)},
                ],
            ),
            Node(
                package="ros_gz_sim",
                executable="create",
                arguments=["-name", body, "-topic", "robot_description", "-z", "0.01",
                           "-x", str(start["x"]), "-y", str(start["y"]), "-Y", str(start["yaw"])],
            ),
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                name="bridge",
                parameters=[SIM_TIME, {"config_file": bridge_file(robot, truth)}],
            ),
            Node(
                package="ros_gz_image",
                executable="image_bridge",
                arguments=[f"/{robot}/camera/image_raw"],
                parameters=[SIM_TIME],
            ),
            Node(
                package="rover_gazebo",
                executable="sensor_model",
                parameters=[SIM_TIME, {"seed": seed + 100 * (number - 1)}],
            ),
            Node(
                package="rover_gazebo", executable="motor_drive", arguments=["--prefix", f"{robot}/"]
            ),
            Node(
                package="rover_gazebo",
                executable="battery",
                parameters=[
                    SIM_TIME, str(driver / "battery.yaml"), {"layout": layout_file, "model": body}
                ],
            ),
            *[include(package, name) for package, name in STACK],
        ]
    )  # fmt: skip


def setup(context):
    def value(name: str) -> str:
        return LaunchConfiguration(name).perform(context)

    OUT.mkdir(exist_ok=True)
    hall = value("layout")
    layout_file = layout_lib.find(hall, share("rover_gazebo"))
    layout = layout_lib.load(layout_file)
    robots = yaml.safe_load((share("rover_fleet") / "config/fleet.yaml").read_text())[hall]
    robots = dict(list(robots.items())[: int(value("robots"))])
    people = value("people").lower() == "true"
    world = world_gen.generate(
        layout,
        Path("/tmp/rover_world"),
        people=people,
        quality=value("world_quality"),
        cameras_wanted=(),
        share=share("rover_gazebo"),
    )
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share("ros_gz_sim") / "launch/gz_sim.launch.py")),
        launch_arguments={
            "gz_args": f"-s -r --headless-rendering {world}",
            "on_exit_shutdown": "true",
        }.items(),
    )
    actions = [
        GroupAction([SetLaunchConfiguration("launch-prefix", "nice -n 10"), gazebo]),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            name="clock_bridge",
            arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
        ),
        *[
            one_robot(
                robot,
                start,
                number,
                str(layout_file),
                value("ground_truth").lower() == "true",
                int(value("seed")),
            )
            for number, (robot, start) in enumerate(robots.items(), start=1)
        ],
    ]
    if people:
        actions.append(
            Node(package="rover_gazebo", executable="people_driver", arguments=[str(layout_file)])
        )
    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument("layout", default_value="warehouse_large"),
            DeclareLaunchArgument("robots", default_value="2", description="How many, 1 or 2"),
            DeclareLaunchArgument("people", default_value="true", description="Walking people"),
            DeclareLaunchArgument("world_quality", default_value="low", choices=["low", "high"]),
            DeclareLaunchArgument("ground_truth", default_value="false", description="Benchmarks"),
            DeclareLaunchArgument("seed", default_value="1", description="Odometry and IMU noise"),
            OpaqueFunction(function=setup),
        ]
    )
