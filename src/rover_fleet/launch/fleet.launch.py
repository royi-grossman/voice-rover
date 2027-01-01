"""Several robots in one hall, each with its own sensors, SLAM, Nav2 and mission in a namespace.

    ros2 launch rover_fleet fleet.launch.py layout:=warehouse_large

Every robot runs the launch files a single one uses. Two things are done for a whole group at once:
topics that are absolute somewhere in the configuration (/scan, /tf) are remapped into the
namespace, and the parameter files, whose keys are plain node names, are written out once more under
the namespace.

    ros2 launch rover_fleet fleet.launch.py map:=none

starts them in a building nobody knows. They explore it together, and rover_fleet_map makes one map
of theirs. Their odometry starts where they stand to each other, so all maps begin in one frame.
"""

import math
import tarfile
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
    SetLaunchConfiguration,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace, SetParametersFromFile, SetRemap
from launch_ros.parameter_descriptions import ParameterValue

from rover_fleet.orders import spoken_name
from rover_gazebo import layout as layout_lib
from rover_gazebo import world_gen

OUT = Path("/tmp/rover_fleet")
SIM_TIME = {"use_sim_time": True}
# Seconds. From the third robot on they start one by one: with 126 programs at once on 4 cores a
# message got lost, and the simulator waited for ever for the description of a robot.
ROBOT_AFTER_ROBOT = 60.0
# What may make the simulation faster, to be measured one at a time (`savings`). Off by default.
SAVINGS = {
    "fixed_boxes": "No box can move",
    "simulator_first": "The simulator at the priority of the other programs, not behind them",
    "nav2_together": "Nav2 of a robot in one program",
    "slow_cameras": "Colour and depth pictures at 5 instead of 10 Hz",
}
# Named with a leading slash by somebody: a namespace alone does not move them.
ABSOLUTE = (
    "/tf", "/tf_static", "/scan", "/lidar_front/points",
    "/lidar_rear/points", "/map",
    "/map_metadata", "/camera/image_raw",
    "/camera/camera_info", "/camera/points", "/odometry/filtered",
    "/diagnostics", "/diagnostics/ekf", "/speed_limit",
    "/zones/keepout_info", "/zones/slow_info", "/neighbours/planner_info",
    "/neighbours/controller_info", "/traffic/closed_info", "/traffic/closed_info",
)  # fmt: skip
SHOWN = (
    "/battery_state", "/camera/image_raw/compressed", "/map", "/map_updates", "/mission/status",
    "/plan", "/scan", "/tf", "/tf_static",
)  # fmt: skip
CONFIGS = (
    ("rover_navigation", ("nav2.yaml", "docking.yaml", "ekf.yaml", "slam.yaml")),
    ("rover_explore", ("explorer.yaml",)),
    ("rover_places", ("apriltag.yaml", "places.yaml")),
    ("rover_mission", ("mission.yaml",)),
    ("rover_people", ("people.yaml",)),
)


def share(package: str) -> Path:
    return Path(get_package_share_directory(package))


def include(package: str, name: str, **arguments) -> IncludeLaunchDescription:
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share(package) / "launch" / name)),
        launch_arguments={"use_sim_time": "true", **arguments}.items(),
    )


def mind_the_others(nodes: dict) -> None:
    """Adds what the neighbours node publishes to the costmaps and the collision monitor."""
    for costmap, kind in (("global_costmap", "planner"), ("local_costmap", "controller")):
        parameters = nodes[costmap][costmap]["ros__parameters"]
        parameters["filters"].append("neighbour_filter")
        parameters["neighbour_filter"] = {
            "plugin": "nav2_costmap_2d::KeepoutFilter",
            "filter_info_topic": f"/neighbours/{kind}_info",
        }
    planner = nodes["global_costmap"]["global_costmap"]["ros__parameters"]
    planner["filters"].append("closed_aisle_filter")
    planner["closed_aisle_filter"] = {
        "plugin": "nav2_costmap_2d::KeepoutFilter",
        "filter_info_topic": "/traffic/closed_info",
    }
    monitor = nodes["collision_monitor"]["ros__parameters"]
    monitor["observation_sources"].append("neighbours")
    monitor["neighbours"] = {
        "type": "pointcloud",
        "topic": "neighbours/points",
        "min_height": 0.04,
        "max_height": 0.6,
        "source_timeout": 0.0,  # one that says nothing any more must not stop this one
    }


def explore_together(nodes: dict, robot: str, start: dict, first: dict | None) -> None:
    """The explorer minds the others. Without a saved map, `first` is where the first robot starts:
    its map frame is the common one, and everybody drives by what all have seen."""
    explorer = nodes["explorer"]["ros__parameters"]
    explorer["robot"] = robot
    if first is None:
        return
    explorer["map_topic"] = "fleet/map"
    planner = nodes["global_costmap"]["global_costmap"]["ros__parameters"]
    # Absolute: the costmap would look for it in its own namespace.
    planner["static_layer"]["map_topic"] = f"/{robot}/fleet/map"
    dx, dy = start["x"] - first["x"], start["y"] - first["y"]
    c, s = math.cos(first["yaw"]), math.sin(first["yaw"])
    pose = [c * dx + s * dy, c * dy - s * dx, 0.0, 0.0, 0.0, start["yaw"] - first["yaw"]]
    nodes["ekf_filter_node"]["ros__parameters"]["initial_state"] = [*pose, *[0.0] * 9]


def namespaced_parameters(robot: str, start: dict, first: dict | None) -> str:
    """One file with the parameters of every node of the stack, under the robot's namespace."""
    nodes = {}
    for package, files in CONFIGS:
        for file in files:
            nodes |= yaml.safe_load((share(package) / "config" / file).read_text())
    mind_the_others(nodes)
    explore_together(nodes, robot, start, first)
    nodes["mission"]["ros__parameters"]["fleet_command_topic"] = "/voice/command"
    path = OUT / f"{robot}.yaml"
    path.write_text(yaml.safe_dump({robot: nodes}))
    return str(path)


def bridge_file(robot: str, truth: bool) -> str:
    """The bridge of a single robot, its simulator topics under the prefix, without the clock."""
    config = share("rover_gazebo") / "config"
    topics = yaml.safe_load((config / "bridge.yaml").read_text())
    if truth:
        topics += yaml.safe_load((config / "bridge_ground_truth.yaml").read_text())
    topics = [t for t in topics if "clock" not in t["ros_topic_name"]]
    for topic in topics:
        topic["gz_topic_name"] = f"/{robot}{topic['gz_topic_name']}"
    path = OUT / f"{robot}_bridge.yaml"
    path.write_text(yaml.safe_dump(topics))
    return str(path)


def map_folder(name: str) -> Path:
    """Where the saved map `name` is: in out/maps, else unpacked from the ones of this package. Or
    `name` is the path of its folder."""
    if Path(name).is_absolute() and Path(name).is_dir():
        return Path(name).parent
    saved = Path("out/maps").resolve()
    packed = share("rover_fleet") / "maps" / f"{name}.tar.xz"
    if (saved / name).is_dir():
        return saved
    if not packed.is_file():
        raise FileNotFoundError(f"there is no saved map {name}: save one with rover_maps")
    with tarfile.open(packed) as archive:
        archive.extractall(OUT / "maps", filter="data")
    return OUT / "maps"


def one_robot(
    robot: str, start: dict, number: int, layout_file: str, truth: bool, seed: int, others, maps,
    first: dict | None, savings,
):  # fmt: skip
    xacro = share("rover_description") / "urdf/rover.urdf.xacro"
    description = Command(
        ["xacro ", str(xacro), f" ground_truth:={str(truth).lower()} sim_prefix:={robot}/ ",
         f"camera_rate:={5 if 'slow_cameras' in savings else 10} ",
         "world_quality:=", LaunchConfiguration("world_quality")]
    )  # fmt: skip
    body = f"rover_{number}"
    driver = share("rover_gazebo") / "config"
    return GroupAction(
        [
            PushRosNamespace(robot),
            # Here lies the lock that lets only one program at a time start controllers. With more
            # than two robots who waits for the others too long gives up, so each has its own.
            *(
                [SetEnvironmentVariable("ROS_HOME", str(Path.home() / ".ros" / robot))]
                if len(others) > 1
                else []
            ),
            *[SetRemap(topic, f"/{robot}{topic}") for topic in ABSOLUTE],
            SetParametersFromFile(namespaced_parameters(robot, start, first)),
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
            include("rover_base", "base.launch.py", odometry_topic="sim/wheel_odometry"),
            include("rover_sensors", "sensors.launch.py"),
            Node(
                package="rover_gazebo",
                executable="battery",
                parameters=[
                    SIM_TIME, str(driver / "battery.yaml"), {"layout": layout_file, "model": body}
                ],
            ),
            include(
                "rover_navigation",
                "navigation.launch.py",
                one_process=str("nav2_together" in savings).lower(),
            ),
            include("rover_mission", "autonomy.launch.py"),
            Node(
                package="rover_fleet",
                executable="neighbours",
                parameters=[SIM_TIME, {"others": others or [""]}],
            ),
            *[
                Node(
                    package="rover_maps",
                    executable="maps",
                    arguments=["--folder", folder, "load", name],
                    output="screen",
                )
                for folder, name in maps
            ],
        ]
    )  # fmt: skip


def later(number: int, robot: GroupAction) -> GroupAction | TimerAction:
    """The first two robots start at once, without a timer: as the fleet was tested."""
    if number <= 2:
        return robot
    return TimerAction(period=ROBOT_AFTER_ROBOT * (number - 2), actions=[robot])


def setup(context):
    def value(name: str) -> str:
        return LaunchConfiguration(name).perform(context)

    OUT.mkdir(exist_ok=True)
    layout_file = layout_lib.find(value("layout"), share("rover_gazebo"))
    hall = layout_file.stem  # a changed copy of a layout keeps its name, and so its robots and map
    layout = layout_lib.load(layout_file)
    robots = yaml.safe_load((share("rover_fleet") / "config/fleet.yaml").read_text())[hall]
    robots = dict(list(robots.items())[: int(value("robots"))])
    people = value("people").lower() == "true"
    savings = value("savings").split()
    if wrong := set(savings) - set(SAVINGS):
        raise ValueError(f"no such saving: {wrong}. There are {', '.join(SAVINGS)}")
    world = world_gen.generate(
        layout,
        Path("/tmp/rover_world"),
        people=people,
        quality=value("world_quality"),
        cameras_wanted=(),
        share=share("rover_gazebo"),
        arm=value("boxes").lower() == "true",
        fixed_items="fixed_boxes" in savings,
    )
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share("ros_gz_sim") / "launch/gz_sim.launch.py")),
        launch_arguments={
            "gz_args": f"-s -r --headless-rendering {world}",
            "on_exit_shutdown": "true",
        }.items(),
    )
    unknown = value("map") == "none"
    saved = value("map") or hall
    maps = [] if unknown else [(str(map_folder(saved)), Path(saved).name)]
    behind = [] if "simulator_first" in savings else ["nice -n 10"]
    actions = [
        GroupAction([*[SetLaunchConfiguration("launch-prefix", b) for b in behind], gazebo]),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            name="clock_bridge",
            arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
            remappings=[("/clock", "/sim/clock")],
        ),
        # Four of five clock messages are dropped, as in sim.launch.py.
        Node(
            package="topic_tools",
            executable="drop",
            name="clock",
            arguments=["sim/clock", "4", "5", "clock"],
        ),
        *[
            later(
                number,
                one_robot(
                    robot,
                    start,
                    number,
                    str(layout_file),
                    value("ground_truth").lower() == "true",
                    int(value("seed")),
                    [name for name in robots if name != robot],
                    maps,
                    next(iter(robots.values())) if unknown else None,
                    savings,
                ),
            )
            for number, (robot, start) in enumerate(robots.items(), start=1)
        ],
    ]
    names = {"robots": list(robots)}
    explore = {"explore": unknown}
    look_ahead = {"look_ahead": float(value("look_ahead"))}
    look_ahead["map"] = "".join(str(Path(folder) / name) for folder, name in maps)
    parts = [("dispatcher", (explore,)), ("traffic", (explore, look_ahead))]
    if unknown:
        keep = value("keep_parts").lower() == "true"
        parts.append(("survey", ({"folder": value("save_as"), "keep_parts": keep},)))
    actions.append(
        Node(
            package="rover_fleet_map",
            executable="fleet_map",
            output="screen",
            respawn=True,  # every map comes again to a new one
            parameters=[SIM_TIME, names],
        )
    )
    for executable, extra in parts:
        actions.append(
            Node(
                package="rover_fleet",
                executable=executable,
                output="screen",
                parameters=[SIM_TIME, names, *extra],
            )
        )
    if value("speech").lower() == "true":
        # One microphone and one voice for all. The dispatcher takes the place of the intent node.
        for executable in ("stt_node", "stop_node", "tts_node"):
            words = {"extra_words": [spoken_name(robot) for robot in robots]}
            actions.append(
                Node(
                    package="rover_voice",
                    executable=executable,
                    output="screen",
                    parameters=[words] if executable == "stt_node" else [],
                )
            )
    # The console shows what one robot sees. What is said goes to all of them.
    view = value("view")
    actions.append(
        GroupAction(
            [
                *[SetRemap(topic, f"/{view}{topic}") for topic in SHOWN],
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        str(share("rover_bringup") / "launch/rosbridge.launch.py")
                    )
                ),
            ],
            condition=IfCondition(LaunchConfiguration("rosbridge")),
        )
    )
    if people:
        actions.append(
            Node(package="rover_gazebo", executable="people_driver", arguments=[str(layout_file)])
        )
    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument("layout", default_value="warehouse_large"),
            DeclareLaunchArgument(
                "look_ahead", default_value="2.0", description="m before an aisle to ask for it"
            ),
            DeclareLaunchArgument(
                "robots", default_value="2", description="1 or 2; to measure up to 4"
            ),
            DeclareLaunchArgument(
                "map",
                default_value="",
                description="A saved map or its path, else ours; none: explore",
            ),
            DeclareLaunchArgument(
                "save_as", default_value="out/maps/fleet", description="Where the map goes then"
            ),
            DeclareLaunchArgument(
                "keep_parts", default_value="false", description="Also the map each robot has made"
            ),
            DeclareLaunchArgument(
                "rosbridge", default_value="false", description="For the console"
            ),
            DeclareLaunchArgument("view", default_value="robot_1", description="In the console"),
            DeclareLaunchArgument("speech", default_value="false", description="Voice nodes"),
            DeclareLaunchArgument("people", default_value="true", description="Walking people"),
            DeclareLaunchArgument(
                "boxes", default_value="false", description="Tables and boxes of the layout"
            ),
            DeclareLaunchArgument(
                "savings", default_value="", description=f"To measure, any of {', '.join(SAVINGS)}"
            ),
            DeclareLaunchArgument("world_quality", default_value="low", choices=["low", "high"]),
            DeclareLaunchArgument("ground_truth", default_value="false", description="Benchmarks"),
            DeclareLaunchArgument("seed", default_value="1", description="Odometry and IMU noise"),
            OpaqueFunction(function=setup),
        ]
    )
