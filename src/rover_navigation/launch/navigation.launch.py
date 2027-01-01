"""EKF, online SLAM and Nav2. Starts with no map."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from nav2_common.launch import RewrittenYaml

SHARE = Path(get_package_share_directory("rover_navigation"))

# Velocity commands flow controller/behaviours -> smoother -> collision monitor -> robot.
NAV2_NODES = [
    ("nav2_controller", "controller_server", [("cmd_vel", "cmd_vel_nav")]),
    ("nav2_planner", "planner_server", []),
    ("nav2_behaviors", "behavior_server", [("cmd_vel", "cmd_vel_nav")]),
    ("nav2_bt_navigator", "bt_navigator", []),
    ("nav2_velocity_smoother", "velocity_smoother", [("cmd_vel", "cmd_vel_nav")]),
    ("nav2_collision_monitor", "collision_monitor", []),
    ("opennav_docking", "docking_server", [("cmd_vel", "cmd_vel_nav")]),
]
# Nav2 wants a full path, which the yaml file cannot give.
TREE = {"default_nav_to_pose_bt_xml": str(SHARE / "behavior_trees/navigate.xml")}
EXECUTABLES = {"docking_server": "opennav_docking"}  # everywhere else they are the same
PLUGINS = {
    "controller_server": "nav2_controller::ControllerServer",
    "planner_server": "nav2_planner::PlannerServer",
    "behavior_server": "behavior_server::BehaviorServer",
    "bt_navigator": "nav2_bt_navigator::BtNavigator",
    "velocity_smoother": "nav2_velocity_smoother::VelocitySmoother",
    "collision_monitor": "nav2_collision_monitor::CollisionMonitor",
    "docking_server": "opennav_docking::DockingServer",
}


def nav2_parameters() -> RewrittenYaml:
    """nav2.yaml with what the launch arguments say about people."""
    return RewrittenYaml(
        source_file=str(SHARE / "config/nav2.yaml"),
        param_rewrites={
            f"{costmap}.ros__parameters.{name}": LaunchConfiguration(argument)
            for costmap in ("local_costmap.local_costmap", "global_costmap.global_costmap")
            for name, argument in (
                ("people_layer.enabled", "predict_people"),
                ("voxel_layer.forget_traces", "forget_traces"),
            )
        },
        convert_types=True,
    )


def generate_launch_description():
    sim_time = {"use_sim_time": LaunchConfiguration("use_sim_time")}
    params = [
        nav2_parameters(),
        str(SHARE / "config/docking.yaml"),
        sim_time,
    ]
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(Path(get_package_share_directory("slam_toolbox")) / "launch/online_async_launch.py")
        ),
        launch_arguments={
            "slam_params_file": str(SHARE / "config/slam.yaml"),
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            # Left alone, this file activates SLAM when it hears that it is configured. With two
            # robots starting at once that message was lost, and one robot never had a map.
            "autostart": "false",
        }.items(),
    )
    slam_lifecycle = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_slam",
        # SLAM sends no heartbeat (bond) of its own.
        parameters=[
            sim_time,
            {"autostart": True, "node_names": ["slam_toolbox"], "bond_timeout": 0.0},
        ],
        output="screen",
    )
    gyro_bias = Node(package="rover_navigation", executable="gyro_bias", output="screen")
    # Keeps pallets and cartons in the costmaps once the camera has lost them.
    low_things = Node(
        package="rover_navigation",
        executable="low_things",
        parameters=[sim_time],
        output="screen",
    )
    ekf = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        parameters=[str(SHARE / "config/ekf.yaml"), sim_time],
        # Its own frequency check reports "no events" although the topic arrives. Kept off
        # /diagnostics, where rover_diagnostics counts the messages itself.
        remappings=[("/diagnostics", "/diagnostics/ekf")],
    )
    nav2 = [
        Node(
            package=package,
            executable=EXECUTABLES.get(name, name),
            name=name,
            parameters=[*params, TREE] if name == "bt_navigator" else params,
            remappings=remappings,
            output="screen",
            condition=UnlessCondition(LaunchConfiguration("one_process")),
        )
        for package, name, remappings in NAV2_NODES
    ]
    together = ComposableNodeContainer(
        package="rclcpp_components",
        executable="component_container_isolated",
        name="nav2_container",
        namespace="",
        parameters=params,  # the costmaps are nodes of their own and read them from here
        composable_node_descriptions=[
            ComposableNode(
                package=package,
                plugin=PLUGINS[name],
                name=name,
                parameters=[*params, TREE] if name == "bt_navigator" else params,
                remappings=remappings,
            )
            for package, name, remappings in NAV2_NODES
        ],
        output="screen",
        condition=IfCondition(LaunchConfiguration("one_process")),
    )
    lifecycle = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_navigation",
        parameters=[
            sim_time,
            {
                "autostart": True,
                "node_names": [name for _, name, _ in NAV2_NODES],
                # Real time, 4 s by default: a simulator that takes the whole computer kept a
                # healthy collision monitor silent for that long, and navigation shut down. If one
                # of them is really gone, no commands arrive and the wheels brake after 0.5 s.
                "bond_timeout": 10.0,
            },
        ],
        output="screen",
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("predict_people", default_value="false"),
            DeclareLaunchArgument("forget_traces", default_value="true"),
            DeclareLaunchArgument(
                "one_process", default_value="false", description="All of Nav2 in one program"
            ),
            gyro_bias,
            low_things,
            ekf,
            slam,
            slam_lifecycle,
            *nav2,
            together,
            lifecycle,
        ]
    )
