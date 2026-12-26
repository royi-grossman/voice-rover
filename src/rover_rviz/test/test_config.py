"""The displays listen to topics that somebody publishes. RViz says nothing about a wrong name."""

from pathlib import Path

import yaml

HERE = Path(__file__).parents[1]
FROM_OTHERS = {  # published by packages that are not in this repository
    "/map",
    "/global_costmap/costmap",
    "/local_costmap/costmap",
    "/robot_description",
    "/plan",
    "/trajectories",
    "/scan",
    "/camera/points",
}


def test_topics():
    config = yaml.safe_load((HERE / "rviz/rover.rviz").read_text())
    node = (HERE / "rover_rviz/node.py").read_text()
    for display in config["Visualization Manager"]["Displays"]:
        topic = display.get("Topic") or display.get("Description Topic")
        if topic is None or topic["Value"] in FROM_OTHERS:
            continue
        name = topic["Value"]
        assert f'"{name.lstrip("/")}"' in node, name


def test_the_robot_never_needs_it():
    launch = (HERE.parent / "rover_bringup/launch/rover.launch.py").read_text()
    assert 'DeclareLaunchArgument("rviz", default_value="false"' in launch
