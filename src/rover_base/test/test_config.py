"""The wheel controller knows the robot of the URDF, and both agree on the interfaces."""

import subprocess
import xml.etree.ElementTree as ElementTree
from pathlib import Path

import pytest
import yaml

SRC = Path(__file__).parents[2]
URDF = SRC / "rover_description/urdf/rover.urdf.xacro"
CONFIG = yaml.safe_load((SRC / "rover_base/config/controllers.yaml").read_text())
SIMULATOR = SRC / "rover_gazebo/config/controllers_sim.yaml"
WHEELS = CONFIG["/**/wheel_controller"]["ros__parameters"]


def robot(arm: str) -> ElementTree.Element:
    return ElementTree.fromstring(
        subprocess.check_output(["xacro", str(URDF), f"arm:={arm}"], text=True)
    )


@pytest.mark.parametrize("arm", ["false", "true"])
def test_wheels_match_the_urdf(arm):
    model = robot(arm)
    left, right = (
        float(model.find(f"joint[@name='{side}_wheel_joint']/origin").get("xyz").split()[1])
        for side in ("left", "right")
    )
    radius = float(
        model.find("link[@name='left_wheel_link']/collision/geometry/cylinder").get("radius")
    )
    assert WHEELS["wheel_separation"] == pytest.approx(left - right)
    assert WHEELS["wheel_radius"] == pytest.approx(radius)
    motors = model.find("ros2_control[@name='wheels']")
    names = WHEELS["left_wheel_names"] + WHEELS["right_wheel_names"]
    assert [joint.get("name") for joint in motors.findall("joint")] == names
    for joint in motors.findall("joint"):
        assert joint.find("command_interface").get("name") == "velocity"


@pytest.mark.parametrize("arm", ["false", "true"])
def test_one_controller_manager_with_the_right_files(arm):
    plugins = [
        plugin for plugin in robot(arm).iter("plugin") if "ros2_control" in plugin.get("name", "")
    ]
    assert len(plugins) == 1
    files = [Path(p.text).parts[-3] for p in plugins[0].findall("parameters")]
    assert files == ["rover_base", "rover_arm"][: 2 if arm == "true" else 1]


def test_the_wheels_stop_without_commands():
    nav2 = yaml.safe_load((SRC / "rover_navigation/config/nav2.yaml").read_text())
    smoother = nav2["velocity_smoother"]["ros__parameters"]
    # Late enough for a few lost commands, early enough for a robot that nobody commands.
    assert 3 / smoother["smoothing_frequency"] < WHEELS["cmd_vel_timeout"] <= 0.5


def test_the_smoother_stays_below_the_limits():
    nav2 = yaml.safe_load((SRC / "rover_navigation/config/nav2.yaml").read_text())
    smoother = nav2["velocity_smoother"]["ros__parameters"]
    for axis, i in (("linear.x", 0), ("angular.z", 2)):
        assert smoother["max_accel"][i] <= WHEELS[axis]["max_acceleration"]
        assert smoother["max_decel"][i] >= WHEELS[axis]["max_deceleration"]


def test_the_speed_comes_from_the_wheels():
    """See controllers.yaml: from positions it was wrong, and only the map showed it."""
    assert WHEELS["position_feedback"] is False and WHEELS["open_loop"] is False


def limits(node, path=()):
    for key, value in node.items():
        if isinstance(value, dict):
            yield from limits(value, (*path, key))
        else:
            yield (*path, key), value


def test_only_the_simulator_overlooks_the_timing_of_the_controllers():
    real, simulated = (
        file["/**/controller_manager"]["ros__parameters"]
        for file in (CONFIG, yaml.safe_load(SIMULATOR.read_text()))
    )
    assert list(simulated) == ["diagnostics"]
    usual, relaxed = dict(limits(real["diagnostics"])), dict(limits(simulated["diagnostics"]))
    assert usual.keys() == relaxed.keys()
    assert max(usual.values()) <= 2000 < min(relaxed.values())


@pytest.mark.parametrize("arm", ["false", "true"])
@pytest.mark.parametrize("extra", [[], [f"controllers_extra:={SIMULATOR}"]])
def test_the_simulator_adds_its_limits_after_the_usual_ones(arm, extra):
    text = subprocess.check_output(["xacro", str(URDF), f"arm:={arm}", *extra], text=True)
    files = [node.text for node in ElementTree.fromstring(text).iter("parameters")]
    own = ["rover_base", "rover_arm"] if arm == "true" else ["rover_base"]
    assert [Path(file).parts[-3] for file in files[: len(own)]] == own
    assert files[len(own) :] == ([str(SIMULATOR)] if extra else [])


def test_a_second_robot_has_a_controller_manager_of_its_own():
    text = subprocess.check_output(["xacro", str(URDF), "sim_prefix:=robot_2/"], text=True)
    assert ElementTree.fromstring(text).find(".//plugin/ros/namespace").text == "/robot_2"
    assert robot("false").find(".//plugin/ros/namespace") is None


def test_a_wheel_touches_the_floor_in_its_middle():
    """On a wide wheel the simulator picks one edge or the other, and the robot turns wrongly."""
    tyre = robot("false").find("link[@name='left_wheel_link']/collision/geometry/cylinder")
    assert float(tyre.get("length")) <= 0.02 * WHEELS["wheel_separation"]
