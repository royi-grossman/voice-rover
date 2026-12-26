"""Kinematics, vision and the approach, without ROS."""

import math
import subprocess
import xml.etree.ElementTree as ElementTree
from pathlib import Path

import cv2
import numpy as np
import pytest
import yaml

from rover_arm import kinematics, timing, vision
from rover_arm.approach import Pose, plan, step

ROOT = Path(__file__).parents[2]
URDF = ROOT / "rover_description/urdf/rover.urdf.xacro"
SIMULATOR = ROOT / "rover_gazebo/config/controllers_sim.yaml"
CAMERA = np.array([[280.0, 0, 400], [0, 280.0, 250], [0, 0, 1]])


def rotation(axis, angle):
    return cv2.Rodrigues(np.array(axis, dtype=float) * angle)[0]


@pytest.fixture(scope="module")
def robot():
    text = subprocess.check_output(["xacro", str(URDF), "arm:=true"], text=True)
    return ElementTree.fromstring(text)


def tcp_from_urdf(robot, joints):
    """Forward kinematics along the joints of the URDF, from base_footprint to arm_tcp."""
    angles = dict(zip(kinematics.JOINTS, joints, strict=True))
    chain, link = [], "arm_tcp"
    by_child = {j.find("child").get("link"): j for j in robot.findall("joint")}
    while link in by_child:
        chain.insert(0, by_child[link])
        link = by_child[link].find("parent").get("link")
    turn, point = np.eye(3), np.zeros(3)
    for joint in chain:
        origin = joint.find("origin")
        point = point + turn @ np.array([float(v) for v in origin.get("xyz").split()])
        if joint.get("name") in angles:
            axis = [float(v) for v in joint.find("axis").get("xyz").split()]
            turn = turn @ rotation(axis, angles[joint.get("name")])
    return point, turn


TARGETS = [(0.5, 0.0, 0.09, 0.0), (0.56, 0.1, 0.51, 0.3), (0.45, -0.25, 0.2, -0.7)]


@pytest.mark.parametrize("target", [*TARGETS, (*kinematics.TRAVEL_TCP, 0.0)])
def test_kinematics_match_the_urdf(robot, target):
    *xyz, yaw = target
    joints = kinematics.reach_down(*xyz, yaw)
    point, turn = tcp_from_urdf(robot, joints)
    assert point == pytest.approx(xyz, abs=1e-6)
    assert kinematics.position(joints) == pytest.approx(xyz, abs=1e-6)
    assert turn[:, 2] == pytest.approx([0, 0, -1], abs=1e-6)  # pointing down
    fingers = math.atan2(turn[1, 1], turn[0, 1]) - math.pi / 2  # they close along y
    assert math.remainder(fingers - yaw, math.pi) == pytest.approx(0, abs=1e-6)


def test_position_with_a_turned_forearm(robot):
    joints = (0.4, 0.5, 1.1, -0.9, 0.7, 0.2)
    assert kinematics.position(joints) == pytest.approx(tcp_from_urdf(robot, joints)[0], abs=1e-6)


def test_out_of_reach_is_refused():
    assert kinematics.reach_down(1.0, 0.0, 0.1) is None


def test_limits_and_starting_posture_match_the_urdf(robot):
    for name, low, high in zip(
        kinematics.JOINTS, kinematics.LOWER, kinematics.UPPER_LIMIT, strict=True
    ):
        limit = robot.find(f"joint[@name='{name}']/limit")
        assert (float(limit.get("lower")), float(limit.get("upper"))) == (low, high)
    for name, angle in zip(kinematics.JOINTS, kinematics.TRAVEL, strict=True):
        start = robot.find(
            f"ros2_control/joint[@name='{name}']/state_interface/param[@name='initial_value']"
        )
        assert float(start.text) == pytest.approx(angle, abs=1e-3)


def test_the_arm_is_optional():
    text = subprocess.check_output(["xacro", str(URDF)], text=True)
    plain = ElementTree.fromstring(text)
    assert plain.find("link[@name='arm_column']") is None and plain.find("ros2_control") is None
    assert "<samples>540</samples>" in text


def test_tag_position_and_direction_from_its_corners():
    """A box 0.62 m ahead of the camera, 0.28 m above it, turned by 15 degrees."""
    size, yaw = 0.064, math.pi + 0.26
    # Camera axes (x right, y down, z ahead) in a frame with x ahead, y left, z up.
    turn = np.array([[0, 0, 1.0], [-1, 0, 0], [0, -1, 0]])
    centre, h = np.array([0.62, -0.1, 0.28]), size / 2
    out, left = np.array([math.cos(yaw), math.sin(yaw), 0]), np.array([0, 0, 1.0])
    right = np.cross(left, out)  # to the right for somebody who looks at the face
    corners = []
    for a, b in ((-h, -h), (h, -h), (h, h), (-h, h)):  # counter-clockwise from the lower left
        p = turn.T @ (centre + a * right + b * left)
        corners.append((280 * p[0] / p[2] + 400, 280 * p[1] / p[2] + 250))
    face = vision.upright(vision.tag_poses(corners, CAMERA, size), turn, np.zeros(3))
    assert (face.x, face.y, face.z) == pytest.approx(centre, abs=1e-3)
    assert math.remainder(face.yaw - yaw, math.tau) == pytest.approx(0, abs=0.02)
    assert not vision.fallen(corners)
    for quarter in (1, 2, 3):  # the same picture with the print turned: the box lies on its side
        assert vision.fallen(corners[quarter:] + corners[:quarter])
    middle = vision.behind(face, 0.045)
    assert (middle.x, middle.y) == pytest.approx(centre[:2] - 0.045 * out[:2], abs=2e-3)


def test_combine_ignores_an_outlier():
    looks = [
        vision.Upright(1.0, 0.0, 0.4, math.pi - 0.01),
        vision.Upright(1.01, 0.0, 0.4, -math.pi),
        vision.Upright(3.0, 1.0, 0.9, math.pi),
    ]
    combined = vision.combine(looks)
    assert (combined.x, combined.y, combined.z) == (1.01, 0.0, 0.4)
    assert abs(combined.yaw) == pytest.approx(math.pi, abs=0.01)


def test_occupied():
    floor = np.array([[0.5, 0.0, 0.005]] * 50)
    box = np.array([[0.5, 0.02, 0.1]] * 5)
    assert not vision.occupied(floor, 0.5, 0.0, 0.09)
    assert vision.occupied(np.vstack([floor, box]), 0.5, 0.0, 0.09)
    assert not vision.occupied(box, 0.5, 0.2, 0.09)


@pytest.mark.parametrize("start", [Pose(0, 0, 0), Pose(0.05, 0.3, 0.3), Pose(0.02, -0.25, -0.2)])
def test_the_approach_ends_square_in_front_of_the_goal(start):
    goal, robot = Pose(0.35, 0.0, 0.0), start
    for leg in plan(start, goal):
        for _ in range(3000):
            command = step(robot, leg, 0.12)
            if command is None:
                break
            forward, turning = command
            assert abs(forward) <= 0.12 and (forward == 0 or abs(turning) <= 0.3)
            yaw = robot.yaw + turning * 0.03
            robot = Pose(
                robot.x + forward * 0.03 * math.cos(yaw),
                robot.y + forward * 0.03 * math.sin(yaw),
                yaw,
            )
        else:
            pytest.fail("never arrived")
    assert math.hypot(robot.x - goal.x, robot.y - goal.y) < 0.03
    assert abs(robot.yaw - goal.yaw) < 0.03


def test_a_goal_behind_is_reached_backwards():
    from rover_arm.approach import Leg

    forward, _ = step(Pose(0, 0, 0), Leg(to=(-0.3, 0.0)), 0.12)
    assert forward < 0


def test_two_sides_of_a_box_agree_on_its_middle():
    """Seen from a corner: faces 0.045 m from the middle, looking 30 and 120 degrees."""
    faces = []
    for degrees in (30, 120, 30, 120, 120):
        a = math.radians(degrees)
        faces.append(vision.Upright(1 + 0.045 * math.cos(a), 2 + 0.045 * math.sin(a), 0.5, a))
    box = vision.combine_boxes([vision.behind(f, 0.045) for f in faces])
    assert (box.x, box.y, box.z) == pytest.approx((1.0, 2.0, 0.5))
    assert math.remainder(box.yaw - math.radians(30), math.pi / 2) == pytest.approx(0, abs=1e-9)


def jerky(ends, limit=1.0, brake=1.2, points=40):
    """Full acceleration, full speed, full braking along a bent path, as MoveIt times it."""
    length = 1.0
    ramp = limit / brake
    total = length / limit + ramp
    t = np.linspace(0, total, points)
    s = np.where(
        t < ramp,
        brake * t**2 / 2,
        np.where(t > total - ramp, length - brake * (total - t) ** 2 / 2, limit * (t - ramp / 2)),
    )
    speed = np.minimum(np.minimum(brake * t, limit), brake * (total - t))
    bend = np.array([0.0, 0.4])
    q = np.outer(s, ends) + np.outer(np.sin(math.pi * s), bend)
    v = speed[:, None] * (np.array(ends) + math.pi * np.cos(math.pi * s)[:, None] * bend)
    return t, q, v


def test_gentle_motion_keeps_the_path_and_the_limits():
    t, q, v = jerky((0.8, -0.5))
    most, fastest = np.array([1.5, 1.5]), np.array([3.0, 4.0])
    times, new, velocity, acceleration = timing.gentle(t, q, v, most, fastest)
    assert new[0] == pytest.approx(q[0], abs=1e-6) and new[-1] == pytest.approx(q[-1], abs=1e-6)
    fine = timing.sample(t, q, v, np.linspace(t[0], t[-1], 4000))
    away = [np.min(np.linalg.norm(fine - point, axis=1)) for point in new]
    assert max(away) < 1e-3  # rad: the way that MoveIt checked for collisions
    assert np.all(np.diff(times) > 0) and times[-1] < t[-1] + 1.0
    assert np.all(np.abs(velocity) <= most + 1e-9)
    assert np.all(np.abs(acceleration) <= fastest + 1e-9)


def test_gentle_motion_has_no_jolts():
    """The acceleration changes little by little. The planner's timing has it jump."""

    def jolt(rows):  # rows start and end at rest
        still = np.zeros((3, 2))
        velocity = np.diff(np.vstack([rows[0] + still, rows, rows[-1] + still]), axis=0)
        return np.abs(np.diff(velocity, n=2, axis=0)).max() / timing.STEP**2

    t, q, v = jerky((0.8, -0.5))
    _, new, velocity, acceleration = timing.gentle(t, q, v, np.full(2, 9.0), np.full(2, 9.0))
    assert np.abs(velocity[[0, -1]]).max() == 0
    assert np.abs(acceleration[[0, -1]]).max() < 0.15
    planned = timing.sample(t, q, v, np.arange(t[0], t[-1], timing.STEP))
    assert jolt(new) < jolt(planned) / 3


def test_the_limits_are_those_of_the_robot(robot):
    config = Path(__file__).parents[1] / "config"
    arm = yaml.safe_load((config / "arm.yaml").read_text())["arm"]["ros__parameters"]
    moveit = yaml.safe_load((config / "moveit.yaml").read_text())["move_group"]["ros__parameters"]
    limits = moveit["robot_description_planning"]["joint_limits"]
    for i, name in enumerate(kinematics.JOINTS):
        speed = robot.find(f"joint[@name='{name}']/limit").get("velocity")
        assert arm["max_velocity"][i] == float(speed)
        assert arm["max_acceleration"][i] == limits[name]["max_acceleration"]


@pytest.mark.parametrize("side", ["left", "right"])
def test_the_fingers_look_as_long_as_they_are(robot, side):
    """The meshes of build_gripper.py follow the collision shape by hand."""
    link = robot.find(f"link[@name='gripper_{side}_finger']")
    middle = float(link.find("collision/origin").get("xyz").split()[2])
    length = float(link.find("collision/geometry/box").get("size").split()[2])
    for visual in link.findall("visual"):
        mesh = Path(visual.find("geometry/mesh").get("filename").removeprefix("file://"))
        ends = [float(v.split()[3]) for v in mesh.read_text().splitlines() if v.startswith("v ")]
        assert max(ends) == pytest.approx(middle + length / 2, abs=1e-3), mesh.name


def limits(node, path=()):
    for key, value in node.items():
        if isinstance(value, dict):
            yield from limits(value, (*path, key))
        else:
            yield (*path, key), value


def test_only_the_simulator_overlooks_the_timing_of_the_controllers():
    files = [ROOT / "rover_arm/config/controllers.yaml", SIMULATOR]
    real, simulated = (
        yaml.safe_load(file.read_text())["controller_manager"]["ros__parameters"] for file in files
    )
    assert list(simulated) == ["diagnostics"]
    usual, relaxed = dict(limits(real["diagnostics"])), dict(limits(simulated["diagnostics"]))
    assert usual.keys() == relaxed.keys()
    assert max(usual.values()) <= 2000 < min(relaxed.values())


@pytest.mark.parametrize("extra", [[], [f"controllers_extra:={SIMULATOR}"]])
def test_the_simulator_adds_its_limits_after_the_usual_ones(extra):
    text = subprocess.check_output(["xacro", str(URDF), "arm:=true", *extra], text=True)
    files = [node.text for node in ElementTree.fromstring(text).iter("parameters")]
    assert files[0].endswith("rover_arm/config/controllers.yaml")
    assert files[1:] == ([str(SIMULATOR)] if extra else [])
