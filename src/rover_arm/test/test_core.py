"""Kinematics, vision and the approach, without ROS."""

import itertools
import math
import re
import subprocess
import sys
import xml.etree.ElementTree as ElementTree
from pathlib import Path

import cv2
import numpy as np
import pytest
import yaml

from rover_arm import grip, kinematics, timing, vision
from rover_arm.approach import BUMPER, REACH, Leg, Pose, after, direct, plan, step
from rover_arm.kinematics import BASE_X

sys.path.append(str(Path(__file__).parent))
import dynamics  # noqa: E402

ROOT = Path(__file__).parents[2]
URDF = ROOT / "rover_description/urdf/rover.urdf.xacro"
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


TARGETS = [(0.6, 0.0, 0.09, 0.0), (0.69, 0.2, 0.51, 0.3), (0.55, -0.25, 0.2, -0.7)]


@pytest.mark.parametrize("target", [*TARGETS, (*kinematics.TRAVEL_TCP, kinematics.TRAVEL_YAW)])
def test_kinematics_match_the_urdf(robot, target):
    *xyz, yaw = target
    joints = kinematics.reach_down(*xyz, yaw)
    point, turn = tcp_from_urdf(robot, joints)
    assert point == pytest.approx(xyz, abs=1e-6)
    assert kinematics.position(joints) == pytest.approx(xyz, abs=1e-6)
    assert turn[:, 2] == pytest.approx([0, 0, -1], abs=1e-6)  # pointing down
    across = math.atan2(turn[1, 1], turn[0, 1]) - math.pi / 2
    assert math.remainder(across - yaw, math.pi) == pytest.approx(0, abs=1e-6)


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


def test_a_carried_box_rides_above_the_plate_and_its_rim(robot):
    urdf = (URDF.parent / "rover.urdf.xacro").read_text()
    plate = float(re.search(r'name="plate_top" value="([\d.]+)"', urdf)[1])
    rim = robot.find("link[@name='base_link']/collision[@name='ride_rim']")
    x, y, z = (float(v) for v in rim.find("origin").get("xyz").split())
    _, wide, high = (float(v) for v in rim.find("geometry/box").get("size").split())
    ride_x, ride_y, travel = kinematics.TRAVEL_TCP
    assert x == ride_x
    assert 0.010 < (ride_y - 0.045) - (y + wide / 2) < 0.016, "it would drop behind the rim"
    assert 0.003 < travel - 0.12 - (plate + high) < 0.02


def test_the_arm_is_optional():
    text = subprocess.check_output(["xacro", str(URDF)], text=True)
    plain = ElementTree.fromstring(text)
    assert (
        plain.find("link[@name='arm_column']") is None
        and plain.find("ros2_control[@name='arm']") is None
    )
    assert "wrist_camera" not in text


def test_tag_position_and_direction_from_its_corners():
    """A sign 0.62 m ahead of the camera, 0.28 m above it, turned by 15 degrees."""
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


TABLE = Pose(0.0, 0.0, 0.0)  # its front edge; the boxes stand 0.07 m behind it


@pytest.mark.parametrize("along", [-0.2, 0.0, 0.2])
@pytest.mark.parametrize("away", [0.8, 1.0, 1.4])
@pytest.mark.parametrize("aside, turned", [(0, 0), (0.3, -10), (-0.3, 20), (0.5, 30), (0, -40)])
def test_the_way_to_a_box_on_the_table_is_short_and_ends_within_reach(along, away, aside, turned):
    robot, box = Pose(away, aside, math.pi + math.radians(turned)), (-0.07, along)
    legs = direct(robot, TABLE, box, 0.25)
    assert legs and len(legs) <= 2
    end = robot
    for leg in legs:
        if leg.yaw is not None:
            end = Pose(end.x, end.y, leg.yaw)
        else:
            ahead, left = end.into(*leg.to)
            assert ahead > 0 and left == pytest.approx(0, abs=1e-9)
            end = Pose(*leg.to, end.yaw)
    ahead, left = end.into(*box)
    assert REACH[0] <= math.hypot(ahead - BASE_X, left) <= REACH[1] + 1e-9
    for side in (-1, 1):
        assert end.out(BUMPER[0], side * BUMPER[1])[0] > 0.019


def test_where_the_arm_reaches_the_box_the_robot_stays():
    assert direct(Pose(0.55, 0.0, math.pi), TABLE, (-0.07, 0.0), 0.25) == []


def test_there_is_no_straight_way_from_beside_the_table_or_far_away():
    assert direct(Pose(-0.2, 1.2, -math.pi / 2), TABLE, (-0.07, 0.0), 0.25) is None
    assert direct(Pose(4.0, 0.0, math.pi), TABLE, (-0.07, 0.0), 0.25) is None


def test_a_goal_behind_is_reached_backwards():
    forward, _ = step(Pose(0, 0, 0), Leg(to=(-0.3, 0.0)), 0.12)
    assert forward < 0


def test_a_quarter_turn_makes_no_difference_for_a_box():
    looks = [vision.Upright(1.0, 2.0, 0.5, math.radians(a)) for a in (30, 120, 30, -60, 210)]
    box = vision.combine_boxes(looks)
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


def test_the_legs_end_where_the_robot_then_stands():
    legs = [Leg(yaw=0.5), Leg(to=(1.0, 2.0))]
    assert after(Pose(0.0, 0.0, 0.0), legs) == Pose(1.0, 2.0, 0.5)


def test_the_simple_ways_keep_the_hand_pointing_down():
    above_the_table = kinematics.reach_down(0.80, 0.1, 0.63, 0.1)
    most, fastest = np.full(6, 1.0), np.full(6, 1.2)
    ways = kinematics.ways(above_the_table, kinematics.TRAVEL)
    assert [len(way) for way in ways] == [2, 3, 3, 4]
    for way in ways:
        _, path, velocity, acceleration = timing.through(way, most, fastest)
        assert path[0] == pytest.approx(above_the_table) and path[-1] == pytest.approx(way[-1])
        assert path[:, 1:5].sum(axis=1) == pytest.approx(math.pi)  # shoulder to wrist
        assert path[:, 3] == pytest.approx(0.0)
        assert np.abs(velocity).max() <= 1.0 + 1e-9 and np.abs(acceleration).max() <= 1.2 + 1e-9
        assert np.abs(velocity[[0, -1]]).max() == 0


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


def test_the_motors_can_do_what_the_limits_ask_for(robot):
    """From the fold to the table, the floor and high up and back, with a box of 1 kg."""
    config = Path(__file__).parents[1] / "config"
    arm = yaml.safe_load((config / "arm.yaml").read_text())["arm"]["ros__parameters"]
    limits = [np.array(arm[f"max_{of}"]) for of in ("velocity", "acceleration")]
    parts, needed = dynamics.chain(robot), np.zeros(6)
    for spot in itertools.product((0.55, 0.80), (-0.25, 0.25), (0.22, 0.46, 0.645)):
        there = kinematics.reach_down(*spot)
        for start, goal in ((kinematics.TRAVEL, there), (there, kinematics.TRAVEL)):
            for way in kinematics.ways(start, goal)[::3]:
                times, *rows = timing.through(way, *limits)
                assert times[-1] < 2.5
                for row in zip(*(r[::3] for r in rows), strict=True):
                    torque = dynamics.torques(parts, (1.0, (0.12, 0.12, 0.10)), *row)
                    needed = np.maximum(needed, np.abs(torque))
    peak = [float(robot.find(f"joint[@name='{j}']/limit").get("effort")) for j in kinematics.JOINTS]
    assert np.all(needed < 0.7 * np.array(peak)), needed


def test_the_hand_goes_straight_and_does_not_turn_round():
    start = kinematics.reach_down(0.7, 0.2, 0.6, -0.6)
    path = kinematics.straight(start, [(0.71, 0.2, 0.6), (0.71, 0.2, 0.3)], yaw=-0.5)
    spots = np.array([kinematics.position(joints) for joints in path])
    assert path[0] == start and spots[-1] == pytest.approx((0.71, 0.2, 0.3))
    assert spots[2:, 0] == pytest.approx(0.71) and np.abs(np.diff(path, axis=0)).max() < 0.1
    assert path[-1][0] - path[-1][5] == pytest.approx(-0.5)
    short = kinematics.straight(start, [(1.4, 0.2, 0.6)])  # as far as the arm reaches
    assert len(short) > 5 and all(kinematics.points_down(joints) for joints in short)


def test_the_cups_end_where_the_arm_thinks(robot):
    """The mesh of build_hand.py, the collision shape and the plugin have the same numbers."""
    link = robot.find("link[@name='arm_tool_link']")
    lips = float(robot.find("joint[@name='arm_tcp_joint']/origin").get("xyz").split()[2])
    ends = [
        float(c.find("origin").get("xyz").split()[2])
        + float(c.find("geometry/box").get("size").split()[2]) / 2
        for c in link.findall("collision")
    ]
    assert max(ends) == pytest.approx(lips)
    (mesh,) = (m for m in link.iterfind("visual/geometry/mesh") if "cups" in m.get("filename"))
    lines = Path(mesh.get("filename").removeprefix("file://")).read_text().splitlines()
    points = np.array([[float(v) for v in line.split()[1:]] for line in lines if line[:2] == "v "])
    assert points[:, 2].max() == pytest.approx(lips)
    (plugin,) = (p for p in robot.iter("plugin") if p.get("filename") == "rover_suction")
    spacing, lip = (float(plugin.find(n).text) for n in ("spacing", "lip_diameter"))
    assert float(plugin.find("lips").text) == pytest.approx(lips)
    assert np.ptp(points[:, 0]) == pytest.approx(spacing + lip, abs=1e-4)


def test_a_heavy_box_is_moved_more_slowly_and_a_light_one_is_not():
    limits = np.full(6, 3.1), np.array([10, 8, 10, 14, 14, 14.0])
    start = kinematics.reach_down(0.7, -0.3, 0.6)
    goal = kinematics.reach_down(0.5, 0.4, 0.5)
    empty = timing.through([start, goal], *limits)[0][-1]

    def seconds(mass, size):
        def load(points, step):
            return grip.slower(points, step, mass, size)

        times, points, *_ = timing.through([start, goal], *limits, load=load)
        assert load(points, times[1] - times[0]) == pytest.approx(1.0, abs=0.02)
        return times[-1]

    assert seconds(0.35, (0.09, 0.09, 0.12)) == pytest.approx(empty)
    assert 1.2 * empty < seconds(0.9, (0.15, 0.15, 0.10)) < 2 * empty


def test_the_cups_are_those_of_the_robot(robot):
    plugin = robot.find(".//plugin[@name='rover::Suction']")
    given = {part.tag: part.text for part in plugin}
    assert float(given["vacuum"]) == grip.VACUUM and float(given["spacing"]) == grip.SPACING
    assert math.pi * float(given["inner_diameter"]) ** 2 / 4 * grip.VACUUM == pytest.approx(
        grip.PULL
    )


def test_the_wheels_always_carry_the_robot(robot):
    """With six contacts on one level the casters can do it alone, and the wheels have no grip. The
    arm swinging out turned the robot then. So it stands on the wheels and the front casters."""
    joints = {j.find("child").get("link"): j for j in robot.findall("joint")}
    angles = dict(zip(kinematics.JOINTS, kinematics.TRAVEL, strict=True))

    def origin(element):
        found = element.find("origin")
        found = {} if found is None else found.attrib
        return [np.array(found.get(k, "0 0 0").split(), float) for k in ("xyz", "rpy")]

    def place(link):
        if link not in joints:
            return np.eye(3), np.zeros(3)
        joint = joints[link]
        turn, at = place(joint.find("parent").get("link"))
        shift, rolled = origin(joint)
        own = rpy(*rolled)
        if joint.get("name") in angles:
            axis = np.array(joint.find("axis").get("xyz").split(), float)
            own = own @ rotation(axis, angles[joint.get("name")])
        return turn @ own, at + turn @ shift

    def rpy(roll, pitch, yaw):
        return rotation((0, 0, 1), yaw) @ rotation((0, 1, 0), pitch) @ rotation((1, 0, 0), roll)

    lowest, moment, weight = {}, np.zeros(3), 0.0
    for link in robot.findall("link"):
        name = link.get("name")
        turn, at = place(name)
        if (inertial := link.find("inertial")) is not None:
            mass = float(inertial.find("mass").get("value"))
            moment, weight = moment + mass * (at + turn @ origin(inertial)[0]), weight + mass
        if "caster" in name or name.endswith("wheel_link"):
            shape = link.find("collision/geometry")[0]
            lowest[name] = at[2] - float(shape.get("radius"))
    ground = lowest["left_wheel_link"]
    assert lowest["front_left_caster_link"] == pytest.approx(ground, abs=1e-6)
    for side in ("left", "right"):
        assert 0.0001 < lowest[f"rear_{side}_caster_link"] - ground < 0.0004  # more rocks it
    assert weight > 25 and moment[0] / weight > 0.02  # in front of the axle


@pytest.mark.parametrize("x", [0.55, 0.65, 0.8])
@pytest.mark.parametrize("aside", [0.0, 0.006])  # m the hand is off after the swing
def test_the_hand_goes_straight_down_beside_other_boxes(x, aside):
    limits = np.full(6, 2.9), np.array([9.5, 7.6, 9.5, 13.3, 13.3, 13.3])
    start = kinematics.reach_down(x + aside, aside, 0.53, 0.0)
    line = kinematics.straight(start, [(x, 0.0, 0.53), (x, 0.0, 0.215)], 0.0)

    def furthest(timed):
        spots = np.array([kinematics.position(row) for row in timed[1]])
        return np.hypot(spots[:, 0] - x, spots[:, 1])[spots[:, 2] < 0.5].max()

    straight, bent = timing.along(line, *limits), timing.through(line, *limits)
    assert furthest(straight) < 0.0005
    assert furthest(bent) > 0.0015  # what it was before: up to 0.009, the gap is 0.008
    assert kinematics.position(straight[1][-1]) == pytest.approx((x, 0.0, 0.215), abs=1e-6)
    assert np.abs(straight[2]).max() <= 2.9 + 1e-9
    assert (np.abs(straight[3]).max(axis=0) <= limits[1] + 1e-9).all()
    assert straight[0][-1] < bent[0][-1] + 0.2


@pytest.mark.parametrize("x", [0.7, 0.8])
@pytest.mark.parametrize("low", [0.12, 0.36])
def test_the_hand_goes_straight_up_between_higher_boxes_and_then_on(x, low):
    limits, lids = (np.full(6, 2.9), np.array([9.5, 7.6, 9.5, 13.3, 13.3, 13.3])), 0.48
    line = kinematics.straight(kinematics.reach_down(x, 0.0, low, -0.2), [(x, 0.0, lids + 0.04)])

    def furthest(timed):
        spots = np.array([kinematics.position(row) for row in timed[1]])
        spots = spots[: int(np.argmax(spots[:, 2] >= lids))]
        return np.hypot(spots[:, 0] - x, spots[:, 1]).max()

    for way in kinematics.ways(line[-1], kinematics.TRAVEL):
        bent = timing.through([*line[:-1], *way], *limits)
        out = timing.out_of(line, way, lambda q: kinematics.position(q)[2] >= lids + 0.025, *limits)
        assert furthest(out) < 0.0005
        assert furthest(bent) > 0.005  # as it was: 0.014, with 0.013 beside the hand
        assert out[1][-1] == pytest.approx(kinematics.TRAVEL)
        assert np.abs(out[2]).max() <= 2.9 + 1e-9
        assert (np.abs(out[3]).max(axis=0) <= limits[1] + 1e-9).all()
        assert all(kinematics.points_down(row) for row in out[1])
        assert out[0][-1] < bent[0][-1] + 0.6
