import math

import pytest
from geometry_msgs.msg import Point
from moveit_msgs.msg import DisplayTrajectory, RobotTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from visualization_msgs.msg import Marker

from rover_arm import kinematics
from rover_interfaces.msg import (
    InventoryItem,
    InventoryItemArray,
    Person,
    PersonArray,
    Place,
    PlaceArray,
)
from rover_rviz import markers


def named(drawn, name):
    return [m for m in drawn.markers if m.ns == name]


def person(number, speed=0.0, unseen=0.0):
    made = Person(id=number, unseen=unseen)
    made.pose.pose.position = Point(x=2.0, y=1.0)
    made.twist.twist.linear.x = speed
    return made


def test_what_was_drawn_before_goes_first():
    for drawn in (
        markers.people(PersonArray()),
        markers.places(PlaceArray()),
        markers.items(InventoryItemArray()),
    ):
        assert [m.action for m in drawn.markers] == [Marker.DELETEALL]


def test_people_the_followed_one_stands_out():
    msg = PersonArray(people=[person(3, speed=0.7), person(4, unseen=0.5)])
    msg.header.frame_id = "map"
    drawn = markers.people(msg, followed=3)
    seen, guessed = named(drawn, "people")
    assert seen.color != guessed.color and guessed.color.a < seen.color.a
    assert [m.text for m in named(drawn, "people names")] == ["person 3, followed", "person 4"]
    [arrow] = named(drawn, "walking")  # only for the one who walks
    assert arrow.points[1].x - arrow.points[0].x == pytest.approx(0.7)
    assert all(m.header.frame_id == "map" for m in drawn.markers)


def test_a_tag_is_drawn_where_it_hangs_and_not_where_the_robot_stands():
    place = Place(name="area C", source=Place.TAG, sign_distance=1.5)
    place.pose.position = Point(x=1.0, y=2.0)
    place.pose.orientation.z = place.pose.orientation.w = math.sqrt(0.5)  # facing along y
    home = Place(name="home", source=Place.START)
    drawn = markers.places(PlaceArray(places=[place, home]))
    [tag] = named(drawn, "tags")
    assert (tag.pose.position.x, tag.pose.position.y) == pytest.approx((1.0, 3.5))
    assert len(named(drawn, "places")) == 2


def test_goods():
    item = InventoryItem(name="drills", position=Point(x=1.0, y=2.0))
    drawn = markers.items(InventoryItemArray(items=[item]))
    assert named(drawn, "goods")[0].pose.position.x == 1.0
    assert named(drawn, "goods names")[0].text == "drills"


def test_the_arm_plan_starts_and_ends_at_the_gripper():
    part = RobotTrajectory()
    part.joint_trajectory.joint_names = list(reversed(kinematics.JOINTS))  # any order
    ends = [kinematics.TRAVEL, kinematics.reach_down(0.6, 0.1, 0.2)]
    part.joint_trajectory.points = [
        JointTrajectoryPoint(positions=list(reversed(joints))) for joints in ends
    ]
    drawn = markers.arm_plan(DisplayTrajectory(trajectory=[part, RobotTrajectory()]))
    line, end = named(drawn, "arm")
    start = line.points[0]
    assert (start.x, start.y, start.z) == pytest.approx(kinematics.TRAVEL_TCP, abs=1e-6)
    assert (end.pose.position.x, end.pose.position.y) == pytest.approx((0.6, 0.1), abs=1e-6)
    assert line.header.frame_id == "base_footprint"
    assert line.lifetime.sec == end.lifetime.sec == 10
