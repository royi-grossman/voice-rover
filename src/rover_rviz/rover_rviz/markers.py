"""The robot's own messages as markers, the only form in which RViz shows them."""

from __future__ import annotations

import math

from geometry_msgs.msg import Point
from moveit_msgs.msg import DisplayTrajectory
from std_msgs.msg import ColorRGBA, Header
from visualization_msgs.msg import Marker, MarkerArray

from rover_arm import kinematics
from rover_interfaces.msg import InventoryItemArray, PersonArray, Place, PlaceArray

PERSON = (1.0, 0.69, 0.13)
FOLLOWED = (0.2, 0.9, 1.0)
PLACE = (0.35, 0.55, 1.0)
ITEM = (0.43, 0.91, 0.63)
ARM = (1.0, 0.2, 0.75)
HEIGHT = 1.7  # m, of a person: only their position is known
SECOND = 1.0  # of walking, drawn as the length of the arrow


def _marker(header: Header, name: str, number: int, kind: int, colour, alpha=1.0) -> Marker:
    marker = Marker(header=header, ns=name, id=number, type=kind)
    marker.color = ColorRGBA(r=colour[0], g=colour[1], b=colour[2], a=alpha)
    marker.pose.orientation.w = 1.0
    return marker


def _text(header: Header, name: str, number: int, text: str, x, y, z, colour) -> Marker:
    marker = _marker(header, f"{name} names", number, Marker.TEXT_VIEW_FACING, colour)
    marker.text, marker.scale.z = text, 0.35
    marker.pose.position = Point(x=x, y=y, z=z)
    return marker


def _fresh(header: Header) -> MarkerArray:
    """Starts with an order to remove what was drawn before."""
    return MarkerArray(markers=[Marker(header=header, action=Marker.DELETEALL)])


def people(msg: PersonArray, followed: int = 0) -> MarkerArray:
    """A column for each person, faint if only predicted, and an arrow for a second of walking."""
    drawn = _fresh(msg.header)
    for person in msg.people:
        colour = FOLLOWED if person.id == followed else PERSON
        at, speed = person.pose.pose.position, person.twist.twist.linear
        alpha = 0.35 if person.unseen else 0.75
        column = _marker(msg.header, "people", person.id, Marker.CYLINDER, colour, alpha)
        column.pose.position = Point(x=at.x, y=at.y, z=HEIGHT / 2)
        column.scale.x = column.scale.y = 0.45
        column.scale.z = HEIGHT
        label = f"person {person.id}" + (", followed" if person.id == followed else "")
        drawn.markers += [
            column,
            _text(msg.header, "people", person.id, label, at.x, at.y, HEIGHT + 0.3, colour),
        ]
        if math.hypot(speed.x, speed.y) > 0.1:
            arrow = _marker(msg.header, "walking", person.id, Marker.ARROW, colour)
            tip = Point(x=at.x + speed.x * SECOND, y=at.y + speed.y * SECOND, z=0.1)
            arrow.points = [Point(x=at.x, y=at.y, z=0.1), tip]
            arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.08, 0.2, 0.2
            drawn.markers.append(arrow)
    return drawn


def places(msg: PlaceArray) -> MarkerArray:
    """Where the robot would stand, and the tag it read there, if any."""
    drawn = _fresh(msg.header)
    for number, place in enumerate(msg.places):
        stand = _marker(msg.header, "places", number, Marker.ARROW, PLACE)
        stand.pose = place.pose
        stand.scale.x, stand.scale.y, stand.scale.z = 0.6, 0.12, 0.12
        at, q = place.pose.position, place.pose.orientation
        x, y = at.x, at.y
        if place.source == Place.TAG:
            yaw = 2 * math.atan2(q.z, q.w)
            x += place.sign_distance * math.cos(yaw)
            y += place.sign_distance * math.sin(yaw)
            tag = _marker(msg.header, "tags", number, Marker.CUBE, PLACE)
            tag.pose.position = Point(x=x, y=y, z=0.5)
            tag.pose.orientation = q
            tag.scale.x, tag.scale.y, tag.scale.z = 0.05, 0.3, 0.3
            drawn.markers.append(tag)
        drawn.markers += [
            stand,
            _text(msg.header, "places", number, place.name, x, y, 1.0, PLACE),
        ]
    return drawn


def items(msg: InventoryItemArray) -> MarkerArray:
    drawn = _fresh(msg.header)
    for number, item in enumerate(msg.items):
        at = item.position
        box = _marker(msg.header, "goods", number, Marker.CUBE, ITEM)
        box.pose.position = Point(x=at.x, y=at.y, z=0.3)
        box.scale.x = box.scale.y = box.scale.z = 0.25
        drawn.markers += [box, _text(msg.header, "goods", number, item.name, at.x, at.y, 0.7, ITEM)]
    return drawn


def arm_plan(msg: DisplayTrajectory) -> MarkerArray:
    """The way of the gripper as MoveIt has planned it, and a ball where it ends.

    MoveIt's own display would draw the arm at the origin of the map and not on the robot.
    """
    header = Header(frame_id="base_footprint")
    drawn = _fresh(header)
    way = []
    for part in msg.trajectory:
        names = part.joint_trajectory.joint_names
        if not set(kinematics.JOINTS) <= set(names):
            continue  # of the gripper
        order = [names.index(joint) for joint in kinematics.JOINTS]
        for point in part.joint_trajectory.points:
            x, y, z = kinematics.position([point.positions[i] for i in order])
            way.append(Point(x=x, y=y, z=z))
    if len(way) < 2:
        return drawn
    line = _marker(header, "arm", 0, Marker.LINE_STRIP, ARM)
    line.points, line.scale.x = way, 0.025
    end = _marker(header, "arm", 1, Marker.SPHERE, ARM)
    end.pose.position = way[-1]
    end.scale.x = end.scale.y = end.scale.z = 0.08
    for marker in (line, end):
        marker.frame_locked = True
        marker.lifetime.sec = 10  # the arm is done by then, and the robot drives on
    drawn.markers += [line, end]
    return drawn
