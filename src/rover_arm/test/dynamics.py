"""What the motors of the arm have to deliver, from the masses in the URDF. For the tests."""

import cv2
import numpy as np

from rover_arm import kinematics

GRAVITY = np.array([0.0, 0.0, -9.81])


def vector(element, name="xyz"):
    return np.array([float(v) for v in element.get(name, "0 0 0").split()])


def chain(robot):
    """For every joint of the arm: where it is in the link before, its axis, and the mass, the
    middle and the inertia of what it carries."""
    parts = []
    for name in kinematics.JOINTS:
        joint = robot.find(f"joint[@name='{name}']")
        inertial = robot.find(f"link[@name='{joint.find('child').get('link')}']/inertial")
        i = {k: float(v) for k, v in inertial.find("inertia").attrib.items()}
        inertia = np.array([[i["i" + min(a, b) + max(a, b)] for b in "xyz"] for a in "xyz"])
        parts.append(
            (
                vector(joint.find("origin")),
                vector(joint.find("axis")),
                float(inertial.find("mass").get("value")),
                vector(inertial.find("origin")),
                inertia,
            )
        )
    return parts


def torques(parts, load, q, v, a):
    """Newton and Euler, joint by joint out to the hand and back. `load`: mass and size of a box
    whose lid is on the cups."""
    mass, size = load
    lips = kinematics.TOOL - 0.06
    spin, turn_up, lift = np.zeros(3), np.zeros(3), -GRAVITY
    before, links = np.eye(3), []
    for (origin, axis, *body), angle, speed, faster in zip(parts, q, v, a, strict=True):
        lift = lift + before @ (
            np.cross(before.T @ turn_up, origin)
            + np.cross(before.T @ spin, np.cross(before.T @ spin, origin))
        )
        arm = before @ origin
        before = before @ cv2.Rodrigues(axis * angle)[0]
        along = before @ axis
        turn_up = turn_up + along * faster + np.cross(spin, along * speed)
        spin = spin + along * speed
        links.append((arm, along, before, spin, turn_up, lift, body))
    result, force, moment = [], np.zeros(3), np.zeros(3)
    boxes = np.diag([(size[(i + 1) % 3] ** 2 + size[(i + 2) % 3] ** 2) * mass / 12
                     for i in range(3)])  # fmt: skip
    for number in reversed(range(len(links))):
        arm, along, turn, spin, turn_up, lift, (m, middle, inertia) = links[number]
        bodies = [(m, middle, inertia)]
        if number == len(links) - 1:
            bodies.append((mass, np.array([0, 0, lips + size[2] / 2]), boxes))
        for m, middle, inertia in bodies:
            at = turn @ middle
            push = m * (lift + np.cross(turn_up, at) + np.cross(spin, np.cross(spin, at)))
            world = turn @ inertia @ turn.T
            moment = moment + world @ turn_up + np.cross(spin, world @ spin) + np.cross(at, push)
            force = force + push
        result.append(float(moment @ along))
        moment = moment + np.cross(arm, force)
    return result[::-1]
