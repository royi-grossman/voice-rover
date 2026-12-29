"""Picks a box from the table and puts it down, as an action server.

The camera finds the box, MoveIt plans, the arm's controllers execute. "Stop" freezes the arm and
the base from here, without waiting for the mission or MoveIt. The fingers keep pressing: letting go
of a box half way is not a safe stop.
"""

from __future__ import annotations

import contextlib
import math
import threading
import time
from collections import defaultdict, deque

import numpy as np
import rclpy
from action_msgs.srv import CancelGoal
from apriltag_msgs.msg import AprilTagDetectionArray
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
from geometry_msgs.msg import Pose as PoseMsg
from geometry_msgs.msg import Twist
from moveit_msgs.msg import (
    AttachedCollisionObject,
    CollisionObject,
    Constraints,
    JointConstraint,
    MoveItErrorCodes,
    PlanningScene,
)
from moveit_msgs.srv import (
    ApplyPlanningScene,
    GetCartesianPath,
    GetMotionPlan,
    GetStateValidity,
)
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.event_handler import SubscriptionEventCallbacks
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, JointState, PointCloud2
from sensor_msgs_py import point_cloud2
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from rover_arm import boxes, kinematics, timing, vision
from rover_arm.approach import Leg, Pose, direct, plan, step
from rover_arm.view import View
from rover_arm.vision import matrix
from rover_geometry import Head, seconds
from rover_interfaces.action import HandleBox
from rover_interfaces.msg import ArmState, VoiceCommand

BASE, ODOM = "base_footprint", "odom"
FINGERS = ("gripper_left_joint", "gripper_right_joint")
FINGER_LINKS = ["gripper_left_finger", "gripper_right_finger", "arm_tool_link"]
OPEN = 0.036  # m per finger
PAD_GAP = 0.05  # m between the pads with both fingers at 0
# The left finger stands firm where the side of the box belongs, the right one presses against it
# and tries to go this much further. With both pressing alike, the box slid from side to side at
# every turn, loosened a little each time and fell after nine minutes.
SQUEEZE = 0.008  # m
FINGERTIP = 0.042  # m from the point between the pads down to the end of the fingers
LIFT = 0.12  # m above a grasp before moving sideways
ROOM = 0.015  # m the hand keeps from the box it is going to grip until it is above it
GRIP_HEIGHT = 0.078  # m above the underside of the box; the palm is then 3 mm above its lid
# So the hand goes this much deeper, until the palm rests on the lid. Without that a box from the
# floor swung by up to 28 degrees in five minutes of driving, and one from the table by 33 degrees
# while the arm folded.
DEEPER = 0.004  # m
# On the way a box stands on the robot. Held in the air, it slid down between the pads by 27 mm in
# minutes, until it touched the plate. The palm was then too far above its lid to steady it: it
# swung by 23 and 32 degrees as soon as the arm moved, and one fell over.
ON_PLATE = kinematics.PLATE + GRIP_HEIGHT - DEEPER  # m, the hand when the box stands there
# While the robot drives, the palm keeps off the lid. Pressed onto the plate, the box pushed the
# firm finger aside: 20 mm in five minutes, and it was then held by one edge.
RIDE = ON_PLATE + DEEPER  # m
CLEAR = 0.35  # m to back away from a table or a box that was put down
CLOUD_WAIT = 1.0  # s a look waits for the depth picture before it goes on without
LOOKS = 6  # sightings of a box or a tag before its position is used
PACE = 0.95  # of what the joints can do
NEXT_POSTURE = 0.05  # rad between the postures of a way that are looked at for collisions
HAND_LOOKS = 2  # the same from the hand, near by
HAND_NEARER = 0.01  # m the hand stays on the robot's side of a box to see the tape on that side
PAST_LID = 0.05  # m above the grasp: the fingertips are then 34 mm below the lid
CORRECT_BY = 0.025  # m on the way down: by then the hand is where the wrist camera saw the box
HAND_WAIT = 2.0  # s
SETTLED = 0.2  # s without a movement
ASIDE = 0.6  # m it may still go sideways in front of the table
IN_VIEW = 0.7  # rad to either side: what is there the camera sees without turning the robot
TURNS = 6  # directions to look in for a box that was lost on the way
ON_FLOOR = 0.05  # m: a box whose underside is lower stands on the floor
PUSHED = 0.006  # rad or m the standing robot may move meanwhile
TOUCH = 0.03  # rad a joint may lag behind on the way down before it must have hit something


class Stopped(Exception):
    """Told to stop: by voice, or because the goal was cancelled."""


class Failed(Exception):
    """The message is the end of a spoken sentence: "Sorry, ..."."""

    advice = HandleBox.Result.GIVE_UP


class Lost(Failed):
    """The box was not where it was seen, or is gone from the grip: worth another look."""

    advice = HandleBox.Result.LOOK_AGAIN


class NotAround(Lost):
    advice = HandleBox.Result.LOOK_ELSEWHERE


class NotHere(Failed):
    """The table is out of view, or cannot be reached from here in a straight line."""

    advice = HandleBox.Result.GO_THERE


def yaw_of(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class ArmNode(Node):
    def __init__(self) -> None:
        super().__init__("arm")

        def get(name, default):
            return self.declare_parameter(name, default).value

        self._items = dict(zip(get("items.ids", [20]), get("items.names", ["box"]), strict=True))
        self._hues = dict(zip(self._items, get("items.hues", [2.0]), strict=True))
        self._item_size = get("item_size", [0.09, 0.09, 0.12])
        self._parcel = boxes.Parcel(
            self._item_size[0], self._item_size[2], tuple(get("item_tape", [0.078, 0.104]))
        )
        self._surfaces = get("surfaces", [0.0, 0.425])
        self._table_tag = get("table_tag", 5)
        self._table_tag_size = get("table_tag_size", 0.32)
        self._table_size = get("table_size", [0.4, 0.7])
        self._stand_off = get("stand_off", 0.49)
        self._speed = get("approach_speed", 0.35)
        self._place_ahead = get("place_ahead", 0.58)
        self._max_velocity = get("max_velocity", [1.6, 1.2, 1.4, 2.0, 2.0, 2.4])
        self._max_acceleration = get("max_acceleration", [2.0, 1.6, 2.0, 3.0, 3.0, 3.0])

        self._stop = threading.Event()
        self._busy = threading.Lock()
        self._joints: dict[str, float] = {}
        self._camera: np.ndarray | None = None
        self._looking_since: Time | None = None
        self._searching = threading.Lock()  # one picture at a time, the rest is dropped
        self._cloud: np.ndarray | None = None  # points in odom
        self._seen: dict[int, list[vision.Upright]] = defaultdict(list)
        self._fallen: dict[int, int] = defaultdict(int)
        self._unplaced: dict[str, int] = defaultdict(int)  # pictures without a position, by reason
        self._holding = ""
        self._attached = ""  # what MoveIt believes to be in the hand
        self._stowed = True  # the arm starts folded
        self._retreat: Pose | None = None  # back off to here before driving anywhere
        self._scene: set[str] = set()
        self._anywhere: CollisionObject | None = None  # the table as if full of boxes

        self._group = group = ReentrantCallbackGroup()
        options = {"callback_group": group}
        self._tf = Buffer()
        self._listener = TransformListener(self._tf, self)
        self._plan = self.create_client(GetMotionPlan, "plan_kinematic_path", **options)
        self._valid = self.create_client(GetStateValidity, "check_state_validity", **options)
        self._straight = self.create_client(GetCartesianPath, "compute_cartesian_path", **options)
        self._apply = self.create_client(ApplyPlanningScene, "apply_planning_scene", **options)
        self._arm = ActionClient(
            self, FollowJointTrajectory, "arm_controller/follow_joint_trajectory", **options
        )
        self._halt = self.create_client(
            CancelGoal, "arm_controller/follow_joint_trajectory/_action/cancel_goal", **options
        )
        self._fingers = self.create_publisher(
            JointTrajectory, "gripper_controller/joint_trajectory", 10
        )
        self._velocity = self.create_publisher(Twist, "cmd_vel_nav", 10)
        self._head = Head(self)
        self._head_look = self.create_publisher(String, "camera_head/look", 5)
        self._look_down = False
        self.create_timer(0.5, self._hold_head, **options)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._state = self.create_publisher(ArmState, "arm/state", latched)
        self.create_subscription(JointState, "joint_states", self._on_joints, 20, **options)
        self.create_subscription(CameraInfo, "camera/camera_info", self._on_camera, 1, **options)
        self.create_subscription(
            AprilTagDetectionArray, "detections", self._on_tags, qos_profile_sensor_data, **options
        )
        self.create_timer(0.1, self._watch_grip, **options)
        self.create_subscription(VoiceCommand, "voice/command", self._on_command, 10, **options)
        self._server = ActionServer(
            self,
            HandleBox,
            "arm/handle",
            self._execute,
            goal_callback=self._on_goal,
            cancel_callback=self._on_cancel,
            **options,
        )
        self._view = View(
            self,
            self._tf,
            self._joints,
            {self._table_tag: "table"},
            self._item_size,
            FINGERS,
            PAD_GAP,
            **options,
        )
        self._publish_state()

    # -- inputs ---------------------------------------------------------------------------------

    def create_subscription(self, *args, **kwargs):
        # rclpy's default event handlers only log QoS mismatches. With several threads under Fast
        # DDS they wake the executor again and again until the message is taken: 0.4 instead of
        # 0.06 of a core, and callbacks up to 50 ms late.
        kwargs.setdefault(
            "event_callbacks", SubscriptionEventCallbacks(use_default_callbacks=False)
        )
        return super().create_subscription(*args, **kwargs)

    def _hold_head(self) -> None:
        """The camera head looks up again soon after nobody asks any more."""
        if self._look_down:
            self._head_look.publish(String(data="down"))

    def _on_joints(self, msg: JointState) -> None:
        self._joints.update(zip(msg.name, msg.position, strict=True))

    def _on_camera(self, msg: CameraInfo) -> None:
        self._camera = np.array(msg.k).reshape(3, 3)

    def _on_tags(self, msg: AprilTagDetectionArray) -> None:
        since = self._looking_since
        stamp = Time.from_msg(msg.header.stamp)
        if since is None or self._camera is None or stamp.nanoseconds < since.nanoseconds:
            return
        if not self._head.still(seconds(msg.header.stamp)):
            return
        try:
            transform = self._tf.lookup_transform(ODOM, msg.header.frame_id, stamp).transform
        except TransformException as error:
            self._unplaced[type(error).__name__] += 1
            return
        t = transform.translation
        rotation, translation = matrix(transform.rotation), np.array([t.x, t.y, t.z])
        for tag in msg.detections:
            if tag.id != self._table_tag:
                continue
            corners = [(c.x, c.y) for c in tag.corners]
            poses = vision.tag_poses(corners, self._camera, self._table_tag_size)
            if face := vision.upright(poses, rotation, translation):
                self._seen[tag.id].append(face)

    def _on_cloud(self, msg: PointCloud2) -> None:
        since, stamp = self._looking_since, Time.from_msg(msg.header.stamp)
        if since is None or stamp.nanoseconds < since.nanoseconds:
            return
        if not self._head.still(seconds(msg.header.stamp)):
            return
        try:
            self._cloud = self._points(msg, ODOM, stamp)
        except TransformException as error:
            self._unplaced[type(error).__name__] += 1

    def _on_image(self, msg: Image) -> None:
        """Looks for all boxes in the picture. Which is which their colour tells."""
        since, stamp = self._looking_since, Time.from_msg(msg.header.stamp)
        if since is None or self._camera is None or stamp.nanoseconds < since.nanoseconds:
            return
        if not self._head.still(seconds(msg.header.stamp)):
            return
        cloud = self._cloud
        if cloud is None and stamp.nanoseconds - since.nanoseconds < CLOUD_WAIT * 1e9:
            return
        if not self._searching.acquire(blocking=False):
            return
        try:
            pose = self._tf.lookup_transform(ODOM, msg.header.frame_id, stamp).transform
            t = pose.translation
            eye = np.array([t.x, t.y, t.z])
            camera = boxes.Camera(self._camera, matrix(pose.rotation), eye)
            found = boxes.find(
                vision.picture(msg), self._hues.values(), self._parcel, camera, self._surfaces,
                cloud,
            )  # fmt: skip
            if self._looking_since is not since:  # the robot has moved on meanwhile
                return
            for item, candidates in zip(self._hues, found, strict=True):
                if not candidates:
                    continue
                best = candidates[0]
                if best.lying:
                    self._fallen[item] += 1
                    continue
                self._seen[item].append(best.box)
        except TransformException as error:
            self._unplaced[type(error).__name__] += 1
        finally:
            self._searching.release()

    def _on_command(self, msg: VoiceCommand) -> None:
        if msg.action == VoiceCommand.STOP:
            self._freeze()

    def _on_goal(self, _) -> GoalResponse:
        return GoalResponse.REJECT if self._busy.locked() else GoalResponse.ACCEPT

    def _on_cancel(self, _) -> CancelResponse:
        self._freeze()
        return CancelResponse.ACCEPT

    def _freeze(self) -> None:
        """The arm holds where it is, the base stops. Works whoever is moving the arm."""
        self._stop.set()
        if self._halt.service_is_ready():
            self._halt.call_async(CancelGoal.Request())
        if self._busy.locked():
            self._velocity.publish(Twist())

    # -- the task -------------------------------------------------------------------------------

    def _execute(self, handle):
        result = HandleBox.Result()
        with self._busy:
            self._stop.clear()
            self._handle = handle
            goal = handle.request
            self._view.begin(goal.item or self._holding)
            try:
                if handle.is_cancel_requested:
                    raise Stopped
                self._ready()
                self._look_down = goal.task != HandleBox.Goal.STOW
                self._hold_head()
                if self._attached and not self._holding:  # lost on the way
                    self._detach(self._attached)
                if goal.task == HandleBox.Goal.PICK:
                    self._pick(goal.item, goal.target if goal.has_target else None, goal.here)
                elif goal.task == HandleBox.Goal.PLACE:
                    self._put_down(goal.target if goal.has_target else None)
                else:
                    self._stow()
                handle.succeed()
            except Stopped:
                self.get_logger().info("stopped")
                # A "stop" heard here first arrives as a cancellation a moment later.
                self._pause(1.0, lambda: handle.is_cancel_requested, stoppable=False)
                handle.canceled() if handle.is_cancel_requested else handle.abort()
            except Failed as failure:
                self.get_logger().warning(str(failure))
                result.message, result.advice = str(failure), failure.advice
                if goal.last_try or not result.advice:
                    self._fold_away()
                if handle.is_cancel_requested:
                    handle.canceled()
                else:
                    handle.abort()
            finally:
                self._looking_since = None
                self._look_down = False
                self._velocity.publish(Twist())
                self._view.end()
                self._publish_state()
        return result

    def _ready(self) -> None:
        clients = (self._plan, self._valid, self._straight, self._apply)
        if not all(c.wait_for_service(timeout_sec=20.0) for c in clients):
            raise Failed("my arm is not ready")
        if not self._arm.wait_for_server(timeout_sec=20.0) or FINGERS[0] not in self._joints:
            raise Failed("my arm is not ready")

    def _pick(self, name: str, target, here: bool) -> None:
        if self._holding:
            if self._holding == name:
                return self._stow()
            raise Failed(f"I am still holding the {self._holding}")
        ids = [i for i, item in self._items.items() if item == name]
        if not ids:
            raise Failed(f"I don't know a {name}")
        self._stow()

        self._stage("looking")
        self._looking_since = None
        table = None if here else self._find_table(target)
        box = self._search(ids[0], name) if here else self._look(ids[0])
        if box is None:
            if self._has_fallen(ids[0]):
                raise Failed(f"the {name} has fallen over, and I can't pick it up like that")
            raise Failed(f"I don't see the {name} here")
        others = [
            vision.combine_boxes(self._seen[i])
            for i in self._items
            if i != ids[0] and len(self._seen[i]) >= LOOKS // 2
        ]
        self._view.target = (box.x, box.y, box.z + self._item_size[2] / 2)
        self.get_logger().info(f"{name} at {box}, table at {table}")

        self._stage("approaching")
        robot = self._robot()
        if box.z < ON_FLOOR:
            table = None
            heading = math.atan2(box.y - robot.y, box.x - robot.x)
            far = math.hypot(box.x - robot.x, box.y - robot.y) - self._place_ahead
            stand = (robot.x + far * math.cos(heading), robot.y + far * math.sin(heading))
            self._drive([Leg(yaw=heading), Leg(to=stand)])
        elif table is None:
            # Somebody has put it back. Only from in front of it can the arm reach over the table.
            raise NotAround(f"the {name} isn't on the floor")
        else:
            legs = self._way_to(robot, table, box)
            self._drive(legs)
            if any(leg.to for leg in legs):
                self._retreat = Pose(*self._robot().out(-CLEAR, 0.0), self._robot().yaw)
        self._grasp(name, box, box.z, table, others)

    def _find_table(self, target) -> vision.Upright:
        if target is not None:  # the last turn of the journey may not have happened yet
            ahead, left = self._robot().into(*self._in_odom(target))
            if abs(math.atan2(left, ahead)) > IN_VIEW:
                self._drive([Leg(yaw=self._robot().yaw + math.atan2(left, ahead))])
        table = self._look(self._table_tag)
        if table is None:
            raise NotHere("I can't see the table")
        return table

    def _way_to(self, robot: Pose, table: vision.Upright, box: vision.Upright) -> list[Leg]:
        """Straight to where the arm reaches the box, if there is such a way."""
        edge = Pose(table.x, table.y, table.yaw)
        legs = direct(robot, edge, (box.x, box.y), self._speed)
        if legs is None:
            _, along = edge.into(box.x, box.y)
            stand = self._facing(table, self._stand_off, along)
            if math.hypot(stand.x - robot.x, stand.y - robot.y) > ASIDE:
                raise NotHere("I can't get to the table from here")
            legs = plan(robot, stand)
        self.get_logger().info(f"from {robot}: {legs}")
        return legs

    def _search(self, tag: int, name: str) -> vision.Upright:
        """Turns round until it sees the box."""
        start = self._robot().yaw
        for turn in range(TURNS):
            if turn:
                self._drive([Leg(yaw=kinematics.wrap(start + turn * math.tau / TURNS))])
                self._looking_since = None
            box = self._look(tag, seconds=2.0)
            if self._has_fallen(tag):
                raise Failed(f"the {name} has fallen over, and I can't pick it up like that")
            if box is not None:
                return box
        raise NotAround(f"I can't find the {name} here")

    def _grasp(self, name: str, box, bottom: float, table, others: list) -> None:
        self._stage("gripping")
        robot = self._robot()
        x, y = robot.into(box.x, box.y)
        yaw = self._square(box.yaw - robot.yaw)
        blocks = [
            self._block(
                f"other_{i}",
                *robot.into(o.x, o.y),
                o.z + self._item_size[2],
                o.yaw - robot.yaw,
                self._item_size,
            )
            for i, o in enumerate(others)
        ]
        if table:
            turned = table.yaw - robot.yaw
            middle = Pose(*robot.into(table.x, table.y), turned).out(-self._table_size[0] / 2, 0.0)
            top = bottom - 0.002
            blocks.append(self._block("table", *middle, top, turned, (*self._table_size, top)))
            full = top + self._item_size[2] + 0.02
            size = (*self._table_size, full)
            self._anywhere = self._block("table", *middle, full, turned, size)
        size = [v + 2 * ROOM for v in self._item_size[:2]] + [self._item_size[2] + ROOM]
        wanted = self._block("wanted", x, y, bottom + size[2], yaw, size)
        self._set_scene([*blocks, wanted])
        self._stowed = False
        self._publish_state()
        self._grip(OPEN, wait=False)
        grasp = bottom + GRIP_HEIGHT - DEEPER
        hover = (x - HAND_NEARER * math.cos(yaw), y - HAND_NEARER * math.sin(yaw))
        self._move_above(*hover, grasp + LIFT, yaw)
        if near := self._look_from_hand(name, box):
            x, y = robot.into(near.x, near.y)
            yaw = self._square(near.yaw - robot.yaw)
        self._set_scene(blocks)
        self._line(x, y, grasp + LIFT - CORRECT_BY, yaw)
        # Slowly until the fingertips are past the edge of the lid. At 2.5 cm/s a box touched at
        # its edge rocks back instead of toppling. Below it, nothing is left to touch but the lid.
        touched = self._line(x, y, grasp + PAST_LID, yaw, feel=0.05) or self._line(
            x, y, grasp, yaw, feel=0.12
        )
        if not touched:  # else closing the fingers would push over what is under them
            self._close()
        if touched or not self._grips():
            raise Lost(f"the {name} isn't where I saw it")
        self._holding = name
        self._view.target = None
        self._view.boxes.pop(name, None)
        self._publish_state()
        self._attach(name, GRIP_HEIGHT)
        self._line(x, y, grasp + LIFT, yaw)
        self._stow()

    def _facing(self, table: vision.Upright, distance: float, along: float) -> Pose:
        """Square to the table, in front of a point `along` its edge."""
        x, y = Pose(table.x, table.y, table.yaw).out(distance, along)
        return Pose(x, y, kinematics.wrap(table.yaw + math.pi))

    def _put_down(self, target) -> None:
        if not self._holding:
            raise Failed("I'm not holding anything")
        name = self._holding
        self._stage("placing")
        x, y = self._free_spot(target)
        robot = self._robot()
        self._view.target = (*robot.out(x, y), self._item_size[2] / 2)
        pan = math.atan2(y, x - kinematics.BASE_X)
        self._retreat = Pose(*robot.out(-CLEAR, 0.0), robot.yaw)
        self._set_scene([])
        self._stowed = False
        self._publish_state()
        self._move_above(x, y, GRIP_HEIGHT + LIFT, pan)
        if not self._grips():
            self._lost(name)
        # Down to the floor and a touch further: the robot leans forward by a few millimetres when
        # the arm is stretched, and a box that is let go in the air may topple.
        self._line(x, y, GRIP_HEIGHT - 0.003, pan)
        self._grip((self._item_size[0] - PAD_GAP) / 2 + 0.004, rest=0.2)
        self._grip(OPEN, rest=0.2)
        self._holding = ""
        self._view.target = None
        self._publish_state()
        self._detach(name, forget=False)  # stays in the scene: the arm must not sweep it over
        self._scene.add(name)
        self._stow()  # straight up first
        if not self._stands(name):
            raise Failed(f"I put the {name} down, but it is not standing upright")

    def _stands(self, name: str) -> bool:
        """Looks at a box that was just put down. The fingers cannot tell: a box that turned over
        between them is just as wide. On its side its tape runs the other way or is not seen.
        """
        tag = next(i for i, item in self._items.items() if item == name)
        self._looking_since = None
        seen = self._look(tag, seconds=3.0, enough=LOOKS // 2)
        turned = self._has_fallen(tag)
        self.get_logger().info(f"{name} on the floor: at {seen}, on its side: {turned}")
        return seen is not None and not turned

    def _stow(self) -> None:
        """Folds the arm and backs away from whatever it was reaching for."""
        if not self._stowed:
            self._stage("folding")
            tcp = self._tcp()
            if tcp[2] < 0.6 and tcp[0] > 0.3:  # after a miss or a stop, possibly between things
                # Higher than a box: a moved one was swept off the table by a lower lift.
                up = tcp[2] + LIFT
                if self._anywhere and not self._holding:
                    up = max(tcp[2], 2 * self._anywhere.pose.position.z + FINGERTIP + 0.015)
                self._line(tcp[0], tcp[1], up, None, best_effort=True)
            if self._anywhere and not self._holding:
                self._set_scene([self._anywhere])
            # Above a box it let go of on the floor, the robot can back away while the arm folds.
            leg = None if self._holding or self._anywhere else self._way_back()
            self._joint_move(kinematics.TRAVEL, leg)
            self._stowed, self._anywhere = True, None
            if self._holding:
                self._line(*kinematics.TRAVEL_TCP[:2], RIDE, kinematics.TRAVEL_YAW)
            self._publish_state()
        if self._holding and not self._grips():
            self._lost(self._holding)
        if self._retreat:
            if leg := self._way_back():
                self._drive([leg])
            self._retreat = None

    def _way_back(self) -> Leg | None:
        """Straight back only: the robot sees nothing behind itself but what the lidar sees."""
        if self._retreat is None:
            return None
        robot = self._robot()
        back, _ = robot.into(self._retreat.x, self._retreat.y)
        return Leg(to=robot.out(max(back, -CLEAR), 0.0)) if back < -0.02 else None

    def _fold_away(self) -> None:
        """After giving up. Failing at this as well changes nothing about the answer."""
        try:
            self._stow()
        except (Failed, Stopped) as error:
            self.get_logger().warning(f"not folded: {error}")

    def _watch_grip(self) -> None:
        """Notices on the way that the box is gone."""
        if self._holding and not self._busy.locked() and not self._grips():
            self.get_logger().warning(f"lost the {self._holding}")
            self._holding = ""
            self._publish_state()

    def _lost(self, name: str) -> None:
        self._holding = ""
        self._detach(name, forget=True)
        self._publish_state()
        raise Lost(f"I lost the {name}")

    # -- seeing ---------------------------------------------------------------------------------

    def _look(self, tag: int, seconds: float = 6.0, enough=LOOKS) -> vision.Upright | None:
        if self._looking_since is None:
            self._settle()
            self._seen.clear()
            self._fallen.clear()
            self._unplaced.clear()
            self._looking_since = self.get_clock().now()
            self._cloud = None
        with self._pictures() if tag != self._table_tag else contextlib.nullcontext():
            self._pause(
                seconds, lambda: len(self._seen[tag]) >= enough or self._fallen[tag] >= 2 * LOOKS
            )
        for item, name in self._items.items():
            if len(self._seen[item]) >= LOOKS // 2:
                self._view.boxes[name] = vision.combine_boxes(self._seen[item][:])
        found = self._seen[tag]
        if len(found) < LOOKS // 2:
            seen = {i: len(v) for i, v in self._seen.items() if v}
            self.get_logger().info(
                f"{self._items.get(tag, 'table')} not seen from {self._robot()}: {seen}, "
                f"fallen {dict(self._fallen)}, unplaced {dict(self._unplaced)}"
            )
            return None
        return (vision.combine if tag == self._table_tag else vision.combine_boxes)(found[:])

    def _settle(self, head: bool = True) -> None:
        """Until the robot stands and, with `head`, its camera looks down."""
        last, since = self._robot(), self._now()

        def still() -> bool:
            nonlocal last, since
            robot = self._robot()
            turned = abs(kinematics.wrap(robot.yaw - last.yaw))
            if math.hypot(robot.x - last.x, robot.y - last.y) > 0.001 or turned > 0.002:
                last, since = robot, self._now()
            state = self._head.state
            looks = not head or state is None or (state.view == "down" and not state.moving)
            return looks and self._now() - since > SETTLED

        if not self._pause(5.0, still):
            self.get_logger().warning("not standing still, or the camera head does not turn")

    def _look_from_hand(self, name: str, box: vision.Upright) -> vision.Upright | None:
        """Where the box under the hand stands, in odom. On the way here the wheels slip unnoticed:
        the hand came down up to 18 mm beside a box, and the open fingers leave only 16 mm."""
        hue = next(h for i, h in self._hues.items() if self._items[i] == name)
        pictures, cameras, found = deque(maxlen=1), deque(maxlen=1), []
        options = {"callback_group": self._group}
        subscriptions = [
            self.create_subscription(kind, f"wrist_camera/{topic}", keep, qos, **options)
            for kind, topic, keep, qos in (  # rclpy takes no built-in method as a callback
                (Image, "image_raw", lambda msg: pictures.append(msg), qos_profile_sensor_data),
                (CameraInfo, "camera_info", lambda msg: cameras.append(msg), 1),
            )
        ]
        try:
            self._pause(SETTLED)  # the arm swings a little when it stops
            since = self.get_clock().now().nanoseconds
            end = self._now() + HAND_WAIT
            while len(found) < HAND_LOOKS and self._pause(
                max(end - self._now(), 0.0), lambda: pictures and cameras
            ):
                picture = pictures.pop()
                stamp = Time.from_msg(picture.header.stamp)
                if stamp.nanoseconds < since:
                    continue
                known = (ODOM, picture.header.frame_id, stamp)
                if not self._pause(0.3, lambda known=known: self._tf.can_transform(*known)):
                    continue
                pose = self._tf.lookup_transform(*known).transform
                t = pose.translation
                camera = boxes.Camera(
                    np.array(cameras[0].k).reshape(3, 3),
                    matrix(pose.rotation),
                    np.array([t.x, t.y, t.z]),
                )
                if near := boxes.closer(vision.picture(picture), hue, self._parcel, camera, box):
                    found.append(near)
        finally:
            for subscription in subscriptions:
                self.destroy_subscription(subscription)
        if not found:
            self.get_logger().warning(f"the {name} is not seen from the hand")
            return None
        near = vision.combine_boxes(found)
        aside = math.hypot(near.x - box.x, near.y - box.y) * 1000
        turned = math.degrees(math.remainder(near.yaw - box.yaw, math.pi / 2))
        self.get_logger().info(f"from the hand {aside:.0f} mm and {turned:.0f} degrees from there")
        return near

    @contextlib.contextmanager
    def _pictures(self):
        """Pictures and depth arrive only meanwhile: both cost time."""
        options = {"callback_group": self._group}
        subscriptions = [
            self.create_subscription(kind, topic, callback, qos_profile_sensor_data, **options)
            for kind, topic, callback in (
                (PointCloud2, "camera/points", self._on_cloud),
                (Image, "camera/image_raw", self._on_image),
            )
        ]
        try:
            yield
        finally:
            for subscription in subscriptions:
                self.destroy_subscription(subscription)

    def _has_fallen(self, tag: int) -> bool:
        return self._fallen[tag] >= LOOKS // 2

    def _in_odom(self, target) -> tuple[float, float]:
        try:
            t = self._tf.lookup_transform(ODOM, target.header.frame_id, Time()).transform
        except TransformException as error:
            raise Failed("I have lost my position") from error
        p = target.pose.position
        return Pose(t.translation.x, t.translation.y, yaw_of(t.rotation)).out(p.x, p.y)

    def _free_spot(self, target) -> tuple[float, float]:
        """Turns and drives until the target, or a free spot beside it, is just ahead."""
        ahead, robot = self._place_ahead, self._robot()
        spot = robot.out(ahead, 0.0)
        if target is not None:
            wanted = self._in_odom(target)
            distance = math.hypot(wanted[0] - robot.x, wanted[1] - robot.y)
            # From too near or too far, it goes where the robot happens to look.
            if 0.2 < distance < 2.0:
                spot = wanted
                heading = math.atan2(spot[1] - robot.y, spot[0] - robot.x)
                self._drive([Leg(yaw=heading)])
                robot = self._robot()
        points = self._floor_points()
        radius = math.hypot(self._item_size[0], self._item_size[1]) / 2 + 0.03
        x, y = robot.into(*spot)
        for side in (0.0, 0.18, -0.18, 0.36, -0.36):
            if not vision.occupied(points, x, y + side, radius):
                break
        else:
            raise Failed("there is no room to put it down")
        spot = robot.out(x, y + side)
        heading = math.atan2(spot[1] - robot.y, spot[0] - robot.x)
        far = math.hypot(x, y + side) - ahead
        stand = (robot.x + far * math.cos(heading), robot.y + far * math.sin(heading))
        self._drive([Leg(yaw=heading), Leg(to=stand)])
        return self._robot().into(*spot)

    def _floor_points(self) -> np.ndarray:
        """The latest depth picture as points in the robot's frame."""
        self._settle()
        clouds = []
        # Received only now: every cloud costs time.
        subscription = self.create_subscription(
            PointCloud2, "camera/points", clouds.append, qos_profile_sensor_data
        )
        try:
            self._pause(3.0, lambda: len(clouds) >= 2)
        finally:
            self.destroy_subscription(subscription)
        if not clouds:
            raise Failed("I can't see the floor")
        try:
            return self._points(clouds[-1], BASE, Time())
        except TransformException as error:
            raise Failed("I can't see the floor") from error

    def _points(self, cloud: PointCloud2, frame: str, when: Time) -> np.ndarray:
        """A depth picture as points in a frame."""
        t = self._tf.lookup_transform(frame, cloud.header.frame_id, when).transform
        points = point_cloud2.read_points_numpy(cloud, ("x", "y", "z"), skip_nans=True)
        points = points[np.isfinite(points).all(axis=1)]
        eye = np.array([t.translation.x, t.translation.y, t.translation.z])
        return points @ matrix(t.rotation).T + eye

    # -- driving --------------------------------------------------------------------------------

    def _robot(self) -> Pose:
        try:
            t = self._tf.lookup_transform(ODOM, BASE, Time()).transform
        except TransformException as error:
            raise Failed("I have lost my position") from error
        return Pose(t.translation.x, t.translation.y, yaw_of(t.rotation))

    def _move(self, command: tuple[float, float]) -> None:
        twist = Twist()
        twist.linear.x, twist.angular.z = command
        self._velocity.publish(twist)

    def _drive(self, legs: list[Leg]) -> None:
        """Through the smoother and the collision monitor, like Nav2's own commands."""
        for leg in legs:
            began, moved, last = self._now(), self._now(), self._robot()
            while (command := step(self._robot(), leg, self._speed)) is not None:
                self._check()
                robot = self._robot()
                turned = abs(kinematics.wrap(robot.yaw - last.yaw))
                if math.hypot(robot.x - last.x, robot.y - last.y) > 0.01 or turned > 0.03:
                    moved, last = self._now(), robot
                if self._now() - moved > 8.0 or self._now() - began > 40.0:
                    raise Failed("something is in my way")
                self._move(command)
                time.sleep(0.03)
            self._velocity.publish(Twist())
        self._settle(head=False)

    # -- the arm --------------------------------------------------------------------------------

    def _square(self, yaw: float) -> float:
        """A box looks the same every quarter turn: the one nearest to straight ahead."""
        return math.remainder(yaw, math.pi / 2)

    def _tcp(self) -> tuple[float, float, float]:
        return kinematics.position([self._joints[j] for j in kinematics.JOINTS])

    def _move_above(self, x: float, y: float, z: float, yaw: float) -> None:
        joints = kinematics.reach_down(x, y, z, yaw)
        if joints is None:
            raise Failed("I can't reach that far")
        self._joint_move(joints)

    def _joint_move(self, joints, leg: Leg | None = None) -> None:
        """Without tilting what is in the hand, if there is such a way; else however MoveIt can."""
        x, y, z = kinematics.TRAVEL_TCP
        tcp = self._tcp()
        if self._holding and math.dist(tcp[:2], (x, y)) < 0.02 and tcp[2] < z - 0.002:
            self._grip_again()
            self._line(x, y, z, kinematics.TRAVEL_YAW)  # off the plate first
        now = [self._joints[j] for j in kinematics.JOINTS]
        for way in kinematics.ways(now, joints):
            limits = (PACE * np.array(v) for v in (self._max_velocity, self._max_acceleration))
            path = timing.through(way, *limits)
            if self._free(path[1]):
                self._follow(self._trajectory(kinematics.JOINTS, path), leg=leg)
                return
        self.get_logger().info("no simple way, MoveIt looks for one")
        request = GetMotionPlan.Request()
        r = request.motion_plan_request
        r.group_name = "arm"
        r.start_state.is_diff = True
        r.num_planning_attempts = 2
        r.allowed_planning_time = 3.0
        r.max_velocity_scaling_factor = r.max_acceleration_scaling_factor = PACE
        r.goal_constraints = [
            Constraints(
                joint_constraints=[
                    JointConstraint(
                        joint_name=n,
                        position=q,
                        tolerance_above=0.002,
                        tolerance_below=0.002,
                        weight=1.0,
                    )  # fmt: skip
                    for n, q in zip(kinematics.JOINTS, joints, strict=True)
                ]
            )
        ]
        for _ in range(3):
            response = self._call(self._plan, request).motion_plan_response
            if response.error_code.val == MoveItErrorCodes.SUCCESS:
                self._follow(self._gentle(response.trajectory.joint_trajectory))
                return
            self.get_logger().warning(f"no plan: MoveIt error {response.error_code.val}")
        raise Failed("I can't find a way for my arm")

    def _free(self, path: np.ndarray) -> bool:
        """Whether the arm, with what it holds, hits nothing in any of these postures."""
        requests, last = [], path[0]
        for i, posture in enumerate(path, 1):
            if i == len(path) or np.abs(posture - last).max() > NEXT_POSTURE:
                request, last = GetStateValidity.Request(group_name="arm"), posture
                request.robot_state.is_diff = True
                request.robot_state.joint_state.name = list(kinematics.JOINTS)
                request.robot_state.joint_state.position = posture.tolist()
                requests.append(request)
        for i in range(0, len(requests), 8):  # the queue of a service holds ten
            self._check()
            answers = [self._valid.call_async(r) for r in requests[i : i + 8]]
            if not all([self._wait(answer, 20.0).valid for answer in answers]):
                return False
        return True

    def _line(self, x, y, z, yaw, best_effort: bool = False, feel: float = 0.0) -> bool:
        """Straight up or down, the gripper pointing down.

        `feel`, a share of the full speed: stop at what is in the way, and say whether there was
        something.
        """
        request = GetCartesianPath.Request()
        request.header.frame_id = BASE
        request.group_name, request.link_name = "arm", "arm_tcp"
        request.start_state.is_diff = True
        request.max_step, request.avoid_collisions = 0.01, False
        request.max_velocity_scaling_factor = feel or 0.8
        request.max_acceleration_scaling_factor = 0.4 if feel else 0.8
        pose = PoseMsg()
        pose.position.x, pose.position.y, pose.position.z = float(x), float(y), float(z)
        if yaw is None:
            pan, tool = (self._joints[j] for j in (kinematics.JOINTS[0], kinematics.JOINTS[5]))
            yaw = pan - tool
        else:
            joints = kinematics.reach_down(x, y, z, yaw)
            if joints is None:
                raise Failed("I can't reach that far")
            yaw = joints[0] - joints[5]
        # Half a turn about x, then the yaw: z points down.
        pose.orientation.x, pose.orientation.y = -math.sin(yaw / 2), math.cos(yaw / 2)
        pose.orientation.z = pose.orientation.w = 0.0
        request.waypoints = [pose]
        response = self._call(self._straight, request)
        if response.fraction < 0.99 and not best_effort:
            self.get_logger().warning(f"straight line only {response.fraction:.2f}")
            raise Failed("I can't reach it in a straight line")
        return self._follow(self._gentle(response.solution.joint_trajectory), feel > 0)

    def _follow(self, trajectory: JointTrajectory, feel: bool = False, leg=None) -> bool:
        """`leg`: driven meanwhile, as far as the time allows."""
        self._check()
        if len(trajectory.points) < 2:
            return False
        self._view.plan(trajectory)
        goal = FollowJointTrajectory.Goal(trajectory=trajectory)
        if feel:
            goal.path_tolerance = [
                JointTolerance(name=j, position=TOUCH) for j in kinematics.JOINTS
            ]
        handle = self._wait(self._arm.send_goal_async(goal), 10.0)
        if not handle.accepted:
            raise Failed("my arm refused to move")
        if self._stop.is_set():  # said while the goal was on its way
            handle.cancel_goal_async()
            raise Stopped
        last = trajectory.points[-1].time_from_start
        result, name = handle.get_result_async(), self._holding
        gone = [0]
        start = self._robot() if feel else None

        def over() -> bool:
            gone[0] = gone[0] + 1 if name and not self._grips() else 0
            if leg:
                self._move(step(self._robot(), leg, self._speed) or (0.0, 0.0))
            return result.done() or gone[0] > 5 or (feel and self._pushed(start))

        if not self._pause(last.sec + 15.0, over):
            raise Failed("my arm does not answer")
        if gone[0] > 5:  # pulled out or slipped: stop here instead of finishing the show
            handle.cancel_goal_async()
            self._lost(name)
        if not result.done():
            handle.cancel_goal_async()
            self._pause(1.0, result.done)
            self.get_logger().info("touched something on the way down")
            return True
        outcome = result.result().result
        if feel and outcome.error_code == outcome.PATH_TOLERANCE_VIOLATED:
            self.get_logger().info("touched something on the way down")
            return True
        if outcome.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            self._check()
            self.get_logger().warning(f"arm controller: {outcome.error_string}")
            raise Failed("my arm got stuck")
        return False

    def _pushed(self, start: Pose) -> bool:
        """The arm is stiff: when the hand comes down on an edge, it is the robot that turns."""
        robot = self._robot()
        turned = abs(kinematics.wrap(robot.yaw - start.yaw))
        return turned > PUSHED or math.hypot(robot.x - start.x, robot.y - start.y) > PUSHED

    def _gentle(self, trajectory: JointTrajectory) -> JointTrajectory:
        """The planned path with a speed that swells and fades."""
        points = trajectory.points
        if len(points) < 2:
            return trajectory
        order = [kinematics.JOINTS.index(name) for name in trajectory.joint_names]
        since = [p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in points]
        path = timing.gentle(
            since,
            [p.positions for p in points],
            [p.velocities for p in points],
            np.array(self._max_velocity)[order],
            np.array(self._max_acceleration)[order],
        )
        return self._trajectory(trajectory.joint_names, path)

    def _trajectory(self, joints, path) -> JointTrajectory:
        times, *rows = path
        result = JointTrajectory(joint_names=list(joints))
        for t, q, v, a in zip(times, *(row.tolist() for row in rows), strict=True):
            point = JointTrajectoryPoint(positions=q, velocities=v, accelerations=a)
            point.time_from_start = Duration(sec=int(t), nanosec=int(t % 1 * 1e9))
            result.points.append(point)
        return result

    def _grip(self, opening: float, seconds=0.6, press=0.0, rest=0.6, wait=True) -> None:
        self._check()
        point = JointTrajectoryPoint(positions=[opening, opening - press])
        point.time_from_start = Duration(sec=int(seconds), nanosec=int(seconds % 1 * 1e9))
        self._fingers.publish(JointTrajectory(joint_names=list(FINGERS), points=[point]))
        if wait:
            self._pause(seconds + rest)

    def _close(self) -> None:
        self._grip((self._item_size[0] - PAD_GAP) / 2, press=SQUEEZE, rest=0.4)

    def _grip_again(self) -> None:
        """Before the box leaves the plate: straight between the pads, the palm on its lid."""
        self._line(*kinematics.TRAVEL_TCP[:2], ON_PLATE, kinematics.TRAVEL_YAW)
        self._grip((self._item_size[0] - PAD_GAP) / 2 + 0.004, seconds=0.3, rest=0.1)
        self._close()

    def _grips(self) -> bool:
        """The box keeps the fingers from getting where they want to go."""
        width = PAD_GAP + sum(self._joints[f] for f in FINGERS)
        return width > self._item_size[0] - SQUEEZE / 2

    # -- the planning scene ---------------------------------------------------------------------

    def _block(self, name, x, y, top, yaw, size) -> CollisionObject:
        block = CollisionObject(id=name, operation=CollisionObject.ADD)
        block.header.frame_id = BASE
        block.primitives = [
            SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[float(v) for v in size])
        ]
        block.pose.position.x, block.pose.position.y = float(x), float(y)
        block.pose.position.z = float(top - size[2] / 2)
        block.pose.orientation.z, block.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return block

    def _set_scene(self, blocks: list[CollisionObject]) -> None:
        floor = self._block("floor", 0.0, 0.0, -0.005, 0.0, (3.0, 3.0, 0.02))
        blocks = [floor, *blocks]
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        for old in self._scene - {b.id for b in blocks}:
            gone = CollisionObject(id=old, operation=CollisionObject.REMOVE)
            gone.header.frame_id = BASE
            scene.world.collision_objects.append(gone)
        scene.world.collision_objects += blocks
        self._scene = {b.id for b in blocks}
        self._call(self._apply, ApplyPlanningScene.Request(scene=scene))

    def _attach(self, name: str, grip: float) -> None:
        self._attached = name
        held = AttachedCollisionObject(link_name="arm_tcp", touch_links=FINGER_LINKS)
        held.object.id = name
        held.object.header.frame_id = "arm_tcp"
        size = [v - 0.004 for v in self._item_size]
        held.object.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=size)]
        held.object.pose.position.z = grip - self._item_size[2] / 2  # tcp z points down
        held.object.pose.orientation.w = 1.0
        held.object.operation = CollisionObject.ADD
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [held]
        self._call(self._apply, ApplyPlanningScene.Request(scene=scene))

    def _detach(self, name: str, forget: bool = True) -> None:
        self._attached = ""
        held = AttachedCollisionObject(link_name="arm_tcp")
        held.object.id = name
        held.object.operation = CollisionObject.REMOVE
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [held]
        self._call(self._apply, ApplyPlanningScene.Request(scene=scene))
        if forget:  # detaching leaves it in the world
            scene = PlanningScene(is_diff=True)
            gone = CollisionObject(id=name, operation=CollisionObject.REMOVE)
            gone.header.frame_id = BASE
            scene.world.collision_objects = [gone]
            self._call(self._apply, ApplyPlanningScene.Request(scene=scene))

    # -- helpers --------------------------------------------------------------------------------

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _check(self) -> None:
        if self._stop.is_set() or not rclpy.ok():
            raise Stopped

    def _pause(self, seconds: float, until=lambda: False, stoppable: bool = True) -> bool:
        """Waits in simulated time, until a condition holds."""
        start = self._now()
        while not until():
            if stoppable:
                self._check()
            if self._now() - start > seconds or not rclpy.ok():
                return False
            time.sleep(0.01)
        return True

    def _wait(self, future, seconds: float):
        if not self._pause(seconds, future.done):
            raise Failed("my arm does not answer")
        return future.result()

    def _call(self, client, request):
        self._check()
        return self._wait(client.call_async(request), 20.0)

    def _stage(self, text: str) -> None:
        self.get_logger().info(text)
        self._view.stage = text
        self._handle.publish_feedback(HandleBox.Feedback(stage=text))

    def _publish_state(self) -> None:
        self._state.publish(ArmState(stowed=self._stowed, holding=self._holding))


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = ArmNode()
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
