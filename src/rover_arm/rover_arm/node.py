"""Picks a box from the table and puts it down, as an action server.

The camera finds the box, MoveIt plans, the arm's controllers execute. "Stop" freezes the arm and
the base from here, without waiting for the mission or MoveIt. The cups keep holding: letting go
of a box half way is not a safe stop.
"""

from __future__ import annotations

import contextlib
import itertools
import math
import threading
import time
from collections import defaultdict, deque
from pathlib import Path

import numpy as np
import rclpy
from action_msgs.srv import CancelGoal
from apriltag_msgs.msg import AprilTagDetectionArray
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
from geometry_msgs.msg import Twist, Vector3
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
    GetMotionPlan,
    GetStateValidity,
)
from nav_msgs.msg import OccupancyGrid
from rclpy import duration
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.event_handler import SubscriptionEventCallbacks
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, PointCloud2
from sensor_msgs_py import point_cloud2
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Bool, Float32, String
from tf2_ros import Buffer, TransformException, TransformListener
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from rover_arm import boxes, grip, kinematics, piling, timing, vision
from rover_arm.approach import REACH, TURNING, Leg, Pose, after, direct, plan, step
from rover_arm.tilt import Tilt
from rover_arm.view import View
from rover_arm.vision import matrix
from rover_geometry import Head, seconds
from rover_interfaces.action import HandleBox
from rover_interfaces.msg import ArmState, PersonArray, VoiceCommand
from rover_stacking import pile
from rover_stacking.area import Area, Look, ground
from rover_stacking.yard import Floor, Refused, Unseen

# As maps are sent: the last one is kept for whoever comes later.
MAP = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
BASE, ODOM = "base_footprint", "odom"
RATES = ("velocity", "acceleration")
HAND_LINKS = ["arm_tool_link"]
HELD = 20.0  # kPa: a box is on the cups. Without one the pump gets to about 4, with one to 40.
LOOSE = 2.0  # kPa: no longer
SEAL = 0.5  # s the vacuum may take to build up or to go
PRESS = 0.004  # m further than the lid is thought to be, as far as the arm goes to find it
LIFT = 0.10  # m above a lid before moving sideways
HIGH = 0.6  # m of the hand above the floor: over every box
OVER = 0.015  # m between a held box and the boxes it is carried over
FEEL = 0.06  # m/s of the hand on the last bit down
SAME_STAND = 0.03  # m: another slot is that near, so it stands right for that one as well
BY_TAPE, MOST_TAPES = 0.45, 40  # m around a slot, and how many boxes there tell where the pile is
FAR = 1.5  # m from the robot: what is further away the arm does not get to
FURTHEST_BACK = 0.6  # m, the longest run-up
AROUND = 4.5  # m around the square: so much of the map it looks at
BESIDE_SQUARE = np.array([(0.43, 0.7), (0.43, -0.7)])  # something there: no room for more piles
NEAR_SQUARE = 0.45  # m around the middle of a square: what is of interest there
ROOM, ROOM_BESIDE = 0.025, 0.01  # m, over and beside a box higher than where the next one goes
NARROWER = 0.004  # m on every side of a box in a pile, to check for collisions: gaps are small
AROUND_BOX = 0.015  # m the hand keeps from the box it is going to take until it is above it
OVER_LID = 0.015  # m: from here on slowly
APART = 0.03  # m: the sign is less wrong than that
QUICK = 0.5, 1.2  # m/s and rad/s, to a pile with nobody near, where the way is known to be clear
# m from the middle of the robot to the edge of a table and to a box on the floor, before it drives
# anywhere: Nav2 wants 0.5 m around the robot. If it stands nearer it backs away first.
CLEAR_TABLE, CLEAR_BOX = 0.70, 0.65
EXACT = 0.012  # m from the sides of a slot, once it is known where the pile stands
CLOUD_WAIT = 1.0  # s a look waits for the depth picture before it goes on without
# Sightings of a box or a tag before its position is used, half of them if it is seen again
LOOKS = 6
SEARCH = 2.0  # s the tapes of a pile are looked for, before the sign has to do
UNRECOGNISED = 10  # pictures that are kept at most
EMPTY_FOR = 12.0  # s without a box on the table until it counts as empty
PACE = 0.95  # of what the joints can do
KNOWN = 1.0  # s for which it is known who is near
NEXT_POSTURE = 0.05  # rad between the postures of a way that are looked at for collisions
HAND_LOOKS = 2  # the same from the hand, near by
HAND_NEARER = 0.01  # m the hand stays on the robot's side of a box to see the tape on that side
HAND_WAIT = 2.0  # s
NOW, LATE = duration.Duration(), duration.Duration(seconds=0.5)  # to wait for a transform
SETTLED = 0.2  # s without a movement
ASIDE = 0.6  # m it may still go sideways in front of the table
STRAIGHT = 0.1  # rad: near enough to the middle of the picture
IN_VIEW = 0.7  # rad to either side: what is there the camera sees without turning the robot
TURNS = 6  # directions to look in for a box that was lost on the way
ON_FLOOR = 0.05  # m: a box whose underside is lower stands on the floor
PUSHED = 0.006  # rad or m the standing robot may move meanwhile
TURNED = 0.1  # rad: more than the arm turns the robot when it swings
TOO_HIGH = 0.008  # m above where it belongs, a box that was stopped there stands on something else
TOUCH = 0.03  # rad a joint may lag behind on the way down before it must have hit something


class Stopped(Exception):
    """Told to stop: by voice, or because the goal was cancelled."""


class Failed(Exception):
    """The message is the end of a spoken sentence: "Sorry, ..."."""

    advice = HandleBox.Result.GIVE_UP


class Lost(Failed):
    """The box was not where it was seen, or is gone from the grip: worth another look."""

    advice = HandleBox.Result.LOOK_AGAIN


class NoRoom(Failed):
    """The pile has no free slot for a box of this size."""


class Unread(Failed):
    """The sign cannot be read from here, so nobody knows which way the square is turned."""

    advice = HandleBox.Result.GO_CLOSER


class NotAround(Lost):
    advice = HandleBox.Result.LOOK_ELSEWHERE


class NoBox(Failed):
    """To pick any, and there is none on the table."""

    advice = HandleBox.Result.EMPTY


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
        low, high = get("item_tape", [0.042, 0.016])
        sides, heights = get("items.sides", [0.09]), get("items.heights", [0.12])
        self._parcels = {
            tag: boxes.Parcel(side, height, (height - low, height - high))
            for tag, side, height in zip(self._items, sides, heights, strict=True)
        }
        self._highest = max(heights)
        self._unrecognised = Path(get("unrecognised", "out/unrecognised"))
        weights = get("items.weights", [0.35])
        self._weights = dict(zip(self._items, weights, strict=True))
        highest = get("pile_height", 0.5)
        self._new_yard = lambda: piling.new_yard(sides, heights, weights, highest)
        self._map: OccupancyGrid | None = None
        self._walls: list[float] = []  # left and right of the square, in its frame
        self._read: pile.Frame | None = None  # the square, as the sign told it during this task
        self._square_ahead = get("square_ahead", 0.55)
        self._surfaces = get("surfaces", [0.0, 0.425])
        self._table_tag = get("table_tag", 5)
        self._table_tag_size = get("table_tag_size", 0.32)
        self._table_size = get("table_size", [0.4, 0.7])
        self._stand_off = get("stand_off", 0.49)
        self._speed = get("approach_speed", 0.35)
        self._place_ahead = get("place_ahead", 0.58)
        self._limits = {
            calm: [PACE * np.array(get(f"{kind}_{of}", [1.0] * 6)) for of in RATES]
            for calm, kind in ((False, "max"), (True, "calm"))
        }
        self._people_distance = get("people_distance", 2.5)

        self._stop = threading.Event()
        self._busy = threading.Lock()
        self._joints: dict[str, float] = {}
        self._vacuum: float | None = None  # kPa
        self._camera: np.ndarray | None = None
        self._looking_since: Time | None = None
        self._waiting = threading.Semaphore(3)  # threads that may, for a transform
        self._searching = threading.Lock()  # one picture at a time, the rest is dropped
        self._cloud: np.ndarray | None = None  # points in odom
        self._seen: dict[int, list[vision.Upright]] = defaultdict(list)
        self._fallen: dict[int, int] = defaultdict(int)
        self._unplaced: dict[str, int] = defaultdict(int)  # pictures without a position, by reason
        self._holding = ""
        self._attached = ""  # what MoveIt believes to be in the hand
        self._stowed = True  # the arm starts folded
        self._retreat: Pose | None = None  # back off to here before driving anywhere
        self._signs: list[vision.Upright] = []  # all that are seen, whatever is on them
        self._kept: list[tuple[np.ndarray, boxes.Camera]] | None = None  # pictures of a pile
        self._clouds: deque[np.ndarray] = deque(maxlen=2)
        self._to_say = ""  # after a placing, besides that it is done
        self._parts: list[tuple[str, float]] = []  # of a placing, each with when it was over
        self._areas: list[Area] = []  # those it has put something down in
        self._people: tuple[float, float] | None = None  # when, m to the nearest
        self._seeing = False  # pictures and depth are coming in
        self._scene: set[str] = set()
        self._blocks: list[CollisionObject] = []
        self._scene_from: Pose | None = None  # where the robot stands when the blocks are right
        self._highest_there = 0.0  # m, the lids of the pile it reaches into
        self._anywhere: CollisionObject | None = None  # the table as if full of boxes

        self._group = group = ReentrantCallbackGroup()
        options = {"callback_group": group}
        self._tf = Buffer()
        self._listener = TransformListener(self._tf, self)
        self._plan = self.create_client(GetMotionPlan, "plan_kinematic_path", **options)
        self._valid = self.create_client(GetStateValidity, "check_state_validity", **options)
        self._apply = self.create_client(ApplyPlanningScene, "apply_planning_scene", **options)
        self._arm = ActionClient(
            self, FollowJointTrajectory, "arm_controller/follow_joint_trajectory", **options
        )
        self._halt = self.create_client(
            CancelGoal, "arm_controller/follow_joint_trajectory/_action/cancel_goal", **options
        )
        self._valve = self.create_publisher(Bool, "suction/valve", 10)
        self._velocity = self.create_publisher(Twist, "cmd_vel_nav", 10)
        self.create_subscription(OccupancyGrid, "map", self._on_map, MAP, **options)
        self._head = Head(self)
        self._head_look = self.create_publisher(String, "camera_head/look", 5)
        self._look_down = False
        self.create_timer(0.5, self._hold_head, **options)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._state = self.create_publisher(ArmState, "arm/state", latched)
        self.create_subscription(JointState, "joint_states", self._on_joints, 20, **options)
        self.create_subscription(Float32, "suction/vacuum", self._on_vacuum, 5, **options)
        self._tilt = Tilt()
        self.create_subscription(Imu, "imu/data", self._on_imu, qos_profile_sensor_data, **options)
        self.create_subscription(CameraInfo, "camera/camera_info", self._on_camera, 1, **options)
        self.create_subscription(
            AprilTagDetectionArray, "detections", self._on_tags, qos_profile_sensor_data, **options
        )
        self.create_subscription(PersonArray, "people/tracks", self._on_people, 5, **options)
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
            HELD,
            **options,
        )
        self._publish_state()

    def _tag(self, name: str) -> int:
        return next(i for i, item in self._items.items() if item == name)

    def _size(self, name: str) -> tuple[float, float, float]:
        """Length, width and height of a box. Of none: nothing."""
        parcel = next((self._parcels[i] for i, item in self._items.items() if item == name), None)
        return (parcel.side, parcel.side, parcel.height) if parcel else (0.0, 0.0, 0.0)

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

    def _on_imu(self, msg: Imu) -> None:
        stamp = msg.header.stamp
        self._tilt.turned(stamp.sec + stamp.nanosec * 1e-9, msg.angular_velocity.y)

    def _on_vacuum(self, msg: Float32) -> None:
        self._vacuum = self._view.vacuum = msg.data

    def _on_map(self, msg: OccupancyGrid) -> None:
        self._map = msg

    def _on_people(self, msg: PersonArray) -> None:
        me = msg.robot.position
        spots = (p.pose.pose.position for p in msg.people)
        nearest = min((math.hypot(p.x - me.x, p.y - me.y) for p in spots), default=math.inf)
        self._people = self._now(), nearest

    def _calm(self) -> bool:
        """Whether to move as slowly as beside people: somebody is near, or nobody knows."""
        if self._people is None:
            return True
        when, nearest = self._people
        return self._now() - when > KNOWN or nearest < self._people_distance

    def _on_camera(self, msg: CameraInfo) -> None:
        self._camera = np.array(msg.k).reshape(3, 3)

    def _on_tags(self, msg: AprilTagDetectionArray) -> None:
        since = self._looking_since
        stamp = Time.from_msg(msg.header.stamp)
        if since is None or self._camera is None or stamp.nanoseconds < since.nanoseconds:
            return
        if not self._head.still(seconds(msg.header.stamp)):
            return
        transform = self._placed(msg.header.frame_id, stamp)
        if transform is None or self._looking_since is not since:
            return
        t = transform.translation
        rotation, translation = matrix(transform.rotation), np.array([t.x, t.y, t.z])
        for tag in msg.detections:
            corners = [(c.x, c.y) for c in tag.corners]
            poses = vision.tag_poses(corners, self._camera, self._table_tag_size)
            if face := vision.upright(poses, rotation, translation):
                self._signs.append(face)
                if tag.id == self._table_tag:
                    self._seen[tag.id].append(face)

    def _on_cloud(self, msg: PointCloud2) -> None:
        since, stamp = self._looking_since, Time.from_msg(msg.header.stamp)
        if since is None or stamp.nanoseconds < since.nanoseconds:
            return
        if not self._head.still(seconds(msg.header.stamp)):
            return
        if self._placed(msg.header.frame_id, stamp) and self._looking_since is since:
            self._cloud = self._points(msg, ODOM, stamp)
            self._clouds.append(self._cloud)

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
            pose = self._placed(msg.header.frame_id, stamp)
            if pose is None or self._looking_since is not since:
                return
            t = pose.translation
            eye = np.array([t.x, t.y, t.z])
            camera = boxes.Camera(self._camera, matrix(pose.rotation), eye)
            if self._kept is not None:
                self._kept.append((vision.picture(msg), camera))
                return
            found = boxes.find(
                vision.picture(msg), self._hues.values(), self._parcels.values(), camera,
                self._surfaces, cloud,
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
        finally:
            self._searching.release()

    def _placed(self, frame: str, stamp: Time):
        """Where a camera was when it took a picture, None if nobody knows. A picture is often here
        before the transform of its moment, for seconds every single one. So it waits a little, but
        not with all threads: the transforms need one as well."""
        may = self._waiting.acquire(blocking=False)
        try:
            return self._tf.lookup_transform(ODOM, frame, stamp, LATE if may else NOW).transform
        except TransformException as error:
            self._unplaced[type(error).__name__] += 1
            return None
        finally:
            if may:
                self._waiting.release()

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
            self._view.begin(goal.item or self._holding, self._size(goal.item or self._holding))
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
                    result.item = self._holding
                elif goal.task == HandleBox.Goal.PLACE:
                    self._to_say = ""
                    self._put_down(goal.target if goal.has_target else None, goal.at_sign)
                    result.message = self._to_say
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
        clients = (self._plan, self._valid, self._apply)
        if not all(c.wait_for_service(timeout_sec=20.0) for c in clients):
            raise Failed("my arm is not ready")
        if not self._arm.wait_for_server(timeout_sec=20.0) or self._vacuum is None:
            raise Failed("my arm is not ready")

    def _pick(self, name: str, target, here: bool) -> None:
        if self._holding:
            if name in ("", self._holding):
                return self._stow()
            raise Failed(f"I am still holding the {self._holding}")
        ids = [i for i, item in self._items.items() if name in ("", item)]
        if not ids:
            raise Failed(f"I don't know a {name}")
        self._stow()

        self._stage("looking")
        self._looking_since = None
        with self._pictures():  # of the table and of the boxes at the same time
            table = None if here else self._find_table(target)
            if not name:
                ids = [self._any_box(ids)]
                name = self._items[ids[0]]
                self._view.begin(name, self._size(name))
            # Half as often as before a grasp without a second look: the hand looks again.
            box = self._search(ids[0], name) if here else self._look(ids[0], enough=LOOKS // 2)
            if box is None and not here and not self._has_fallen(ids[0]):
                # The same view again would show the same. Straight back, where it came from.
                self.get_logger().info(f"it looks for the {name} from a little farther away")
                self._drive([Leg(to=self._robot().out(-0.12, 0.0))])
                self._looking_since = None
                box = self._look(ids[0], enough=LOOKS // 2)
        if box is None:
            if self._has_fallen(ids[0]):
                raise Failed(f"the {name} has fallen over, and I can't pick it up like that")
            raise Lost(f"I don't see the {name} here")
        others = [
            (vision.combine_boxes(self._seen[i]), self._size(item))
            for i, item in self._items.items()
            if i != ids[0] and self._seen[i]
        ]
        self._view.target = (box.x, box.y, box.z + self._size(name)[2] / 2)
        self.get_logger().info(f"{name} at {box}, table at {table}")

        self._stage("approaching")
        robot = self._robot()
        if box.z < ON_FLOOR:
            table = None
            heading = math.atan2(box.y - robot.y, box.x - robot.x)
            far = math.hypot(box.x - robot.x, box.y - robot.y) - self._place_ahead
            stand = (robot.x + far * math.cos(heading), robot.y + far * math.sin(heading))
            legs = [Leg(yaw=heading), Leg(to=stand)]
        elif table is None:
            # Somebody has put it back. Only from in front of it can the arm reach over the table.
            raise NotAround(f"the {name} isn't on the floor")
        else:
            legs = self._way_to(robot, table, box)
        self._grasp(name, box, box.z, table, others, legs)

    def _any_box(self, tags: list[int]) -> int:
        """The nearest box on the table. If there is none it looks again from a little farther
        away: somebody may just be putting one there."""
        enough = LOOKS // 2
        for back in (0.0, 0.12):
            if back:
                self._drive([Leg(to=self._robot().out(-back, 0.0))])
                self._looking_since = None
            if self._looking_since is None:
                self._settle()
                self._start_looking()
            self._pause(EMPTY_FOR / 2, lambda: any(len(self._seen[i]) >= enough for i in tags))
            seen = {i: vision.combine_boxes(self._seen[i][:]) for i in tags if self._seen[i]}
            seen = {i: box for i, box in seen.items() if len(self._seen[i]) >= enough}
            if seen:
                robot = self._robot()
                return min(
                    seen, key=lambda i: math.dist((robot.x, robot.y), (seen[i].x, seen[i].y))
                )
            if fallen := next((i for i in tags if self._has_fallen(i)), None):
                return fallen
        raise NoBox("there is no box on the table")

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

    def _grasp(self, name: str, box, bottom: float, table, others: list, legs) -> None:
        """`legs`: the way to where it can be reached. The arm unfolds on the last of them."""
        turns, last = (legs[:-1], legs[-1]) if legs and legs[-1].to else (legs, None)
        self._drive(turns)
        robot = after(self._robot(), [last] if last else [])
        if table and any(leg.to for leg in legs):
            room, _ = Pose(table.x, table.y, table.yaw).into(robot.x, robot.y)
            self._retreat = Pose(*robot.out(min(room - CLEAR_TABLE, 0.0), 0.0), robot.yaw)
        x, y = robot.into(box.x, box.y)
        yaw = self._square(box.yaw - robot.yaw)
        blocks = [
            self._block(
                f"other_{i}",
                *robot.into(o.x, o.y),
                o.z + size[2],
                o.yaw - robot.yaw,
                size,
            )
            for i, (o, size) in enumerate(others)
        ]
        if table:
            turned = table.yaw - robot.yaw
            middle = Pose(*robot.into(table.x, table.y), turned).out(-self._table_size[0] / 2, 0.0)
            top = bottom - 0.002
            blocks.append(self._block("table", *middle, top, turned, (*self._table_size, top)))
            full = top + self._highest + 0.02
            size = (*self._table_size, full)
            self._anywhere = self._block("table", *middle, full, turned, size)
        side, _, height = self._size(name)
        size = [side + 2 * AROUND_BOX, side + 2 * AROUND_BOX, height + AROUND_BOX]
        wanted = self._block("wanted", x, y, bottom + size[2], yaw, size)
        self._set_scene([*blocks, wanted], robot)
        self._stowed = False
        self._publish_state()
        lid = bottom + height
        # Its camera sees the tape past the edge of the lid.
        nearer = HAND_NEARER + (side - 0.09) / 2
        hover = (x - nearer * math.cos(yaw), y - nearer * math.sin(yaw))
        self._move_above(*hover, lid + LIFT, yaw, last)
        self._stage("gripping")
        near, robot = self._look_from_hand(name, box) or box, self._robot()
        x, y = robot.into(near.x, near.y)
        yaw = self._square(near.yaw - robot.yaw)
        self._set_scene(blocks, self._scene_from)
        self._valve.publish(Bool(data=True))
        self._line((x, y, lid + LIFT), (x, y, lid + OVER_LID), yaw=yaw)
        # Slowly, until the cups have sealed. When the lid is not there, or the hand meets something
        # else, it feels that as well.
        self._line((x, y, lid - PRESS), yaw=yaw, feel=True, until=self._grips)
        if not self._pause(SEAL, self._grips):
            self._valve.publish(Bool(data=False))
            raise Lost(f"the {name} isn't where I saw it")
        self._holding = name
        self._view.target = None
        self._view.boxes.pop(name, None)
        self._publish_state()
        self._attach(name)
        self._stow()

    def _facing(self, table: vision.Upright, distance: float, along: float) -> Pose:
        """Square to the table, in front of a point `along` its edge."""
        x, y = Pose(table.x, table.y, table.yaw).out(distance, along)
        return Pose(x, y, kinematics.wrap(table.yaw + math.pi))

    def _put_down(self, target, at_sign: bool, again: bool = True) -> None:
        """`again`: whether it may try once more when the box comes down on something else."""
        if not self._holding:
            raise Failed("I'm not holding anything")
        name = self._holding
        height = self._size(name)[2]
        self._stage("placing")
        self._parts = [("", self._now())]
        slot = leg = None
        run = 0.0
        if at_sign:
            area = self._area_at(target)
            frame, slot, full, run = self._next_slot(target, name, area)
            spot, bottom = frame.out(slot.x, slot.y), slot.z
            leg = self._into_reach(spot, self._robot())
            others = [area.yard.slots[i] for i in full]
        else:
            spot, leg = self._free_spot(target)
            bottom, others = 0.0, []
        robot = after(self._robot(), [leg] if leg else [])
        x, y = robot.into(*spot)
        self._view.target = (*spot, bottom + height / 2)
        self._retreat = Pose(*robot.out(min(x - CLEAR_BOX, -run), 0.0), robot.yaw)
        blocks = self._standing_blocks(frame, others, robot, slot.z) if slot else []
        self._highest_there = 0.0
        if others:  # not all that stand there: it need not be higher than what it passes over
            there = [
                (*frame.out(sx, sy), (size[0] / 2, size[1] / 2), top, frame.yaw)
                for sx, sy, size, top in piling.stacks(others)
            ]
            self._highest_there = piling.passed(robot, (x, y), slot.size, there)
        self._set_scene(blocks, robot)
        self._stowed = False
        self._publish_state()
        yaw = pan = math.atan2(y, x - kinematics.BASE_X)
        if slot:  # parallel to the pile, by the smallest turn of the hand
            yaw = pan + self._square(frame.yaw - robot.yaw - pan)
        over = max(bottom + LIFT, self._highest_there + ROOM + OVER) + height
        # In one move with the swing it is still to the side when it gets low: not beside others.
        beside = slot and piling.beside(slot, others)
        down = [] if leg or beside else [(x, y, bottom + height + OVER_LID)]
        self._move_above(x, y, over, yaw, leg, down)
        self._part("swinging")
        if not self._grips():
            self._lost(name)
        self._settle(head=False)
        self._part("standing still")
        robot = self._robot()  # the arm swinging out has turned it a little
        x, y = robot.into(*spot)
        if slot:
            hand = self._joints[kinematics.JOINTS[0]] - self._joints[kinematics.JOINTS[5]]
            yaw = hand + self._square(frame.yaw - robot.yaw - hand)
        hit = self._line(
            (x, y, max(self._tcp()[2], bottom + height + OVER_LID)),
            (x, y, bottom + height + OVER_LID),
            yaw=yaw,
            touch=bool(slot),
        )
        if not hit and self._line((x, y, bottom + height), yaw=yaw, feel=True):
            hit = self._tcp()[2] > bottom + height + TOO_HIGH
        if hit and slot:  # an edge of its neighbours: let go there it would fall, or stand beside
            self.get_logger().warning(
                f"the {name} came down on something, "
                f"{self._tcp()[2] - height - bottom:.3f} m above its place"
            )
            self._stow()
            if not again:
                raise Failed(f"there is something in the way where the {name} belongs")
            return self._put_down(target, at_sign, again=False)
        self._let_go()
        self._part("lowering")
        self._holding = ""
        self._view.target = None
        self._publish_state()
        if slot:
            area.built.add(slot.box)
        self._detach(name, forget=False)  # stays in the scene: the arm must not sweep it over
        self._scene.add(name)
        with self._pictures():
            self._kept = [] if slot else None
            try:
                self._stow(then=self._start_looking)
                self._part("folding")
                stands = self._stands_there(frame, area, slot, full) if slot else self._stands(name)
                gone = self._gone(frame, area) if slot and stands else set()
            finally:
                self._kept = None
        self._part("checking")
        spans = zip(self._parts, self._parts[1:], strict=False)
        parts = ", ".join(f"{b[0]} {b[1] - a[1]:.1f}" for a, b in spans)
        self.get_logger().info(f"seconds of the placing: {parts}")
        if not stands:
            if slot:
                area.built.discard(slot.box)
            raise Failed(f"I put the {name} down, but it is not standing upright")
        if gone:
            area.built -= gone
            raise Failed(f"I put the {name} down, but another box is missing from the pile")
        if slot:
            of_pile = area.yard.around(slot.box)[0]
            left = len(of_pile.left_out)
            if left > area.told.get(of_pile.cell, 0):  # none so far, or more than it has said
                area.told[of_pile.cell] = left
                them = "place there, my arm doesn't reach it"
                if left > 1:
                    them = "places there, my arm doesn't reach them"
                self._to_say = f"I leave out {left} {them}"

    # -- the pile in front of a sign --------------------------------------------------------------

    def _part(self, name: str) -> None:
        self._parts.append((name, self._now()))

    def _area_at(self, target) -> Area:
        """What it knows of the square at that place on the map."""
        spot = target.pose.position.x, target.pose.position.y
        for area in self._areas:
            if math.dist(area.spot, spot) < NEAR_SQUARE:
                return area
        self._areas.append(Area(spot, self._new_yard()))
        return self._areas[-1]

    def _next_slot(self, target, name: str, area: Area):
        """Drives to where the arm reaches the next free slot. Returns the frame of the piles, the
        slot, the numbers of those that are taken, and how far it has to back away afterwards."""
        x, y = self._in_odom(target)
        t = self._tf.lookup_transform(ODOM, target.header.frame_id, Time()).transform
        ahead = Pose(x, y, yaw_of(t.rotation) + yaw_of(target.pose.orientation))
        frame = pile.Frame(*ahead.out(-self._square_ahead, 0.0), ahead.yaw)
        # Between the square and the sign: that way both are in the picture.
        middle = Pose(*ahead.out(-self._square_ahead / 2, 0.0), ahead.yaw)
        self._turn_to(middle, IN_VIEW)
        sure, full, there, self._read, run = False, set(), None, None, 0.0
        # Where to drive to, and from there exactly. If the first look finds no slot, the second one
        # tells where to drive to, and there has to be a third. Another one if what it saw from
        # there changes the slot, for one that cannot be reached from the same place.
        for exact in (False, True, True, True):
            box, known = pile.Box(*self._size(name)), sure and bool(full)
            try:
                frame, slot, full, sure = self._see_pile(
                    frame,
                    box,
                    4.0 if exact else 1.5,
                    known,
                    area,
                    exact=exact,
                    near=there is not None,
                )
            except Unread:
                # Until the sign was read, how the square is turned is only a guess: the robot may
                # stand far off to the side. Straight ahead of it the sign is read best.
                if exact:
                    raise
                self._turn_to(middle, STRAIGHT)
                continue
            except NoRoom:  # or it did not see everything
                if exact:
                    raise
                frame = self._read
                continue
            self._part("looking")
            if there and math.dist(there, (slot.x, slot.y)) < SAME_STAND:
                break
            legs, run = self._way_to_slot(frame, slot, area)
            self._drive(legs, quick=True)
            self._part("driving")
            there = slot.x, slot.y
        else:
            raise Failed("I can't make out where the next box belongs")
        return frame, slot, full, run

    def _way_to_slot(self, frame: pile.Frame, slot: pile.Slot, area: Area):
        """To where the arm reaches the slot, and how far it has to back away from there."""
        robot, spot = self._robot(), frame.out(slot.x, slot.y)
        of_pile, stack, others = area.yard.around(slot.box)
        if way := piling.approach(
            robot, frame, stack, of_pile.stacks, others, self._floor(frame, area)
        ):
            return way
        self.get_logger().warning("no clear way to the pile, it tries the shortest")
        heading = math.atan2(spot[1] - robot.y, spot[0] - robot.x)
        leg = self._into_reach(spot, Pose(robot.x, robot.y, heading))
        return [Leg(yaw=heading), *([leg] if leg else [])], 0.0

    def _floor(self, frame: pile.Frame, area: Area) -> Floor:
        """The floor around the square, by the map. Without one there is no room beside it."""
        msg = self._map
        if msg is None:
            return ground(np.empty((0, 2)), BESIDE_SQUARE, self._walls, area.yard)
        t = self._tf.lookup_transform(ODOM, msg.header.frame_id, Time()).transform
        at, turn = (t.translation.x, t.translation.y), yaw_of(t.rotation)
        info = msg.info
        cells = np.array(msg.data, np.int8).reshape(info.height, info.width)

        def places(wanted: np.ndarray) -> np.ndarray:
            rows, columns = np.nonzero(wanted)
            spots = Pose(
                info.origin.position.x, info.origin.position.y, yaw_of(info.origin.orientation)
            )
            x, y = spots.out((columns + 0.5) * info.resolution, (rows + 0.5) * info.resolution)
            points = np.column_stack(frame.into(*Pose(*at, turn).out(x, y)))
            return points[(np.abs(points) < AROUND).all(axis=1)]

        return ground(places(cells > 50), places(cells < 0), self._walls, area.yard)

    def _turn_to(self, spot: Pose, enough: float) -> bool:
        """Turns the robot to look at a spot, unless it is that near to the middle of its view."""
        robot = self._robot()
        turn = kinematics.wrap(math.atan2(spot.y - robot.y, spot.x - robot.x) - robot.yaw)
        if abs(turn) <= enough:
            return False
        self._drive([Leg(yaw=robot.yaw + turn)])
        self._part("driving")
        return True

    def _into_reach(self, spot: tuple[float, float], robot: Pose) -> Leg | None:
        """To where a spot on the floor is neither too near nor too far, straight ahead or back as
        the robot looks: the arm is on its way out meanwhile, and once it swept along a wall when
        the robot turned."""
        x, y = robot.into(*spot)
        x -= kinematics.BASE_X
        reach = min(max(math.hypot(x, y), self._place_ahead - kinematics.BASE_X), REACH[1])
        if reach < abs(y):
            return None
        far = x - math.sqrt(reach**2 - y**2)
        return Leg(to=robot.out(far, 0.0)) if abs(far) >= 0.01 else None

    def _see_pile(
        self,
        frame: pile.Frame,
        box: pile.Box,
        patience: float,
        known: bool,
        area: Area,
        exact: bool = True,
        near: bool = True,
        again: bool = True,
    ):
        """The pile as it stands: its frame from the sign and, better, from the boxes in it. Also
        whether the sign was seen. `known`: it was a moment ago, and boxes stand there. They are
        enough then: from near by the sign is out of the picture. Not `exact`: by the sign alone,
        1 or 2 cm off, for choosing the slot and where to stand. `near`: from here it
        sees the slot best. `again`: look a second time if there is more than it has put there."""
        self._settle()
        self._kept = kept = []
        self._start_looking()
        sign = frame.out(self._square_ahead, 0.0)

        def signs():
            return [
                s
                for s in self._signs[:]
                if math.dist((s.x, s.y), sign) < NEAR_SQUARE
                and abs(kinematics.wrap(s.yaw + math.pi - frame.yaw)) < 1.0
            ]

        with self._pictures():
            self._pause(
                patience,
                lambda: (
                    (known or len(signs()) >= (LOOKS if exact else LOOKS // 2))
                    and len(kept) >= LOOKS // 2
                    and len(self._clouds) == self._clouds.maxlen
                ),
            )
        self._kept = None
        if not self._clouds:
            raise Failed("I can't see the floor")
        faces = signs()
        if faces:
            face = vision.combine(faces)
            ahead = Pose(face.x, face.y, kinematics.wrap(face.yaw + math.pi))
            frame = self._read = pile.Frame(*ahead.out(-self._square_ahead, 0.0), ahead.yaw)
        elif not self._read:
            raise Unread("I can't read the sign")
        elif not known:
            self.get_logger().warning("the sign is out of view, as it was read before has to do")
        first = frame
        cloud = np.concatenate(self._clouds)
        eye = kept[-1][1].translation if kept else None

        def judged(at: pile.Frame, margin: float = 0.025) -> Look:
            points = np.column_stack((*at.into(cloud[:, 0], cloud[:, 1]), cloud[:, 2]))
            seen_from = None if eye is None else (*at.into(eye[0], eye[1]), eye[2])
            return area.look(points, seen_from, margin)

        look = by_sign = judged(frame)
        if eye is not None and area.learn(look.points, look.eye, self._floor(frame, area)):
            self.get_logger().info(f"piles that stand there: {[p.cell for p in area.yard.piles]}")
            look = by_sign = judged(frame)
        slots = area.yard.slots
        full, self._walls = look.full, piling.walls(look.points, [slots[i] for i in look.full])
        floor = self._floor(frame, area)
        if full and exact:
            next_one = slots[self._slot_for(area, box, look, floor, near=True)[0]]
            # The sign tells the direction better than a few tapes, unless somebody has built the
            # pile askew: then the tapes do not fit like that.
            if there := (
                (faces or known)
                and self._straightened(frame, area, full, next_one, kept, turned=False)
                or self._straightened(frame, area, full, next_one, kept)
            ):
                frame, look = there, judged(there, EXACT)
                full = look.full
                # Half a slot off, tapes fit as well, but then boxes stand across two slots.
                apart = math.dist((first.x, first.y), (frame.x, frame.y)) > APART
                if faces and area.built and apart:
                    if len(by_sign.full - area.built) < len(full - area.built):
                        self.get_logger().warning("by its boxes the pile is somewhere else: not so")
                        frame, look, full = first, by_sign, by_sign.full
            else:
                self.get_logger().warning("the boxes are not recognised, only the sign is")
                self._keep_unrecognised(kept, frame, [slots[i] for i in full], next_one)
        if exact and full - area.built:
            if again and area.built:
                self.get_logger().warning(f"{sorted(full - area.built)} are taken, but not by it")
                at = first if faces else frame
                return self._see_pile(at, box, patience, known, area, exact, near, again=False)
            area.built |= look.firm  # somebody else's
        number, reason = self._slot_for(area, box, look, floor, near)
        if reason:
            self.get_logger().warning(f"no slot: {reason}, {len(full)} are taken")
            raise NoRoom(f"{reason}. I keep the {self._holding} for now")
        slot = area.yard.slots[number]
        moved = math.dist((first.x, first.y), (frame.x, frame.y)) * 1000
        turned = math.degrees(frame.yaw - first.yaw)
        of_pile = area.yard.around(number)[0]
        self.get_logger().info(
            f"square at {first}, {len(full)} slots taken: the piles are "
            f"{moved:.0f} mm and {turned:.1f} degrees from there, next is slot {number} at "
            f"{slot.x:.3f}, {slot.y:.3f}, {slot.z:.2f} in pile {of_pile.cell} without "
            f"{len(of_pile.left_out)} stacks, walls at {[round(w, 2) for w in self._walls]}"
        )
        return frame, slot, full, bool(faces)

    def _slot_for(
        self, area: Area, box: pile.Box, look: Look, floor: Floor, near: bool
    ) -> tuple[int, str]:
        """The number of the next slot for this box, and why it cannot be had, if so. `near`: from
        here it is seen best. From farther away one that is hidden will do, to drive to."""
        kind = next(k for k in area.yard.kinds if k.size == box.size)
        try:
            return area.yard.next(kind, look.judge, floor, near), ""
        except Unseen as hidden:
            return hidden.number, str(hidden) if near else ""
        except Refused as refused:
            return 0, str(refused)

    def _straightened(
        self, frame: pile.Frame, area: Area, full, slot: pile.Slot, pictures, only=None, turned=True
    ):
        """Where the pile stands by the tape of its boxes, or of only one of them, given by its
        number. None if that cannot be told, or not soon: every further try takes as long as the
        first one. Not `turned`: the direction is known."""
        begin = self._now()
        slots, standing = area.yard.slots, []
        # Only those near by: the more, the longer it takes.
        away = {i: math.dist((slots[i].x, slots[i].y), (slot.x, slot.y)) for i in full}
        order = sorted(full, key=away.get)
        count = min(sum(d < BY_TAPE for d in away.values()), MOST_TAPES)
        full = order[:count]
        for i in order:
            s = slots[i]
            kinds = [
                k
                for k, p in self._parcels.items()
                if np.allclose((p.side, p.side, p.height), s.size)
            ]
            hues = tuple(self._hues[k] for k in kinds)  # any of them: it does not know which
            standing.append((hues, self._parcels[kinds[0]], (s.x, s.y, s.z)))
        # Those further away may still stand in front of the tapes of these.
        standing, hiding = standing[:count], [box[1:] for box in standing[count:]]
        only = None if only is None else full.index(only)
        around = slot.x, slot.y
        beside = [frame.out(*d) for d in ((0.02, 0), (-0.02, 0), (0, 0.02), (0, -0.02))]
        # From where it is thought to be, and if it is not there, from 2 cm beside that.
        for x, y in [(frame.x, frame.y), *(beside if only is None else [])]:
            for picture, camera in reversed(pictures[-LOOKS // 2 :]):
                if self._now() - begin > SEARCH:
                    return None
                start = x, y, frame.yaw
                if found := boxes.straighten(
                    picture, standing, camera, start, around, only, turned, hiding
                ):
                    return pile.Frame(*found)
        return None

    def _keep_unrecognised(self, pictures, frame: pile.Frame, standing: list, slot) -> None:
        """The last picture and what should have been in it, to find out later why it was not."""
        number = len(list(self._unrecognised.glob("*.npz")))
        if not pictures or number >= UNRECOGNISED:
            return
        picture, camera = pictures[-1]
        self._unrecognised.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(
            self._unrecognised / f"{number}.npz",
            picture=picture,
            matrix=camera.matrix,
            rotation=camera.rotation,
            translation=camera.translation,
            frame=(frame.x, frame.y, frame.yaw),
            standing=[(s.x, s.y, s.z, *s.size) for s in standing],
            slot=(slot.x, slot.y, slot.z),
            time=self._now(),
        )

    def _standing_blocks(self, frame: pile.Frame, others: list, robot: Pose, level: float):
        """What the arm must not touch: the boxes of the piles and the walls. A sign hangs flat on
        something, so there is a wall behind the square, as wide as it may be. Around stacks higher
        than `level`, where the next box goes, there is room: it passes over or beside them fast,
        while the robot moves as well. The others it only comes down between."""
        turned = frame.yaw - robot.yaw
        blocks = []
        for i, (x, y, side, top) in enumerate(piling.stacks(others)):
            at = robot.into(*frame.out(x, y))
            if math.hypot(*at) > FAR:
                continue
            wider, higher = (ROOM_BESIDE, ROOM) if top > level + 0.01 else (-NARROWER, 0.0)
            size = [side[0] + 2 * wider, side[1] + 2 * wider, top + higher]
            blocks.append(self._block(f"stack_{i}", *at, top + higher, turned, size))
        behind = robot.into(*frame.out(self._square_ahead + 0.05, 0.0))
        blocks.append(self._block("behind", *behind, 1.6, turned, (0.1, 2.0, 1.6)))
        for wall in self._walls:
            at = robot.into(*frame.out(0.0, wall + math.copysign(0.05, wall)))
            name = "wall_left" if wall > 0 else "wall_right"
            blocks.append(self._block(name, *at, 1.6, turned, (2.0, 0.1, 1.6)))
        return blocks

    def _stands_there(self, frame: pile.Frame, area: Area, slot: pile.Slot, full: set[int]) -> bool:
        """Whether a box stands in its slot, by its lid or by its tape."""
        kept, points = self._kept, np.empty((0, 3))

        def lid() -> bool:
            nonlocal points
            points = np.concatenate(self._clouds or [np.empty((0, 3))])
            middle = frame.out(slot.x, slot.y)
            beside = np.hypot(points[:, 0] - middle[0], points[:, 1] - middle[1])
            on_it = (beside < 0.3 * slot.size[0]) & (np.abs(points[:, 2] - slot.top) < 0.02)
            return np.count_nonzero(on_it) >= pile.ENOUGH

        number = slot.box
        for _ in range(2):  # a lid can be hidden, and so can the tape
            stands = self._pause(1.5, lambda: lid() and len(kept) >= 2)
            if at := self._straightened(frame, area, full | {number}, slot, kept, only=number):
                x, y = frame.into(*at.out(slot.x, slot.y))
                self.get_logger().info(
                    f"it stands {(x - slot.x) * 1000:.0f}, {(y - slot.y) * 1000:.0f} mm and "
                    f"{math.degrees(at.yaw - frame.yaw):.1f} degrees from its slot"
                )
            if stands or at:
                return True
            self.get_logger().warning(
                f"slot {number} looks empty in {len(kept)} pictures and {len(points)} points"
            )
            # Or the robot has slipped since, and the whole pile is somewhere else than it thinks.
            frame = self._straightened(frame, area, full | {number}, slot, kept) or frame
        return False

    def _gone(self, frame: pile.Frame, area: Area) -> set[int]:
        """Slots it has filled and now sees through, in each of the last two clouds."""
        clouds, kept = list(self._clouds)[-2:], self._kept
        if len(clouds) < 2 or not kept:
            return set()
        eye = kept[-1][1].translation
        eye, gone = (*frame.into(eye[0], eye[1]), eye[2]), set(area.built)
        for cloud in clouds:
            points = np.column_stack((*frame.into(cloud[:, 0], cloud[:, 1]), cloud[:, 2]))
            gone &= area.look(points, eye).empty
        if gone:
            self.get_logger().warning(f"slots {sorted(gone)} were filled and are empty now")
        return gone

    def _stands(self, name: str) -> bool:
        """Looks at a box that was just put down. On its side its tape runs the other way or is not
        seen."""
        tag = self._tag(name)
        seen = self._look(tag, seconds=3.0, enough=LOOKS // 2)
        turned = self._has_fallen(tag)
        self.get_logger().info(f"{name} on the floor: at {seen}, on its side: {turned}")
        return seen is not None and not turned

    def _stow(self, then=lambda: None) -> None:
        """Folds the arm and backs away from whatever it was reaching for, at the same time where
        nothing is in the way. `then` is called once the arm is folded."""
        if not self._stowed:
            self._stage("folding")
            x, y, z = self._tcp()
            up, above, between = [], z + LIFT / 2, self._highest_there > z
            if z < HIGH and x > 0.3 and kinematics.points_down(self._now_at()):
                # Possibly between things. Higher than a box: a moved one was swept off the table
                # by a lower lift, and what hangs from the hand has to get over the others as well.
                if self._holding:
                    over = self._highest_there + ROOM + OVER + self._size(self._holding)[2]
                    above = max(z + self._highest + OVER, over if self._highest_there else 0.0)
                elif self._anywhere:
                    above = max(z, 2 * self._anywhere.pose.position.z + OVER)
                elif between:  # some of the pile are higher than the one it put down
                    above = self._highest_there + ROOM
                up = [(x, y, max(above, z + LIFT) + OVER)]
            if self._anywhere and not self._holding:
                self._set_scene([self._anywhere], self._scene_from)
            self._turn_scene()
            self._joint_move(kinematics.TRAVEL, self._way_back(), up, above, between=between)
            self._stowed, self._anywhere, self._highest_there = True, None, 0.0
            self._publish_state()
        if self._holding and not self._grips():
            self._lost(self._holding)
        then()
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
        return Leg(to=robot.out(max(back, -FURTHEST_BACK), 0.0)) if back < -0.02 else None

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

    def _doing(self) -> str:
        """For the log, when something goes wrong."""
        hand = [round(v, 2) for v in self._tcp()]
        return f"while {self._view.stage}, the hand at {hand}, from {self._robot()}"

    def _lost(self, name: str) -> None:
        self.get_logger().warning(f"the {name} is gone {self._doing()}")
        self._holding = ""
        self._detach(name, forget=True)
        self._publish_state()
        raise Lost(f"I lost the {name}")

    # -- seeing ---------------------------------------------------------------------------------

    def _look(self, tag: int, seconds: float = 6.0, enough=LOOKS) -> vision.Upright | None:
        if self._looking_since is None:
            self._settle()
            self._start_looking()
        with self._pictures() if tag != self._table_tag else contextlib.nullcontext():
            self._pause(
                seconds, lambda: len(self._seen[tag]) >= enough or self._fallen[tag] >= 2 * LOOKS
            )
        for item, name in self._items.items():
            if len(self._seen[item]) >= LOOKS // 2:
                self._view.boxes[name] = vision.combine_boxes(self._seen[item][:])
        found = self._seen[tag]
        took = self._now() - self._looking_since.nanoseconds * 1e-9
        self.get_logger().info(f"looked for {took:.1f} s")
        if len(found) < LOOKS // 2:
            seen = {i: len(v) for i, v in self._seen.items() if v}
            self.get_logger().info(
                f"{self._items.get(tag, 'table')} not seen from {self._robot()}: {seen}, "
                f"fallen {dict(self._fallen)}, unplaced {dict(self._unplaced)}"
            )
            return None
        return (vision.combine if tag == self._table_tag else vision.combine_boxes)(found[:])

    def _start_looking(self) -> None:
        """What was seen before counts no longer."""
        self._seen.clear()
        self._signs.clear()
        self._clouds.clear()
        if self._kept is not None:
            self._kept.clear()
        self._fallen.clear()
        self._unplaced.clear()
        self._cloud = None
        self._looking_since = self.get_clock().now()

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
        the hand came down up to 18 mm beside a box, and the lips have to lie on the lid."""
        tag = self._tag(name)
        hue, parcel = self._hues[tag], self._parcels[tag]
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
                if near := boxes.closer(vision.picture(picture), hue, parcel, camera, box):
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
        if self._seeing:
            yield
            return
        self._seeing = True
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
            self._seeing = False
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

    def _free_spot(self, target) -> tuple[tuple[float, float], Leg | None]:
        """Turns towards the target, or a free spot beside it. Returns the spot, and the way to
        where it is just ahead."""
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
        radius = self._size(self._holding)[0] / math.sqrt(2) + 0.03
        x, y = robot.into(*spot)
        for side in (0.0, 0.18, -0.18, 0.36, -0.36):
            if not vision.occupied(points, x, y + side, radius):
                break
        else:
            raise Failed("there is no room to put it down")
        spot = robot.out(x, y + side)
        heading = math.atan2(spot[1] - robot.y, spot[0] - robot.x)
        self._drive([Leg(yaw=heading)])
        return spot, self._into_reach(spot, self._robot())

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

    def _drive(self, legs: list[Leg], quick: bool = False) -> None:
        """Through the smoother and the collision monitor, like Nav2's own commands."""

        def command(leg: Leg):
            speeds = QUICK if quick and not self._calm() else (self._speed, TURNING)
            return step(self._robot(), leg, *speeds)

        for leg in legs:
            began, moved, last = self._now(), self._now(), self._robot()
            while (wanted := command(leg)) is not None:
                self._check()
                robot = self._robot()
                turned = abs(kinematics.wrap(robot.yaw - last.yaw))
                if math.hypot(robot.x - last.x, robot.y - last.y) > 0.01 or turned > 0.03:
                    moved, last = self._now(), robot
                if self._now() - moved > 8.0 or self._now() - began > 40.0:
                    raise Failed("something is in my way")
                self._move(wanted)
                time.sleep(0.03)
            self._velocity.publish(Twist())
        self._settle(head=False)

    # -- the arm --------------------------------------------------------------------------------

    def _square(self, yaw: float) -> float:
        """A box looks the same every quarter turn: the one nearest to straight ahead."""
        return math.remainder(yaw, math.pi / 2)

    def _tcp(self) -> tuple[float, float, float]:
        return kinematics.position([self._joints[j] for j in kinematics.JOINTS])

    def _now_at(self) -> list[float]:
        return [self._joints[j] for j in kinematics.JOINTS]

    def _move_above(self, x, y, z, yaw: float, leg: Leg | None, down=()) -> None:
        """`leg`: the way of the robot to where the point is seen from, driven at the same time.
        `down`: points to go on to, straight, if that can be done in one move."""
        joints = kinematics.reach_down(x, y, z, yaw)
        if joints is None:
            raise Failed("I can't reach that far")
        if leg and self._calm():  # one after the other
            self._drive([leg])
        self._joint_move(joints, leg, down=down)
        if leg:
            self._drive([leg])

    def _timed(self, postures, least: float = 0.0, timed=timing.through):
        calm = self._calm()
        windows = (timing.WINDOW,) if calm else timing.WINDOWS
        load = None
        if self._holding:
            held = self._weights[self._tag(self._holding)], self._size(self._holding)

            def load(points, step):
                return grip.slower(points, step, *held)

        return timed(postures, *self._limits[calm], least, windows, load)

    def _joint_move(
        self, joints, leg: Leg | None = None, up=(), above=0.0, down=(), between=False
    ) -> None:
        """Without tilting what is in the hand, if there is such a way; else however MoveIt can.

        `up`: points to go through first, straight up. `leg`: driven meanwhile, as soon as the hand
        is `above` that height. `between`: up to there it has to go straight, beside higher boxes.
        """
        first, last = kinematics.straight(self._now_at(), up), kinematics.straight(joints, down)
        ways = kinematics.ways(first[-1], joints)
        for way, end in [*((way, last[1:]) for way in ways), *((way, []) for way in ways if down)]:
            if between and up:
                path = self._timed(first, timed=self._out_of([*way, *end], above))
            else:
                path = self._timed([*first[:-1], *way, *end])
            if self._free(path[1], rising=bool(up)):
                self._follow(self._trajectory(path), leg=leg, above=above)
                return
        if up:
            self._follow(self._trajectory(self._timed(first, timed=timing.along)))
        if self._get_clear():
            return self._joint_move(joints)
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

    @staticmethod
    def _out_of(way, above: float):
        """For _timed(): straight up first, on that way as soon as the hand is `above`."""

        def timed(line, velocity, acceleration, _, windows, load):
            def free(posture) -> bool:
                return kinematics.position(posture)[2] >= above

            return timing.out_of(line, way, free, velocity, acceleration, windows, load)

        return timed

    def _get_clear(self) -> bool:
        """Where the arm already stands in something, by its picture of the surroundings, no way can
        begin. Then a short straight one: off a wall, up, or back. Says whether it went one."""
        now = self._now_at()
        if not kinematics.points_down(now) or self._free(np.array([now])):
            return False
        ways = [(0.0, 0.0, 1.0), (-1.0, 0.0, 0.0)]
        for block in self._blocks:
            if block.id.startswith("wall"):
                side = 1.0 if block.id == "wall_right" else -1.0
                yaw = yaw_of(block.pose.orientation)
                ways.insert(0, (-side * math.sin(yaw), side * math.cos(yaw), 0.0))
        at = self._tcp()
        for far, way in itertools.product((0.03, 0.06, 0.1, 0.15), ways):
            goal = [p + far * d for p, d in zip(at, way, strict=True)]
            postures = kinematics.straight(now, [goal])
            if math.dist(kinematics.position(postures[-1]), goal) > 0.001:
                continue
            if self._free(np.array(postures[-1:])):
                self.get_logger().warning(f"the arm stands in something, it goes {far} m {way}")
                self._follow(self._trajectory(self._timed(postures)))
                return True
        self.get_logger().warning("the arm stands in something and finds no way out")
        return False

    def _free(self, path: np.ndarray, rising: bool = False) -> bool:
        """Whether the arm, with what it holds, hits nothing in any of these postures. `rising`: it
        leaves the way it came, straight up. That part is free, though the hand touches the box."""
        if rising:
            spots = np.array([kinematics.position(posture) for posture in path])
            aside = np.hypot(*(spots[:, :2] - spots[0, :2]).T) > 0.004
            path = path[int(np.argmax(aside)) :]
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

    def _line(
        self, *points, yaw: float | None = None, feel: bool = False, until=None, touch=False
    ) -> bool:
        """Straight through points, the hand pointing down.

        `feel`: slowly, and stop at what is in the way or as soon as `until` holds. `touch`: at
        full speed, and stop when the arm lifts the robot. Says whether something was in the way.
        """
        postures = kinematics.straight(self._now_at(), points, yaw)
        if math.dist(kinematics.position(postures[-1]), points[-1]) > 0.001:
            raise Failed("I can't reach that far")
        least = 0.0
        if feel:
            spots = [kinematics.position(posture) for posture in postures]
            least = [math.dist(a, b) / FEEL for a, b in itertools.pairwise(spots)]
        path = self._trajectory(self._timed(postures, least, timing.along))
        return self._follow(path, feel, until=until, touch=touch)

    def _follow(
        self,
        trajectory: JointTrajectory,
        feel: bool = False,
        leg=None,
        above=0.0,
        until=None,
        touch: bool = False,
    ) -> bool:
        """`leg`: driven meanwhile, as far as the time allows, from when the hand is `above` that
        height. Not beside people: there one thing moves at a time."""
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
        gone, reached, high = [0], [False], [False]
        leg = None if self._calm() else leg
        start, turned, level = self._robot(), [False], self._tilt.angle

        def over() -> bool:
            gone[0] = gone[0] + 1 if name and not self._grips() else 0
            by = kinematics.wrap(self._robot().yaw - start.yaw)
            if abs(by) > TURNED and not turned[0]:
                turned[0] = True
                self.get_logger().warning(f"the robot turns by {by:.2f} rad, {self._doing()}")
            high[0] = high[0] or self._tcp()[2] >= above
            if leg and high[0]:
                self._move(step(self._robot(), leg, self._speed) or (0.0, 0.0))
            reached[0] = reached[0] or bool(until and until())
            touched = (feel and self._pushed(start)) or (
                (feel or touch) and self._tilt.lifted(level)
            )
            return result.done() or gone[0] > 5 or reached[0] or touched

        if not self._pause(last.sec + 15.0, over):
            raise Failed("my arm does not answer")
        if gone[0] > 5:  # pulled out or slipped: stop here instead of finishing the show
            handle.cancel_goal_async()
            self._lost(name)
        if not result.done():
            handle.cancel_goal_async()
            self._pause(1.0, result.done)
            if reached[0]:
                return False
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
        return (feel or touch) and self._tilt.lifted(level)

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
            *(limit[order] for limit in self._limits[self._calm()]),
        )
        return self._trajectory(path, trajectory.joint_names)

    def _trajectory(self, path, joints=kinematics.JOINTS) -> JointTrajectory:
        times, *rows = path
        result = JointTrajectory(joint_names=list(joints))
        for t, q, v, a in zip(times, *(row.tolist() for row in rows), strict=True):
            point = JointTrajectoryPoint(positions=q, velocities=v, accelerations=a)
            point.time_from_start = Duration(sec=int(t), nanosec=int(t % 1 * 1e9))
            result.points.append(point)
        return result

    def _let_go(self) -> None:
        self._valve.publish(Bool(data=False))
        if not self._pause(SEAL, lambda: self._vacuum < LOOSE):
            raise Failed("my hand does not let go")

    def _grips(self) -> bool:
        """A box closes all four cups, and only then the vacuum is strong."""
        return self._vacuum is not None and self._vacuum > HELD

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

    def _turn_scene(self) -> None:
        """Puts the blocks right again if the robot was pushed or has slipped: they are kept as seen
        from it. Once a wall turned with it, into the hand, and there was no way for the arm."""
        was, now = self._scene_from, self._robot()
        if was is None or not self._blocks:
            return
        turned = kinematics.wrap(was.yaw - now.yaw)
        if math.dist((was.x, was.y), (now.x, now.y)) < 0.005 and abs(turned) < 0.01:
            return
        self.get_logger().info(f"the robot has moved from {was} to {now}, the arm takes note")
        for block in self._blocks:
            at = block.pose
            x, y = now.into(*was.out(at.position.x, at.position.y))
            yaw = yaw_of(at.orientation) + turned
            at.position.x, at.position.y = float(x), float(y)
            at.orientation.z, at.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self._scene_from = now
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        scene.world.collision_objects += self._blocks
        self._call(self._apply, ApplyPlanningScene.Request(scene=scene))

    def _set_scene(self, blocks: list[CollisionObject], seen_from: Pose) -> None:
        """`seen_from`: where the robot stands, or will stand, for them to be right."""
        self._blocks, self._scene_from = list(blocks), seen_from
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

    def _attach(self, name: str) -> None:
        self._attached = name
        held = AttachedCollisionObject(link_name="arm_tcp", touch_links=HAND_LINKS)
        held.object.id = name
        held.object.header.frame_id = "arm_tcp"
        size = [v - 0.004 for v in self._size(name)]
        held.object.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=size)]
        held.object.pose.position.z = self._size(name)[2] / 2 + 0.002  # tcp z points down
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
        size = Vector3(**dict(zip("xyz", self._size(self._holding), strict=True)))
        self._state.publish(ArmState(stowed=self._stowed, holding=self._holding, size=size))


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
