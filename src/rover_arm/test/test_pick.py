"""What the arm node decides, without a robot."""

import math
import threading
from collections import defaultdict
from types import SimpleNamespace
from unittest.mock import MagicMock

import numpy as np
import pytest
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.time import Time
from sensor_msgs.msg import Image

from rover_arm import boxes, node, piling, vision
from rover_arm.approach import BUMPER, Pose, after
from rover_interfaces.action import HandleBox
from rover_stacking import pile

PARCEL = boxes.Parcel(0.09, 0.12, (0.078, 0.104))


def robot_that_sees(z: float) -> MagicMock:
    """Stands for the node: the red box is seen with its underside at this height."""
    robot = MagicMock()
    robot._items, robot._holding = {20: "red box"}, ""
    robot._place_ahead, robot._size.return_value = 0.58, (0.09, 0.09, 0.12)
    robot._has_fallen.return_value = False
    robot._robot.return_value = Pose(0.0, 0.0, 0.0)
    robot._look.return_value = robot._search.return_value = vision.Upright(0.8, 0.0, z, 0.0)
    robot._view = SimpleNamespace(target=None)
    return robot


def test_a_lost_box_that_is_back_on_the_table_is_fetched_from_there():
    robot = robot_that_sees(0.425)
    with pytest.raises(node.Failed) as failure:
        node.ArmNode._pick(robot, "red box", None, here=True)
    assert failure.value.advice == HandleBox.Result.LOOK_ELSEWHERE
    robot._grasp.assert_not_called()


def test_a_lost_box_on_the_floor_is_picked_up_from_there():
    robot = robot_that_sees(0.002)
    node.ArmNode._pick(robot, "red box", None, here=True)
    robot._grasp.assert_called_once()


def picture(monkeypatch, found: list, since=0, at_rest=True) -> SimpleNamespace:
    """The node gets one picture in which `found` is recognised, one list for each box."""
    monkeypatch.setattr(node.boxes, "find", lambda *_: found)
    robot = SimpleNamespace(
        _looking_since=Time(nanoseconds=since), _camera=np.eye(3), _searching=threading.Lock(),
        _cloud=np.empty((0, 3)), _tf=MagicMock(), _surfaces=[0.0, 0.425],
        _parcels={20: PARCEL, 21: PARCEL}, _kept=None,
        _hues={20: 2.0, 21: 226.0}, _seen=defaultdict(list), _fallen=defaultdict(int),
        _unplaced=defaultdict(int), _head=SimpleNamespace(still=lambda _: at_rest),
    )  # fmt: skip
    robot._waiting = threading.Semaphore(1)
    robot._placed = lambda *args: node.ArmNode._placed(robot, *args)
    robot._tf.lookup_transform.return_value = TransformStamped()
    image = Image(height=1, width=1, step=3, encoding="rgb8", data=bytes(3))
    image.header.stamp.sec = 1
    node.ArmNode._on_image(robot, image)
    assert not robot._searching.locked()
    return robot


def candidate(x: float, lying=False) -> boxes.Found:
    return boxes.Found(vision.Upright(x, 0.0, 0.0, 0.0), lying, 0.1, 1.0)


def test_a_box_goes_by_its_colour_and_the_best_fit_counts(monkeypatch):
    robot = picture(monkeypatch, [[candidate(1.0), candidate(2.0)], []])
    assert [box.x for box in robot._seen[20]] == [1.0]
    assert not robot._seen[21] and not robot._fallen


def test_a_box_on_its_side_counts_as_fallen_and_is_not_gripped(monkeypatch):
    robot = picture(monkeypatch, [[], [candidate(1.0, lying=True)]])
    assert robot._fallen == {21: 1} and not robot._seen[21]


def test_a_picture_from_before_the_look_is_ignored(monkeypatch):
    assert not picture(monkeypatch, [[candidate(1.0)], []], since=2 * 10**9)._seen


def test_a_picture_taken_while_the_head_turns_is_ignored(monkeypatch):
    assert not picture(monkeypatch, [[candidate(1.0)], []], at_rest=False)._seen


def at(robot: Pose) -> MagicMock:
    me = robot_that_sees(0.425)
    me._robot.return_value, me._speed, me._stand_off = robot, 0.25, 0.49
    me._facing = lambda *args: node.ArmNode._facing(me, *args)
    return me


TABLE = vision.Upright(1.0, 0.0, 0.3, math.pi)
RED = vision.Upright(1.07, 0.2, 0.425, 0.0)


def test_from_in_front_of_the_table_it_goes_forwards_without_a_circle():
    legs = node.ArmNode._way_to(at(Pose(0.0, 0.0, 0.0)), Pose(0.0, 0.0, 0.0), TABLE, RED)
    assert len(legs) == 1 and legs[0].to[0] > 0 and legs[0].to[1] == 0


def test_from_beside_the_table_it_asks_to_be_driven_there():
    beside = Pose(1.2, -1.2, math.pi / 2)
    with pytest.raises(node.NotHere) as failure:
        node.ArmNode._way_to(at(beside), beside, TABLE, RED)
    assert failure.value.advice == HandleBox.Result.GO_THERE


def test_from_too_near_it_makes_room_first():
    near = Pose(0.62, 0.25, 0.0)
    legs = node.ArmNode._way_to(at(near), near, TABLE, vision.Upright(1.07, -0.25, 0.425, 0.0))
    assert legs[0].yaw is not None or legs[0].to[0] < 0.62


def test_without_the_table_in_view_it_asks_to_be_driven_there():
    robot = robot_that_sees(0.425)
    robot._look.return_value = None
    with pytest.raises(node.NotHere):
        node.ArmNode._find_table(robot, None)


# The floor around the square, seen from above by a camera in front of it.
FLOOR = [(x, y, 0.0) for x in np.arange(0.8, 2.6, 0.03) for y in np.arange(-0.5, 0.5, 0.03)]
EYE = MagicMock(translation=np.array([0.9, 0.0, 1.15]))


def pile_seen(
    monkeypatch, stands=None, lids=(), signs=(), built=None, exact=True, read=True
) -> tuple:
    """What the node makes of one look at the square before a sign at (2, 0), seen along x.
    `stands`: where the tapes say that the pile is."""
    robot = MagicMock()
    robot._square_ahead, robot._hues = 0.55, {20: 2.0, 21: 226.0}
    robot._parcels = {20: PARCEL, 21: PARCEL}
    robot._pile = pile.plan([pile.Box(0.09, 0.09, 0.12)] * 27, pile.Reach(0.5), middle_first=True)
    robot._signs, robot._clouds = list(signs), [np.array([*FLOOR, *lids])]
    robot._straightened = lambda *args, **more: node.ArmNode._straightened(robot, *args, **more)
    robot._slot_for = lambda *args: node.ArmNode._slot_for(robot, *args)
    robot._pause.side_effect = lambda *_: robot._kept.append((None, EYE))
    robot._see_pile = lambda *args, **more: node.ArmNode._see_pile(robot, *args, **more)
    asked = MagicMock(return_value=stands)
    monkeypatch.setattr(node.boxes, "straighten", asked)
    frame = pile.Frame(1.45, 0.0, 0.0)
    robot._read = frame if read else None
    box, built = pile.Box(0.09, 0.09, 0.12), set() if built is None else built
    seen = node.ArmNode._see_pile(robot, frame, box, 1.0, False, built, exact)[:3]
    assert robot._kept is None
    return *seen, asked


def test_the_first_box_goes_to_the_middle_of_the_square_before_the_sign(monkeypatch):
    signs = [vision.Upright(2.03, 0.01, 0.5, math.pi - 0.02), vision.Upright(9.0, 0.0, 0.5, 0.0)]
    frame, slot, full, asked = pile_seen(monkeypatch, signs=signs)
    asked.assert_not_called()
    assert not full and frame.yaw == pytest.approx(-0.02)
    middle = 2.03 - 0.55 * math.cos(0.02), 0.01 + 0.55 * math.sin(0.02)
    assert frame.out(slot.x, slot.y) == pytest.approx(middle)


def test_it_never_builds_by_a_direction_it_has_not_read_from_the_sign(monkeypatch):
    """Far off to the side it once went by the way the robot was to stand: 45 degrees wrong."""
    lid = [(1.46 + 0.004 * i, 0.01, 0.12) for i in range(-3, 4)]
    for seen in ((), lid):
        with pytest.raises(node.Unread):
            pile_seen(monkeypatch, (1.46, 0.01, 0.0), seen, read=False)


def test_the_next_box_goes_beside_the_ones_that_stand_there(monkeypatch):
    stands = 1.46, 0.01, 0.03
    lid = [(1.46 + 0.004 * i, 0.01, 0.12) for i in range(-3, 4)]
    frame, slot, full, asked = pile_seen(monkeypatch, stands, lid)
    assert full == {0} and slot.z == 0
    assert asked.call_args.args[1] == [((2.0, 226.0), PARCEL, (0.0, 0.0, 0.0))]
    dx, dy = (a - b for a, b in zip(frame.out(slot.x, slot.y), (1.46, 0.01), strict=True))
    assert max(abs(dx), abs(dy)) == pytest.approx(0.098, abs=0.004)
    assert frame.yaw == pytest.approx(0.03, abs=0.01)


@pytest.mark.parametrize("sign_seen", [True, False])
def test_the_sign_tells_how_the_pile_is_turned_and_the_tapes_only_where_it_is(
    monkeypatch, sign_seen
):
    """By a few tapes the turn was up to 2 degrees wrong, and the pile turned box by box."""
    signs = [vision.Upright(2.0, 0.0, 0.5, math.pi)] * sign_seen
    lid = [(1.46 + 0.004 * i, 0.01, 0.12) for i in range(-3, 4)]
    *_, asked = pile_seen(monkeypatch, (1.46, 0.01, 0.0), lid, signs)
    assert asked.call_args.args[-1] is not sign_seen  # whether it may turn


def test_boxes_whose_tape_is_not_recognised_leave_the_pile_where_the_sign_says(monkeypatch):
    lid = [(1.46 + 0.004 * i, 0.01, 0.12) for i in range(-3, 4)]
    frame, _, full, _ = pile_seen(monkeypatch, None, lid)
    assert full == {0} and frame == pile.Frame(1.45, 0.0, 0.0)


def test_what_the_arm_keeps_clear_of_stays_where_it_is_when_the_robot_is_pushed():
    robot, was, now = MagicMock(), Pose(1.0, 2.0, 0.5), Pose(1.02, 1.97, 0.95)
    wall = node.ArmNode._block(robot, "wall", *was.into(2.0, 2.0), 1.6, -0.5, (2.0, 0.1, 1.6))
    robot._blocks, robot._scene_from = [wall], was
    robot._robot.return_value = was
    node.ArmNode._turn_scene(robot)
    robot._call.assert_not_called()
    robot._robot.return_value = now
    node.ArmNode._turn_scene(robot)
    at = wall.pose
    assert now.out(at.position.x, at.position.y) == pytest.approx((2.0, 2.0))
    assert node.yaw_of(at.orientation) + now.yaw == pytest.approx(0.0)
    robot._call.assert_called_once()
    assert robot._scene_from == now


def test_a_wall_beside_the_pile_is_found_and_a_low_box_is_not_one():
    high, along = np.meshgrid(np.linspace(0, 1.2, 60), np.linspace(-0.4, 0.4, 40))
    wall = np.column_stack([along.ravel(), np.full(along.size, -0.253), high.ravel()])
    box = wall * (1, -1, 0.2)
    found = piling.walls(np.concatenate([wall, box]))
    assert found == pytest.approx([-0.24], abs=0.021)
    assert piling.walls(box) == []


def stops(points, robot, legs) -> bool:
    """Whether one of the points gets into the zone in which the collision monitor stops it."""
    for leg in legs:
        there = after(robot, [leg])
        if leg.to:
            for part in np.linspace(0, 1, 30):
                x, y = robot.x + part * (there.x - robot.x), robot.y + part * (there.y - robot.y)
                ahead, left = Pose(x, y, robot.yaw).into(points[:, 0], points[:, 1])
                if ((ahead > 0) & (ahead < BUMPER[0]) & (abs(left) < BUMPER[1])).any():
                    return True
        robot = there
    return False


@pytest.mark.parametrize("wall", [-0.24, 0.24])
def test_it_goes_to_a_pile_where_neither_boxes_nor_a_wall_stop_it(wall):
    """From the side, the corner of a box got into the zone in which nothing may be. On the way to
    a better place it was the wall."""
    slots = piling.plan(
        [0.15, 0.12, 0.09], [0.1, 0.1, 0.12], [0.9, 0.6, 0.35], [6, 8, 6], 0.5, 0.32
    )
    frame, side = pile.Frame(1.0, 2.0, 0.7), -math.copysign(1, wall)
    for number, slot in enumerate(slots):
        points = piling.corners(slots[:number], [wall], 0.55)
        for x, y in ((-0.82, 0.82), (-0.65, 0.0), (-0.7, 0.3), (-1.0, 0.4), (-0.44, 0.42)):
            robot = Pose(*frame.out(x, side * y), 1.0)
            legs = piling.way(robot, frame, slot, 0.8, slots[:number], [wall], 0.55)
            assert legs, (number, x, y)
            end = after(robot, legs)
            middle = frame.out(slot.x, slot.y)
            # It does not drive for less than 3 cm.
            assert math.dist((end.x, end.y), middle) == pytest.approx(0.8, abs=0.03)
            assert end.into(*middle)[1] == pytest.approx(0, abs=0.03)
            assert not stops(np.column_stack(frame.out(*points.T)), robot, legs), (number, x, y)


def test_the_look_for_where_to_drive_goes_by_the_sign_alone(monkeypatch):
    signs = [vision.Upright(2.01, 0.0, 0.5, math.pi)]
    lids = [(1.45, 0.0, 0.12)] * 5
    frame, slot, full, asked = pile_seen(monkeypatch, lids=lids, signs=signs, exact=False)
    asked.assert_not_called()
    assert full == {0} and slot.z == 0 and frame.x == pytest.approx(1.46)


def test_a_pile_half_a_slot_from_the_sign_is_not_believed_if_boxes_then_fill_two(monkeypatch):
    """Box 1 stood 25 and 20 mm off, and the tapes seemed to say 45 mm: four slots taken by three
    boxes, six by four. By the sign there are as many as it has put there."""
    signs = [vision.Upright(2.0, 0.0, 0.5, math.pi)]
    slots = pile.plan([pile.Box(0.09, 0.09, 0.12)] * 27, pile.Reach(0.5), middle_first=True)
    spots = [(1.45 + s.x, s.y) for s in slots[:3]]
    lids = [
        (x + a, y + b, 0.12)
        for x, y in spots
        for a in np.arange(-0.04, 0.041, 0.016)
        for b in np.arange(-0.04, 0.041, 0.016)
    ]
    built = {0, 1, 2}
    off = (1.45, 0.049, 0.0)
    frame, slot, full, _ = pile_seen(monkeypatch, off, lids, signs, built)
    assert (frame.x, frame.y) == pytest.approx((1.45, 0.0)) and full == built
    # Without a memory of its own there is only what the tapes say.
    assert pile_seen(monkeypatch, off, lids, signs)[0].y == pytest.approx(0.049)


def test_boxes_that_somebody_else_has_put_there_count_after_a_second_look(monkeypatch):
    signs = [vision.Upright(2.0, 0.0, 0.5, math.pi)]
    slots = pile.plan([pile.Box(0.09, 0.09, 0.12)] * 27, pile.Reach(0.5), middle_first=True)
    lids = [
        (1.45 + s.x + a, s.y + b, 0.12)
        for s in slots[:2]
        for a in np.arange(-0.04, 0.041, 0.016)
        for b in np.arange(-0.04, 0.041, 0.016)
    ]
    built = {0}
    _, slot, full, _ = pile_seen(monkeypatch, (1.45, 0.0, 0.0), lids, signs, built)
    assert full == {0, 1} == built and slot == slots[2]


def test_a_pile_that_is_not_where_it_should_be_is_looked_for_beside_that(monkeypatch):
    robot, frame = MagicMock(), pile.Frame(1.45, 0.0, 0.0)
    robot._pile = pile.plan([pile.Box(0.09, 0.09, 0.12)] * 27, pile.Reach(0.5), middle_first=True)
    robot._hues, robot._parcels = {20: 2.0}, {20: PARCEL}

    def near(picture, standing, camera, start, around, only, turned):
        return (1.45, 0.03, 0.0) if abs(start[1] - 0.03) < 0.015 else None

    monkeypatch.setattr(node.boxes, "straighten", near)
    found = node.ArmNode._straightened(robot, frame, {0}, robot._pile[1], [(None, None)])
    assert found == pile.Frame(1.45, 0.03, 0.0)


def test_beside_other_boxes_it_comes_straight_down():
    slots = piling.plan([0.09] * 3, [0.12] * 3, [0.35] * 3, [9, 9, 9], 0.5, 0.32)
    assert not piling.beside(slots[0], [])
    assert piling.beside(slots[1], slots[:1])
    above = next(s for s in slots if s.z > 0.1)
    assert not piling.beside(above, [s for s in slots if s.top <= above.z + 1e-6])


@pytest.mark.parametrize("lid, tape, stands", [(1, 0, 1), (0, 1, 1), (0, 0, 0)])
def test_a_box_in_the_pile_stands_if_its_lid_or_its_tape_is_seen(monkeypatch, lid, tape, stands):
    robot, frame = MagicMock(), pile.Frame(1.45, 0.0, 0.0)
    robot._pile = pile.plan([pile.Box(0.09, 0.09, 0.12)] * 27, pile.Reach(0.5), middle_first=True)
    robot._clouds = [np.array([(1.45, 0.0, 0.12 * lid)] * 5)]
    robot._kept, robot._hues, robot._parcels = [(None, None)] * 3, {20: 2.0}, {20: PARCEL}
    robot._straightened = lambda *args, **more: node.ArmNode._straightened(robot, *args, **more)
    robot._pause.side_effect = lambda _, done: done()
    asked = MagicMock(return_value=(1.45, 0.0, 0.0) if tape else None)
    monkeypatch.setattr(node.boxes, "straighten", asked)
    assert node.ArmNode._stands_there(robot, frame, robot._pile[0], set()) == bool(stands)


def test_a_box_stands_also_when_the_robot_has_slipped_meanwhile(monkeypatch):
    """It is looked for where the pile is now, not where it was before the arm moved."""
    robot, frame = MagicMock(), pile.Frame(1.45, 0.0, 0.0)
    robot._pile = pile.plan([pile.Box(0.09, 0.09, 0.12)] * 27, pile.Reach(0.5), middle_first=True)
    robot._clouds = [np.array([(1.45, 0.05, 0.12)] * 5)]
    robot._kept, robot._hues, robot._parcels = [(None, None)] * 3, {20: 2.0}, {20: PARCEL}
    robot._straightened = lambda *args, **more: node.ArmNode._straightened(robot, *args, **more)
    robot._pause.side_effect = lambda _, done: done()

    def all_but_the_new_one(picture, standing, camera, start, around, only, turned):
        return (1.45, 0.05, 0.0) if only is None else None

    monkeypatch.setattr(node.boxes, "straighten", all_but_the_new_one)
    assert node.ArmNode._stands_there(robot, frame, robot._pile[0], set())


def test_a_box_it_put_there_itself_is_not_forgotten_when_it_is_hidden(monkeypatch):
    hidden = [p for p in FLOOR if abs(p[0] - 1.5) > 0.12 or abs(p[1]) > 0.04]
    monkeypatch.setitem(globals(), "FLOOR", hidden)
    _, slot, full, _ = pile_seen(monkeypatch, built={0})
    assert full == {0} and (slot.x, slot.y) != (0.0, 0.0)


def test_a_box_somebody_took_away_again_leaves_its_slot_free(monkeypatch):
    _, slot, full, _ = pile_seen(monkeypatch, built={0})
    assert not full and (slot.x, slot.y, slot.z) == (0.0, 0.0, 0.0)


def test_every_sign_has_its_own_pile():
    def sign(x: float) -> PoseStamped:
        target = PoseStamped()
        target.pose.position.x = x
        return target

    arm = SimpleNamespace(_built=[])
    node.ArmNode._built_at(arm, sign(1.0)).add(4)
    assert node.ArmNode._built_at(arm, sign(1.05)) == {4}  # the same, seen a little differently
    assert node.ArmNode._built_at(arm, sign(2.0)) == set()


def test_a_picture_waits_for_its_transform_but_never_with_all_threads(monkeypatch):
    robot = picture(monkeypatch, [[candidate(1.0)], []])
    waits = [call.args[3] for call in robot._tf.lookup_transform.call_args_list]
    assert waits == [node.LATE]
    with robot._waiting:  # others wait already
        node.ArmNode._placed(robot, "camera", Time())
    assert robot._tf.lookup_transform.call_args.args[3] == node.NOW
    robot._tf.lookup_transform.side_effect = node.TransformException
    assert node.ArmNode._placed(robot, "camera", Time()) is None
    assert robot._unplaced and robot._waiting.acquire(blocking=False)


@pytest.mark.parametrize("ahead, left", [(1.0, 0.0), (0.7, 0.45), (0.4, 0.3), (0.9, -0.4)])
def test_the_last_way_to_a_spot_is_straight_and_ends_in_reach(ahead, left):
    arm, robot = SimpleNamespace(_place_ahead=0.58), Pose(1.0, 2.0, 0.7)
    leg = node.ArmNode._into_reach(arm, robot.out(ahead, left), robot)
    assert robot.into(*leg.to)[1] == pytest.approx(0.0)  # it does not turn, the arm is out already
    x, y = after(robot, [leg]).into(*robot.out(ahead, left))
    reach = math.hypot(x - node.kinematics.BASE_X, y)
    assert 0.58 - node.kinematics.BASE_X - 1e-6 <= reach <= node.REACH[1] + 1e-6


def looks(first: Exception | None = None, second: Exception | None = None, y=0.0) -> list:
    """What it does until it stands before the last slot: looks, exact or not, and drives. `first`
    and `second`: what goes wrong at these looks. `y`: how far it is off the axis."""
    done, arm = [], MagicMock(_place_ahead=0.58, _square_ahead=0.55, _pile=[], _walls=[])
    slot = pile.Slot(0, 0.0, 0.0, 0.0, (0.1, 0.1, 0.1))

    def see(frame, *_, exact):
        done.append("exact" if exact else "quick")
        if wrong := first if done == ["quick"] else second if done.count("exact") == 1 else None:
            arm._read = None if isinstance(wrong, node.Unread) else frame
            raise wrong
        return frame, slot, set(), True

    arm._see_pile, arm._drive = see, lambda *_, **__: done.append("drive")
    arm._turn_to = lambda *args: node.ArmNode._turn_to(arm, *args)
    arm._robot.return_value, arm._in_odom.return_value = Pose(0.0, y, 0.3), (2.0, 0.0)
    arm._tf.lookup_transform.return_value = TransformStamped()
    arm._size.return_value = (0.1, 0.1, 0.1)
    arm._into_reach = lambda *args: node.ArmNode._into_reach(arm, *args)
    node.ArmNode._next_slot(arm, PoseStamped(), "red box", set())
    return done


def test_it_always_looks_exactly_from_where_it_has_driven_to():
    assert looks() == ["quick", "drive", "exact"]
    # Once it stayed where the first look had found nothing, and turned with the arm out.
    assert looks(node.NoRoom("hidden")) == ["quick", "exact", "drive", "exact"]


def test_it_turns_to_a_sign_it_cannot_read_and_drives_nowhere_until_it_has():
    unread = node.Unread("I can't read the sign")
    assert looks(unread) == ["quick", "drive", "exact", "drive", "exact"]  # the first is the turn
    with pytest.raises(node.Unread) as failure:
        looks(unread, unread)
    assert failure.value.advice == node.HandleBox.Result.GO_CLOSER


def in_a_wall(free_from: float) -> tuple:
    """The arm stands in the wall to the right of the pile, and is free so far to the left."""
    start = node.kinematics.reach_down(0.6, -0.2, 0.4)
    wall = SimpleNamespace(id="wall_right", pose=PoseStamped().pose)
    arm = MagicMock(_blocks=[wall])
    arm._now_at.return_value, arm._tcp.return_value = start, node.kinematics.position(start)
    arm._free = lambda path: node.kinematics.position(path[-1])[1] >= -0.2 + free_from
    arm._timed = lambda postures: postures
    arm._trajectory = lambda postures: node.kinematics.position(postures[-1])
    return node.ArmNode._get_clear(arm), arm._follow


def test_an_arm_that_stands_in_a_wall_first_goes_away_from_it():
    done, follow = in_a_wall(0.05)
    assert done and follow.call_args.args[0] == pytest.approx((0.6, -0.14, 0.4), abs=0.002)
    done, follow = in_a_wall(-1.0)  # it stands free
    assert not done and not follow.called
    done, follow = in_a_wall(1.0)  # nothing helps
    assert not done and not follow.called


def test_there_is_room_around_boxes_higher_than_where_the_next_one_goes():
    """Two were knocked over: the hand passed 1 mm above them, by calculation."""
    robot = MagicMock(_walls=[], _square_ahead=0.55)
    robot._pile = [pile.Slot(i, 0.2 * i, 0.0, 0.1 * i, (0.1, 0.1, 0.1)) for i in range(2)]
    robot._block = lambda name, x, y, top, yaw, size: (name, top, size)
    blocks = node.ArmNode._standing_blocks(
        robot, pile.Frame(1.0, 0.0, 0.0), {0, 1}, Pose(0.0, 0.0, 0.0), 0.1
    )
    lower, higher = blocks[:2]
    assert lower[1] == pytest.approx(0.1) and lower[2][0] < 0.1
    assert higher[1] == pytest.approx(0.2 + node.ROOM) and higher[2][0] > 0.1


@pytest.mark.parametrize("clouds, missing", [(2, True), (1, False)])
def test_it_notices_that_another_box_of_the_pile_is_missing(clouds, missing):
    slots = pile.plan([pile.Box(0.09, 0.09, 0.12)] * 27, pile.Reach(0.5), middle_first=True)
    ground = np.array([(x, y, 0.0) for x in np.arange(-1, 2, 0.02) for y in np.arange(-1, 1, 0.02)])
    camera = SimpleNamespace(translation=np.array([-0.8, 0.0, 1.1]))
    robot = MagicMock(_pile=slots, _kept=[(None, camera)], _clouds=[ground] * clouds)
    frame = pile.Frame(0.0, 0.0, 0.0)
    assert node.ArmNode._gone(robot, frame, {0, 3}) == ({0, 3} if missing else set())
    hidden = ground[ground[:, 0] < min(s.x for s in slots) - 0.1]  # what is hidden is not missing
    robot._clouds = [hidden] * 2
    assert node.ArmNode._gone(robot, frame, {0}) == set()


def test_a_box_that_is_not_seen_is_looked_for_from_elsewhere():
    """Its marker was not read in 66 pictures from one spot, three times over."""
    robot = MagicMock(_holding="", _items={22: "green box"})
    robot._has_fallen.return_value, robot._look.return_value = False, None
    robot._robot.return_value = Pose(0.0, 0.0, 0.0)
    with pytest.raises(node.Lost):
        node.ArmNode._pick(robot, "green box", None, here=False)
    ((leg,),) = robot._drive.call_args.args
    assert leg.to == pytest.approx((-0.12, 0.0)) and robot._look.call_count == 2
