import numpy as np
import pytest

neighbours = pytest.importorskip("rover_fleet.neighbours")


def test_the_mask_is_full_in_the_middle_and_fades():
    cells = neighbours.mask(0.5)
    row = cells[cells.shape[0] // 2]
    middle = len(row) // 2
    assert row[middle] == 100
    assert row[0] < 20
    assert all(np.diff(row[middle:].astype(int)) <= 0)
    assert (cells == cells.T).all()


def test_the_robot_is_never_inside_what_its_planner_must_avoid():
    far, near = neighbours.lethal_radius(5.0), neighbours.lethal_radius(0.7)
    assert far == pytest.approx(neighbours.BODY + neighbours.PLANNER_RADIUS)
    assert near < 0.7 - neighbours.CELL
    assert neighbours.lethal_radius(0.0) == 0.0


def test_the_outline_turns_with_the_robot():
    points = neighbours.outline(2.0, 1.0, np.pi / 2)
    assert np.ptp(points[:, 0]) == pytest.approx(2 * neighbours.HALF_WIDTH)
    assert np.ptp(points[:, 1]) == pytest.approx(2 * neighbours.HALF_LENGTH)
    assert points[:, :2].mean(axis=0) == pytest.approx((2.0, 1.0))


def side(me, other, velocity):
    return neighbours.Meeting().wrong_side(me, other, velocity, 0.0)


def test_two_robots_that_meet_avoid_opposite_sides():
    one, two = (0.0, 0.0), (4.0, 0.0)
    ones, twos = side(one, two, (-0.5, 0.0)), side(two, one, (0.5, 0.0))
    assert ones[1] > 0.5 and twos[1] < -0.5  # each its own left, so both keep right
    assert ones[0] == pytest.approx(0.0)


@pytest.mark.parametrize("velocity", [(0.0, 0.0), (0.5, 0.0), (0.0, 0.5)])
def test_no_side_is_wrong_when_it_does_not_come_towards_me(velocity):
    assert side((0.0, 0.0), (4.0, 0.0), velocity) == (0.0, 0.0)


def test_the_side_stays_until_they_are_past_each_other():
    """As recorded: both turned to the same side, drove on side by side and came down to 0.08 m."""
    track = [  # x and y of both
        (-1.11, -0.07, 1.15, 0.22),
        (-0.54, 0.46, 0.44, 0.56),
        (-0.42, 0.73, 0.42, 0.62),
        (-0.22, 1.38, 0.61, 1.25),
        (0.05, 2.23, 0.65, 2.10),
    ]
    speeds = [((0.4, 0.1), (-0.5, 0.1)), ((0.2, 0.3), (-0.3, 0.2))] + 3 * [((0.05, 0.3),) * 2]
    ones, twos = neighbours.Meeting(), neighbours.Meeting()
    for i, ((ax, ay, bx, by), (va, vb)) in enumerate(zip(track, speeds, strict=True)):
        a = ones.wrong_side((ax, ay), (bx, by), vb, 2.0 * i)
        b = twos.wrong_side((bx, by), (ax, ay), va, 2.0 * i)
        assert a[1] > 0.7 and b[1] < -0.7
    assert ones.wrong_side((1.0, -0.6), (0.6, 0.6), (0.0, 0.0), 11.0) == (0.0, 0.0), "past"


def test_a_side_is_not_kept_for_a_robot_that_has_stopped():
    meeting = neighbours.Meeting()
    assert meeting.wrong_side((0.0, 0.0), (2.0, 0.0), (-0.5, 0.0), 0.0) != (0.0, 0.0)
    still = (0.0, 0.0), (1.5, 0.0), (0.0, 0.0)
    assert meeting.wrong_side(*still, 5.0) != (0.0, 0.0)
    assert meeting.wrong_side(*still, 5.0 + neighbours.FORGET) == (0.0, 0.0)


def test_the_wrong_side_costs_but_is_not_forbidden():
    cells = neighbours.mask(0.4, (0.0, 0.8))
    middle = cells.shape[0] // 2
    above, below = cells[middle + 7, middle], cells[middle - 7, middle]
    assert 80 <= above <= 90
    assert below < 50
    assert (cells == 100).sum() == (neighbours.mask(0.4) == 100).sum()


def test_the_wrong_side_reaches_half_way_to_me():
    me, other = (0.0, 0.0), (6.0, 0.0)
    left = side(me, other, (-0.5, 0.0))
    towards = neighbours.half_way(left, 6.0, 0.4)
    assert towards == pytest.approx((-2.5, 0.0)), "towards me"
    cells = neighbours.mask(0.4, left, towards)
    middle = cells.shape[0] // 2
    ahead = cells[:, middle - 20]  # 2 m before the other one
    assert ahead[middle + 9] == 90 and ahead[middle - 9] < 25
    assert (cells == 100).sum() == (neighbours.mask(0.4) == 100).sum()
    assert neighbours.half_way(left, 3.0, 0.4) == pytest.approx((-1.1, 0.0))
    assert neighbours.half_way(left, 0.7, 0.4) == pytest.approx((0.0, 0.0))
    assert neighbours.half_way((0.0, 0.0), 6.0, 0.4) == (0.0, 0.0), "nobody is coming"


def test_a_goal_the_other_robot_is_about_to_leave_can_be_planned_to():
    assert neighbours.lethal_radius(5.0, 0.3) == pytest.approx(0.1)
    assert neighbours.lethal_radius(5.0, 4.0) == neighbours.lethal_radius(5.0)


@pytest.fixture
def node():
    rclpy = pytest.importorskip("rclpy")
    rclpy.init(domain_id=32)
    node = neighbours.Neighbours()
    node.now = lambda: 10.0
    node.others["robot_2"] = (3.0, 1.0, 0.0)
    node.places = {"area a": (3.2, 1.0)}
    yield node
    node.destroy_node()
    rclpy.shutdown()


def test_only_a_robot_on_its_way_elsewhere_makes_room(node):
    status = neighbours.MissionStatus
    node.on_status(status(state=status.NAVIGATING, place="area A"))
    node.on_other_status("robot_2", status(state=status.SUCCEEDED))
    assert node.goal_gap("robot_2") == np.inf
    node.on_other_status("robot_2", status(state=status.NAVIGATING))
    assert node.goal_gap("robot_2") == pytest.approx(0.2)
    node.now = lambda: 20.0  # its mission has fallen silent
    assert node.goal_gap("robot_2") == np.inf
