"""The arm stops when a held box comes down on an edge, instead of lifting the robot."""

from types import SimpleNamespace

import pytest

from rover_arm.approach import Pose
from rover_arm.node import ArmNode, Failed
from rover_arm.tilt import Tilt
from rover_stacking import pile


def turned(rates, step=0.01):
    tilt = Tilt()
    for i, rate in enumerate(rates):
        tilt.turned(5.0 + i * step, rate)
    return tilt


def test_a_robot_that_is_lifted_is_felt_within_a_few_hundredths_of_a_second():
    # The gyroscope when a box came down on its neighbour and the robot slid back by 11 cm.
    measured = [0.0, -0.23, -0.28, -0.51, -0.64, -0.60]
    assert not turned(measured[:3]).lifted(0.0)
    assert turned(measured).lifted(0.0)


def test_the_swing_of_the_arm_is_no_lift():
    assert not turned([0.05, -0.05] * 100).lifted(0.0)
    assert not turned([0.002] * 200).lifted(0.0)  # the drift of a whole placing


def test_a_gap_between_the_messages_counts_as_nothing():
    tilt = turned([0.0])
    tilt.turned(9.0, 0.5)
    assert tilt.angle == 0.0


class Arm:
    """As much of the arm as putting a box down needs. `hits`: for every try, whether the fast
    part was stopped, and how far above its place the box was after the slow part."""

    def __init__(self, hits):
        self.hits, self.did, self.slot = (
            list(hits),
            [],
            pile.Slot(0, 0.0, 0.0, 0.0, (0.15, 0.15, 0.1)),
        )
        self._holding, self._highest_there = "red box", 0.0
        self._joints, self._clouds = dict.fromkeys(("arm_1", "arm_6"), 0.0), []
        self._view, self._scene, self.z = SimpleNamespace(target=None), set(), 0.6

    def __getattr__(self, name):
        if name.startswith("__"):
            raise AttributeError(name)
        return lambda *args, **kwargs: None

    def _put_down(self, *args, **kwargs):
        return ArmNode._put_down(self, *args, **kwargs)

    def _size(self, name):
        return 0.15, 0.15, 0.1

    def _area_at(self, target):
        return SimpleNamespace(yard=SimpleNamespace(slots=[self.slot]), built=set())

    def _next_slot(self, target, name, area):
        self.did.append("look")
        self.fast, self.above = self.hits.pop(0)
        return pile.Frame(0.8, 0.0, 0.0), self.slot, set(), 0.0

    def _robot(self):
        return Pose(0.0, 0.0, 0.0)

    def _square(self, yaw):
        return yaw

    def _grips(self):
        return True

    def _now(self):
        return 0.0

    def _tcp(self):
        return 0.8, 0.0, self.z

    def _line(self, *points, feel=False, touch=False, **_):
        self.z = points[-1][2] + (self.above if feel else 0.05 if self.fast else 0.0)
        self.did.append("slow" if feel else "fast")
        return self.above > 0 if feel else touch and self.fast

    def _stow(self, then=None):
        self.did.append("fold")

    def _let_go(self):
        self.did.append("let go")
        raise StopIteration  # what comes after it is not looked at here

    def get_logger(self):
        return SimpleNamespace(info=lambda _: None, warning=lambda _: None)


@pytest.fixture
def joints(monkeypatch):
    monkeypatch.setattr("rover_arm.node.kinematics.JOINTS", ("arm_1", *["arm_6"] * 5))


@pytest.mark.parametrize("above", [0.0, 0.003])
def test_a_box_that_reaches_its_place_is_let_go(joints, above):
    arm = Arm([(False, above)])
    with pytest.raises(StopIteration):
        arm._put_down(None, True)
    assert arm.did == ["look", "fast", "slow", "let go"]


@pytest.mark.parametrize("hit, moves", [((True, 0.0), ["fast"]), ((False, 0.02), ["fast", "slow"])])
def test_a_box_on_an_edge_is_lifted_again_and_the_place_looked_for_anew(joints, hit, moves):
    arm = Arm([hit, (False, 0.0)])
    with pytest.raises(StopIteration):
        arm._put_down(None, True)
    assert arm.did == ["look", *moves, "fold", "look", "fast", "slow", "let go"]


def test_after_the_second_time_it_keeps_the_box_and_says_so(joints):
    arm = Arm([(True, 0.0), (True, 0.0)])
    with pytest.raises(Failed, match="in the way"):
        arm._put_down(None, True)
    assert arm.did == ["look", "fast", "fold"] * 2


def test_a_box_that_was_stopped_is_lifted_over_the_highest_of_the_pile(joints, monkeypatch):
    arm, lifted = Arm([]), []
    arm._stowed, arm._highest_there, arm._highest, arm.z = False, 0.42, 0.12, 0.38
    arm._joint_move = lambda goal, leg, up, above, between: lifted.append(up[0][2])
    monkeypatch.setattr("rover_arm.node.kinematics.points_down", lambda _: True)
    ArmNode._stow(arm)
    assert lifted[0] - 0.1 > 0.42 + 0.02  # the underside of what hangs from the hand
