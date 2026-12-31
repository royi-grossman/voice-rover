import numpy as np
import pytest

from rover_stacking import yard
from rover_stacking.area import Area, standing
from rover_stacking.pile import Box

SMALL = Box(0.09, 0.09, 0.12, 0.35)
SIZES = [Box(0.15, 0.15, 0.10, 0.9), Box(0.12, 0.12, 0.10, 0.6), SMALL]
EYE = np.array((-1.1, -0.2, 1.15))


def anywhere(stack, own, others, floor) -> bool:
    return True


def floor() -> yard.Floor:
    y = np.arange(-4, 4, 0.03)
    return yard.Floor(np.column_stack((np.full_like(y, 0.58), y)))


def seen(slots, eye=EYE, off=(0.0, 0.0), noise=0.003, seed=1) -> np.ndarray:
    """What a depth camera sees of boxes on a floor before a wall."""
    a, b = np.meshgrid(np.linspace(-1.0, 1.0, 420), np.linspace(-0.05, -1.6, 330))
    ways = np.column_stack((np.ones(a.size), a.ravel(), b.ravel()))
    far = np.minimum(-eye[2] / ways[:, 2], (0.58 - eye[0]) / ways[:, 0])
    for s in slots:
        low = np.array((s.x - s.size[0] / 2 + off[0], s.y - s.size[1] / 2 + off[1], s.z)) - eye
        high = low + s.size
        one, other = low / ways, high / ways
        enter = np.minimum(one, other).max(axis=1)
        leave = np.maximum(one, other).min(axis=1)
        far = np.where((enter < leave) & (enter > 0), np.minimum(far, enter), far)
    points = eye + ways * far[:, None]
    return points + np.random.default_rng(seed).normal(0, noise, points.shape)


def new(kinds) -> yard.Yard:
    return yard.Yard(kinds, 0.5, anywhere)


@pytest.mark.parametrize("off", [(0, 0), (0.015, -0.015)])
@pytest.mark.parametrize("count", [1, 2, 10, 37, 41, 100, 200, 300, 324])
def test_it_sees_which_piles_stand_there(count, off):
    plan = yard.plan([SMALL] * 324, new([SMALL]), floor())
    after = Area((0, 0), new([SMALL]))
    slot = plan.slots[0]
    for eye in (EYE, None):
        near = eye is None
        if near:  # the next slot was hidden: again from where the robot would stand for it
            eye = np.array((slot.x - 0.72, slot.y - 0.18, 1.15))
        points = seen(plan.slots[:count], eye, off)
        after.learn(points, eye, floor())
        look = after.look(points, eye)
        after.built |= look.firm
        try:
            slot = after.yard.slots[after.yard.next(SMALL, look.judge, floor(), near)]
            break
        except yard.Unseen as hidden:
            slot = after.yard.slots[hidden.number]
        except yard.Refused:
            assert count == 324
            break
    if count < 324:
        wanted = plan.slots[count]
        assert (slot.x, slot.y, slot.z) == pytest.approx((wanted.x, wanted.y, wanted.z))
    places = {(round(s.x, 3), round(s.y, 3), round(s.z, 3)) for s in plan.slots[:count]}
    full = [after.yard.slots[n] for n in look.full]
    assert {(round(s.x, 3), round(s.y, 3), round(s.z, 3)) for s in full} == places


@pytest.mark.parametrize("off", [(0, 0), (-0.015, 0.01)])
def test_it_sees_of_which_size_a_pile_is(off):
    boxes = [SIZES[0]] * 6 + [SIZES[1]] * 7 + [SMALL] * 14
    plan = yard.plan(boxes, new(SIZES), floor())
    found = standing(new(SIZES), seen(plan.slots, off=off), EYE)
    assert {c: k for c, (k, _) in found.items()} == {p.cell: p.box for p in plan.piles}
    count = {p.cell: len({(s.x, s.y) for s in found[p.cell][1]}) for p in plan.piles}
    assert sum(count.values()) == len({(s.x, s.y) for s in plan.slots})


def test_other_things_are_no_piles():
    pallet = yard.Slot(0, 0.2, 0.7, 0.0, (0.6, 0.4, 0.144))
    assert not standing(new(SIZES), seen([pallet]), EYE) and not standing(new(SIZES), seen([]), EYE)
