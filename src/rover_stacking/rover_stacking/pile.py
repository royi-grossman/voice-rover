"""Which box goes where in a pile, and in which order.

A pile has a frame of its own: x points away from whoever builds it, y to the left, z up, and the
origin is the middle of its underside on the floor. All boxes are parallel to it. Lengths are in
metres.

Boxes of one size become a block as near to a cube as the reach allows. Of several sizes the large
and heavy ones go to the bottom, and one size after the other, so that a layer is of one size where
the numbers allow it.
"""

from __future__ import annotations

import itertools
import math
from collections.abc import Callable, Sequence
from dataclasses import dataclass

import numpy as np

GAP = 0.008  # between two boxes side by side
SUPPORT = 0.8  # least share of the underside of a box that stands on something
LEVEL = 0.002  # tops that differ by less are one level
TINY = 1e-6
MOVED = 0.045  # a box further from its slot is not one of the pile
# How exactly a pile is known beforehand, and a box that was seen: position in m, turn in rad.
KNOWN, SEEN = (0.02, 0.05), (0.004, 0.02)
ENOUGH = 4  # points of a depth picture that are something


class CannotBuild(ValueError):
    """There is no pile of these boxes that can be reached."""


@dataclass(frozen=True)
class Box:
    length: float
    width: float
    height: float
    weight: float = 1.0

    @property
    def size(self) -> tuple[float, float, float]:
        return self.length, self.width, self.height


@dataclass(frozen=True)
class Reach:
    """What the arm can do that builds the pile."""

    high: float  # of the top of the pile
    # How far behind the near side of the pile the middle of a box may be set down, when the box has
    # to be carried over things of a height.
    far: Callable[[float], float] = lambda height: math.inf
    wide: float = math.inf  # the pile, from its left to its right side: how much room there is


@dataclass(frozen=True)
class Slot:
    """A place for one box. x and y of its middle, z of its underside."""

    box: int  # its number in the list of boxes
    x: float
    y: float
    z: float
    size: tuple[float, float, float]  # along x, y and z of the pile

    @property
    def top(self) -> float:
        return self.z + self.size[2]


@dataclass(frozen=True)
class Frame:
    """Where a pile is: its middle and the direction of its x axis."""

    x: float
    y: float
    yaw: float

    def out(self, x: float, y: float) -> tuple[float, float]:
        """A point of the pile in the outer frame."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return self.x + c * x - s * y, self.y + s * x + c * y

    def into(self, x: float, y: float) -> tuple[float, float]:
        dx, dy = x - self.x, y - self.y
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return c * dx + s * dy, -s * dx + c * dy


def from_corner(corner: Frame, slots: Sequence[Slot]) -> Frame:
    """The frame of a pile whose near right corner is there."""
    low, _ = outline(slots)
    return Frame(*corner.out(-low[0], -low[1]), corner.yaw)


def outline(slots: Sequence[Slot]) -> tuple[np.ndarray, np.ndarray]:
    low, high = edges(slots)
    return low.min(axis=0), high.max(axis=0)


def edges(slots: Sequence[Slot]) -> tuple[np.ndarray, np.ndarray]:
    """The lower and the upper corner of every box, one row each."""
    middle = np.array([(s.x, s.y, s.z) for s in slots], float).reshape(-1, 3)
    size = np.array([s.size for s in slots], float).reshape(-1, 3)
    half = size / 2 * (1, 1, 0)
    return middle - half, middle + half + size * (0, 0, 1)


def support(slot: Slot, others: Sequence[Slot]) -> float:
    """Share of the underside that stands on the floor or on other boxes."""
    if slot.z < LEVEL:
        return 1.0
    low, high = edges([slot])
    below = [s for s in others if abs(s.top - slot.z) < LEVEL]
    if not below:
        return 0.0
    their_low, their_high = edges(below)
    both = np.minimum(high, their_high) - np.maximum(low, their_low)
    return float(both[:, :2].clip(0).prod(axis=1).sum() / (slot.size[0] * slot.size[1]))


def plan(
    boxes: Sequence[Box], reach: Reach, gap: float = GAP, middle_first: bool = False
) -> list[Slot]:
    """A slot for every box, in the order to build them.

    `middle_first`: begin in the middle of the first layer, for a pile that may stay at one box.
    """
    if not boxes:
        return []
    same = len(set(boxes)) == 1
    slots = block(boxes[0], len(boxes), reach, gap) if same else mixed(boxes, reach, gap)
    slots = order(slots, reach)
    if middle_first:
        ground = [s for s in slots if s.z < LEVEL]
        first = min(ground, key=lambda s: math.hypot(s.x, s.y))
        slots = [first, *(s for s in slots if s is not first)]
    if same:  # any of them fits anywhere
        slots = [Slot(i, s.x, s.y, s.z, s.size) for i, s in enumerate(slots)]
    return slots


def block(box: Box, count: int, reach: Reach, gap: float = GAP) -> list[Slot]:
    """The most cube-like block for that many boxes. The last layer may be incomplete."""
    layers = min(count, int((reach.high + TINY) / box.height))
    best, least = None, None
    for nz in range(1, layers + 1):
        for nx in range(1, math.ceil(count / nz) + 1):
            ny = math.ceil(count / nz / nx)
            sides = nx * (box.length + gap) - gap, ny * (box.width + gap) - gap, nz * box.height
            if sides[1] > reach.wide + TINY:
                continue
            cost = round(max(sides) / min(sides), 3), nx * ny * nz
            if least is None or cost < least:
                best, least = (nx, ny), cost
    if best is None:
        raise CannotBuild("the boxes are higher than the arm reaches, or wider than the room")
    nx, ny = best
    return [
        Slot(
            i,
            (nx - 1 - i // ny % nx - (nx - 1) / 2) * (box.length + gap),
            (i % ny - (ny - 1) / 2) * (box.width + gap),
            i // (nx * ny) * box.height,
            box.size,
        )
        for i in range(count)
    ]


def mixed(boxes: Sequence[Box], reach: Reach, gap: float = GAP) -> list[Slot]:
    """Tries several outlines and keeps the most cube-like, best filled pile."""
    ranked = sorted(
        range(len(boxes)),
        key=lambda i: (-boxes[i].length * boxes[i].width, -boxes[i].weight, boxes[i].size),
    )
    volume = sum(math.prod(b.size) for b in boxes)
    largest = boxes[ranked[0]]
    pitch = largest.length + gap, largest.width + gap
    side = volume ** (1 / 3)
    counts = [{max(1, round(side / p) + d) for d in range(-1, 4)} for p in pitch]
    best, least = None, math.inf
    for nx, ny in itertools.product(*counts):
        if ny * pitch[1] - gap > reach.wide + TINY:
            continue
        slots = _pack(boxes, ranked, (nx * pitch[0] - gap, ny * pitch[1] - gap), reach.high, gap)
        if slots is None:
            continue
        low, high = outline(slots)
        sides = high - low
        cost = sides.max() / sides.min() - volume / sides.prod()
        if cost < least:
            best, least = slots, cost
    if best is None:
        raise CannotBuild("the boxes do not fit under the height that the arm reaches")
    low, high = outline(best)
    x, y, _ = (low + high) / 2
    return [Slot(s.box, s.x - x, s.y - y, s.z, s.size) for s in best]


def _pack(boxes, ranked, area, high: float, gap: float) -> list[Slot] | None:
    """Box by box to the lowest place that supports it, there the furthest, then the rightmost."""
    slots: list[Slot] = []
    full: dict[tuple, set[float]] = {}  # levels without room, for each size
    levels = {0.0}
    for i in ranked:
        box = boxes[i]
        sides = (box.length, box.width), (box.width, box.length)
        length, width = max(sides, key=lambda size: _fits(size, area, gap))
        size = length, width, box.height
        for level in sorted(levels - full.setdefault(size, set())):
            if level + box.height > high + TINY:
                return None
            if spot := _room(slots, size, level, area, gap):
                slots.append(Slot(i, *spot, level, size))
                top = round(level + box.height, 4)
                levels.add(top)
                for known in full.values():
                    known.discard(top)
                break
            full[size].add(level)
        else:
            return None
    return slots


def _fits(size, area, gap: float) -> int:
    return math.prod(int((a + gap + TINY) / (b + gap)) for a, b in zip(area, size, strict=True))


def _room(slots, size, level: float, area, gap: float) -> tuple[float, float] | None:
    low, high = edges(slots)
    beside = (low[:, 2] < level + size[2] - LEVEL) & (high[:, 2] > level + LEVEL)
    below = np.abs(high[:, 2] - level) < LEVEL
    if level > 0 and not below.any():
        return None
    xs = [area[0] - size[0], *(low[beside, 0] - gap - size[0]), *(high[below, 0] - size[0])]
    ys = [0.0, *(high[beside, 1] + gap), *(low[below, 1])]
    xs = np.unique(np.round([x for x in xs if x > -TINY], 5))[::-1]
    ys = np.unique(np.round([y for y in ys if y + size[1] < area[1] + TINY], 5))
    if not len(xs) or not len(ys):
        return None
    spots = np.array(list(itertools.product(xs, ys)))
    ends = spots + size[:2]
    near = gap - 1e-4
    blocked = (low[beside, None, :2] < ends + near) & (high[beside, None, :2] > spots - near)
    good = ~blocked.all(axis=2).any(axis=0)
    if level > 0:
        both = np.minimum(high[below, None, :2], ends) - np.maximum(low[below, None, :2], spots)
        held = both.clip(0).prod(axis=2).sum(axis=0) / (size[0] * size[1])
        good &= held >= SUPPORT
    if not good.any():
        return None
    x, y = spots[int(np.argmax(good))]
    return float(x + size[0] / 2), float(y + size[1] / 2)


def order(slots: Sequence[Slot], reach: Reach) -> list[Slot]:
    """Layer by layer, each from the far side to the near one, as long as the arm reaches over what
    is already there. Otherwise the far part of the pile grows first.

    Found backwards: from the finished pile one box after the other is taken away that nothing
    is above and that can be reached. What was reached before can still be reached later.
    """
    low, high = edges(slots)
    left, taken = np.ones(len(slots), bool), []
    crossed = (low[:, None, :2] < high[None, :, :2] - TINY).all(axis=2)
    crossed &= crossed.T
    under = crossed & (high[:, None, 2] < low[None, :, 2] + LEVEL)
    preferred = sorted(range(len(slots)), key=lambda i: (-slots[i].z, slots[i].x, slots[i].y))
    while left.any():
        near, top = low[left, 0].min(), high[left, 2].max()
        far = reach.far(top)
        for i in preferred:
            if left[i] and not (under[i] & left).any() and slots[i].x - near <= far + TINY:
                left[i] = False
                taken.append(slots[i])
                break
        else:
            raise CannotBuild("a part of the pile is out of reach")
    return taken[::-1]


def fit(
    frame: Frame,
    slots: Sequence[Slot],
    seen: Sequence[tuple[float, float, float, float]],
    around: Slot | None = None,
) -> tuple[Frame, set[int]]:
    """Where the pile really stands, from the boxes that were seen in it, and the numbers of their
    slots.

    `seen`: x, y and z of the undersides and the yaw, in the frame that `frame` is given in; the
    same box may be in there more than once. What fits no slot is left out. `around`: a slot whose
    neighbours count most, because there the pile has to be straight.
    """
    rows, found = [], set()
    for x, y, z, yaw in seen:
        spot = (*frame.into(x, y), z)
        i = min(range(len(slots)), key=lambda i: math.dist(_foot(slots[i]), spot))
        slot = slots[i]
        if math.dist(_foot(slot), spot) > min(MOVED, 0.45 * min(slot.size[:2])):
            continue
        found.add(i)
        away = math.dist(_foot(slot), _foot(around)) if around else 0.0
        turned = math.remainder(yaw - frame.yaw, math.pi / 2)
        rows.append((slot.x, slot.y, spot[0] - slot.x, spot[1] - slot.y, turned, away))
    if not rows:
        return frame, found
    # x, y and turn of the pile, small, in its own frame. What was thought before counts a little.
    left = [np.diag((1 / KNOWN[0], 1 / KNOWN[0], 1 / KNOWN[1]))]
    right = [np.zeros(3)]
    for x, y, dx, dy, turned, away in rows:
        weight = np.array([1 / SEEN[0], 1 / SEEN[0], 1 / SEEN[1]]) * math.exp(-away / 0.2)
        left.append(np.array(((1, 0, -y), (0, 1, x), (0, 0, 1))) * weight[:, None])
        right.append(np.array((dx, dy, turned)) * weight)
    x, y, turn = np.linalg.lstsq(np.vstack(left), np.concatenate(right), rcond=None)[0]
    return Frame(*frame.out(x, y), frame.yaw + float(turn)), found


def _foot(slot: Slot) -> tuple[float, float, float]:
    return slot.x, slot.y, slot.z


def filled(slots: Sequence[Slot], points: np.ndarray, margin: float = 0.025) -> set[int]:
    """The slots with something in them. `points`: what a depth camera sees, N x 3, in the frame of
    the pile. `margin`: so near to the sides of a slot nothing counts, it may belong to the next."""
    full: set[int] = set()
    for i in sorted(range(len(slots)), key=lambda i: -slots[i].z):
        slot = slots[i]
        inside = np.abs(points[:, :2] - (slot.x, slot.y)) < np.array(slot.size[:2]) / 2 - margin
        high = (points[:, 2] > slot.z + 0.04) & (points[:, 2] < slot.top + 0.03)
        covered = any(j in full for j in range(len(slots)) if _under(slot, slots[j]))
        if covered or np.count_nonzero(inside.all(axis=1) & high) >= ENOUGH:
            full.add(i)
    return full


def empty(slots: Sequence[Slot], points: np.ndarray, eye: Sequence[float]) -> set[int]:
    """The slots a depth camera has seen through, to something behind them. What is hidden by other
    boxes is not among them. `points`, `eye`: as in filled(), and where they were seen from."""
    ways = points - np.asarray(eye)
    result = set()
    for i, slot in enumerate(slots):
        half = np.array(slot.size[:2]) / 2 - 0.02
        low = np.array((slot.x - half[0], slot.y - half[1], slot.z + 0.03))
        high = np.array((slot.x + half[0], slot.y + half[1], slot.top - 0.01))
        with np.errstate(divide="ignore", invalid="ignore"):
            one, other = (low - eye) / ways, (high - eye) / ways
        enter = np.minimum(one, other).max(axis=1)
        leave = np.maximum(one, other).min(axis=1)
        through = (enter > 0) & (enter < leave) & (leave < 1.0)
        if np.count_nonzero(through) >= ENOUGH:
            result.add(i)
    return result


def firm(slots: Sequence[Slot], full: set[int], points: np.ndarray) -> set[int]:
    """Those of the filled slots that a lid is seen to cover to all four sides, and what is below
    them. A box that stands across two slots makes both of them filled, but neither firm."""
    result: set[int] = set()
    for i in sorted(full, key=lambda i: -slots[i].z):
        slot = slots[i]
        lid = points[np.abs(points[:, 2] - slot.top) < 0.02, :2]
        lid = (lid - (slot.x, slot.y)) / slot.size[:2]
        lid = lid[(np.abs(lid) < 0.5).all(axis=1)]
        sides = [np.count_nonzero(sign * lid[:, k] > 0.2) for k in (0, 1) for sign in (1, -1)]
        if min(sides) >= 2 or any(_under(slot, slots[j]) for j in result):
            result.add(i)
    return result


def next_free(
    slots: Sequence[Slot],
    full: set[int],
    box: Box,
    seen_empty: set[int] | None = None,
    stable: set[int] | None = None,
) -> int | None:
    """The number of the first slot for a box of that size whose supports are all there. With
    `seen_empty`, only one of those. With `stable`, only on top of those."""
    carrying = full if stable is None else stable
    for i, slot in enumerate(slots):
        if i in full or sorted(slot.size[:2]) != sorted(box.size[:2]) or slot.size[2] != box.height:
            continue
        if seen_empty is not None and i not in seen_empty:
            continue
        if all(j in carrying for j, other in enumerate(slots) if _under(other, slot)):
            return i
    return None


def _under(lower: Slot, upper: Slot) -> bool:
    return lower.top < upper.z + LEVEL and all(
        abs(a - b) < (s + t) / 2 - TINY
        for a, b, s, t in ((lower.x, upper.x, lower.size[0], upper.size[0]),
                           (lower.y, upper.y, lower.size[1], upper.size[1]))
    )  # fmt: skip
