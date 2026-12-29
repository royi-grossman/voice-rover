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
            cost = round(max(sides) / min(sides), 3), nx * ny * nz
            if least is None or cost < least:
                best, least = (nx, ny), cost
    if best is None:
        raise CannotBuild("the boxes are higher than the arm reaches")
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
    counts = [{max(1, round(side / p) + d) for d in (-1, 0, 1, 2)} for p in pitch]
    best, least = None, math.inf
    for nx, ny in itertools.product(*counts):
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


def occupied(slots: Sequence[Slot], seen: Sequence[tuple[float, float, float]], within=0.05):
    """For every slot the number of the box that was seen there, else None. `seen`: x, y and z of
    the undersides in the frame of the pile."""
    result = []
    for slot in slots:
        away = [math.dist((slot.x, slot.y, slot.z), spot) for spot in seen]
        i = min(range(len(seen)), key=away.__getitem__, default=None)
        result.append(i if i is not None and away[i] < within else None)
    return result


def next_free(taken: Sequence[int | None]) -> int | None:
    """The number of the slot to fill next, from what occupied() says. The pile was built in order:
    a box that is not seen, but should stand before one that is, is hidden."""
    last = max((i for i, box in enumerate(taken) if box is not None), default=-1)
    return last + 1 if last + 1 < len(taken) else None


def _carries(lower: Slot, upper: Slot) -> bool:
    return abs(lower.top - upper.z) < LEVEL and all(
        abs(a - b) < (s + t) / 2 - TINY
        for a, b, s, t in ((lower.x, upper.x, lower.size[0], upper.size[0]),
                           (lower.y, upper.y, lower.size[1], upper.size[1]))
    )  # fmt: skip


def beside(
    slot: Slot, slots: Sequence[Slot], seen: Sequence[tuple[float, float, float] | None], gap=GAP
) -> tuple[float, float, float]:
    """x, y and the turn of a box that lines up with the boxes which really stand next to its slot
    or below it. `seen`: x, y and yaw in the frame of the pile for every slot, None if not known."""
    votes = []
    for other, at in zip(slots, seen, strict=True):
        if at is None or other is slot:
            continue
        level = abs(other.z - slot.z) < LEVEL
        near = all(
            abs(a - b) < (s + t) / 2 + 2 * gap
            for a, b, s, t in ((slot.x, other.x, slot.size[0], other.size[0]),
                               (slot.y, other.y, slot.size[1], other.size[1]))
        )  # fmt: skip
        if near and (level or _carries(other, slot)):
            x, y, yaw = at
            c, s = math.cos(yaw), math.sin(yaw)
            dx, dy = slot.x - other.x, slot.y - other.y
            votes.append((x + c * dx - s * dy, y + s * dx + c * dy, yaw))
    if not votes:
        return slot.x, slot.y, 0.0
    x, y, yaw = np.mean(votes, axis=0)
    return float(x), float(y), float(yaw)
