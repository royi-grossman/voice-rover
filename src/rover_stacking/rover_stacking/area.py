"""What stands in an area, by what a depth camera sees of it. No ROS in here.

The robot keeps no list of its piles over a restart. It looks, and what it sees tells which piles
are full, which one is being built, and of which size they are.
"""

from __future__ import annotations

import itertools

import numpy as np

from rover_stacking import pile
from rover_stacking.yard import SQUARE, Box, Floor, Stack, Yard

SHIFTS = (0.0, 0.01, -0.01, 0.02, -0.02)  # m: so far the sign errs
FLAT = 0.012  # m a lid may seem higher or lower than it is
LOW = 0.06  # m: below that is the floor
BORDER = 0.025  # m on the sides of a pile that may show the next one
CELL = 0.02  # m
SMEARED = 0.06  # m around a pile that the map shows as taken as well
ALIKE = 0.5  # share of the lids that has to fit a layout


class Area:
    """One painted square and what is beside it."""

    def __init__(self, spot: tuple[float, float], yard: Yard):
        self.spot, self.yard = spot, yard
        self.built: set[int] = set()  # the slots it knows to be taken, by its own work or by sight
        self.told: set[tuple[int, int]] = set()  # the piles of which it was said what is left out

    def look(self, points: np.ndarray, eye, margin: float = 0.025) -> Look:
        return Look(self, points, eye, margin)

    def learn(self, points: np.ndarray, eye, floor: Floor) -> bool:
        """Takes in the piles it does not know yet. Says whether there were any."""
        known = len(self.yard.slots)
        found = standing(self.yard, points, eye)
        self.yard.restore(found, floor)
        for cell, (_, stacks) in found.items():
            tops = {(s.x, s.y): s.top for s in stacks}
            slots = [self.yard.slots[n] for n in self.yard.at(cell).slots]
            self.built |= {s.box for s in slots if s.top < tops.get((s.x, s.y), 0) + 0.01}
        return len(self.yard.slots) > known


def ground(occupied: np.ndarray, unknown: np.ndarray, walls, yard: Yard) -> Floor:
    """The floor around the square, by the map and by the walls the camera sees beside it, as y.
    `occupied`, `unknown`: cells of the map, N x 2. What the map shows in the square and where a
    pile stands is boxes, and nothing is a wall there. Where nobody has looked yet there is no room
    for a pile beside the square."""
    keep = (np.abs(occupied) > SQUARE / 2).any(axis=1)
    for p in yard.piles:
        middle = yard.middle(*p.cell)
        half = np.array(yard.pitch) / 2 + SMEARED
        beside = (np.abs(occupied - middle) < half).all(axis=1)
        keep &= ~beside
    aside = (np.abs(unknown[:, 1]) > SQUARE / 2) & (unknown[:, 0] > -SQUARE)
    along = np.arange(-SQUARE, SQUARE / 2, 0.03)
    lines = [np.column_stack((along, np.full_like(along, y))) for y in walls]
    return Floor(np.concatenate([occupied[keep], unknown[aside], *lines]))


class Look:
    """`points`: what a depth camera sees, N x 3, in the frame of the square. `eye`: from where."""

    def __init__(self, area: Area, points: np.ndarray, eye, margin: float):
        self._area, self.points, self.eye, self._margin = area, points, eye, margin
        self._known: dict[tuple[int, int], tuple[set, set, set, set]] = {}

    def judge(self, slots) -> tuple[set[int], set[int], set[int]]:
        """Of one pile: what is taken, what is seen to be empty, and what can carry something. What
        is hidden is not empty, and what it knows to be taken is so until it sees through there."""
        return self._of(slots)[:3]

    def _of(self, slots):
        key = slots[0].box, len(slots)
        if key not in self._known:
            built = {i for i, s in enumerate(slots) if s.box in self._area.built}
            low, high = pile.outline(slots)
            near = (np.abs(self.points[:, :2] - (low + high)[:2] / 2)
                    < (high - low)[:2] / 2 + 0.03).all(axis=1)  # fmt: skip
            near = self.points[near]
            empty = set()
            if self.eye is not None:
                empty = pile.empty(slots, _through(self.points, self.eye, low, high), self.eye)
            full = pile.filled(slots, near, self._margin) | (built - empty)
            firm = pile.firm(slots, full, near)
            self._known[key] = full, empty, (built & full) | firm, firm
        return self._known[key]

    def _all(self, which: int) -> set[int]:
        yard = self._area.yard
        return {
            p.slots[i]
            for p in yard.piles
            for i in self._of([yard.slots[n] for n in p.slots])[which]
        }

    @property
    def full(self) -> set[int]:
        return self._all(0)

    @property
    def empty(self) -> set[int]:
        return self._all(1)

    @property
    def firm(self) -> set[int]:
        """The taken ones whose lids it sees, and what is below them."""
        return self._all(3)


def _through(points: np.ndarray, eye, low, high) -> np.ndarray:
    """The points behind or in a block, as seen from there."""
    ways = points - np.asarray(eye)
    with np.errstate(divide="ignore", invalid="ignore"):
        one, other = (low - eye) / ways, (high - eye) / ways
    enter = np.minimum(one, other).max(axis=1)
    leave = np.maximum(one, other).min(axis=1)
    return points[(enter > 0) & (enter < leave) & (enter < 1.0)]


def standing(yard: Yard, points: np.ndarray, eye) -> dict[tuple[int, int], tuple[Box, list[Stack]]]:
    """The piles in places where the yard knows of none: their size, and their stacks as high as
    they are. The sizes differ in height or in how they lie, so the lids tell which it is."""
    everything = points
    points = points[(points[:, 2] > LOW) & (points[:, 2] < _highest(yard) + 0.03)]
    found = {}
    for cell in _cells(yard):
        there = yard.at(cell)
        if not there or there.waits:
            if best := _pile(yard, cell, points):
                kind, stacks = best
                found[cell] = kind, _with_hidden(yard.stacks(kind, *cell), stacks, everything, eye)
    return found


def _highest(yard: Yard) -> float:
    cells = itertools.product(yard.kinds, [(0, 0)])
    return max(s.top for kind, cell in cells for s in yard.stacks(kind, *cell))


def _cells(yard: Yard):
    strips = range(-yard.columns, 2 * yard.columns)  # as far as the camera sees them well
    return [(c, r) for c in strips for r in range(yard.rows)]


def _pile(yard: Yard, cell, points: np.ndarray) -> tuple[Box, list[Stack]] | None:
    middle = np.array(yard.middle(*cell))
    half = np.array(yard.pitch) / 2
    near = points[(np.abs(points[:, :2] - middle) < half + 0.02).all(axis=1)]
    if len(near) < pile.ENOUGH:
        return None
    # The highest point over every bit of the floor.
    bits = np.floor((near[:, :2] - middle + half + 0.02) / CELL).astype(int)
    size = np.ceil((2 * half + 0.04) / CELL).astype(int) + 1
    tops = np.zeros(size)
    np.maximum.at(tops, (bits[:, 0], bits[:, 1]), near[:, 2])
    at = np.stack(np.indices(size), axis=-1) * CELL + CELL / 2 - 0.02 - half + middle
    inner = (np.abs(at - middle) < half - BORDER).all(axis=2)
    best, most = None, ALIKE
    for kind, dx, dy in itertools.product(yard.kinds, SHIFTS, SHIFTS):
        stacks, lids = [], np.zeros(size, bool)
        for s in yard.stacks(kind, *cell):
            away = np.abs(near[:, :2] - (s.x + dx, s.y + dy)) < np.array(s.half) - 0.015
            above = near[away.all(axis=1)]
            heights = above[:, 2]
            if len(heights) < pile.ENOUGH:
                continue
            top = np.sort(heights)[-pile.ENOUGH // 2]
            layers = max(1, round(top / kind.height))
            lid = np.abs(heights - layers * kind.height) < FLAT
            if abs(top - layers * kind.height) > 2 * FLAT or lid.sum() < pile.ENOUGH:
                continue
            if (np.ptp(above[lid, :2], axis=0) > np.array(s.half)).all():  # not only a rim of it
                stacks.append(Stack(s.x, s.y, kind, layers))
                lids |= (np.abs(at - (s.x + dx, s.y + dy)) < s.half).all(axis=2)
        if not stacks:
            continue
        seen = tops > 0  # what is beside the lids counts against it, near the edge it may be others
        alike = np.count_nonzero(seen & lids) / np.count_nonzero((seen & inner) | lids)
        alike -= (abs(dx) + abs(dy)) * 0.1  # of two that fit the same, the nearer
        if alike > most:
            best, most = (kind, stacks), alike
    return best


def _with_hidden(order: list[Stack], seen: list[Stack], points: np.ndarray, eye) -> list[Stack]:
    """Also the stacks behind others. A pile grows layer by layer and each in the same order, so
    those that are seen tell how high the hidden ones are, unless it sees through there."""
    layers = {(s.x, s.y): s.layers for s in seen}
    most, result = max(layers.values()), []
    for i, s in enumerate(order):
        n = layers.get((s.x, s.y))
        if n is None:
            later = any(layers.get((o.x, o.y)) == most for o in order[i + 1 :])
            n = most if later else most - 1
            size, h = s.box.size, s.box.height
            places = [pile.Slot(k, s.x, s.y, k * h, size) for k in range(n)]
            n = min([n, *(pile.empty(places, points, eye) if places else ())])
        if n:
            result.append(Stack(s.x, s.y, s.box, n))
    return result
