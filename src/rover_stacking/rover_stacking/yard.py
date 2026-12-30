"""Many piles side by side: where each of them stands, and in which order they are built.

The frame is that of the square on the floor before a wall: x points to the wall, y to the left, the
origin is the middle of the square. Piles of about 0.3 x 0.3 m stand in a straight grid, as far
apart as the boxes in them, so that together they look like one block. First the square is filled,
the row at the wall before the ones in front of it, then one strip after the other beside it.

This module knows no robot. Whether a stack can be built is for a Builder to say.
"""

from __future__ import annotations

import itertools
import math
from collections.abc import Sequence
from dataclasses import dataclass, field, replace
from typing import Protocol

import numpy as np

from rover_stacking.pile import GAP, TINY, Box, Slot

SQUARE = 1.0  # m, the painted one
PILE = 0.286  # m, the side a pile should have: three of the small boxes
CELL = 0.05  # m, of the grid in which ways are looked for
WAY = 0.5  # m on either side of the middle of a way: what Nav2 keeps free around the robot
FRONT = -1.0  # m: from about there the robot comes to the square
NOOK = 0.1  # m2 that may be cut off: a corner nobody passes through


@dataclass(frozen=True)
class Stack:
    """Boxes of one size on top of each other: the middle of their footprint and how many."""

    x: float
    y: float
    box: Box
    layers: int

    @property
    def top(self) -> float:
        return self.layers * self.box.height

    @property
    def half(self) -> tuple[float, float]:
        return self.box.length / 2, self.box.width / 2


class Builder(Protocol):
    def __call__(
        self, stack: Stack, own: Sequence[Stack], standing: Sequence[Stack], floor: Floor
    ) -> bool:
        """Whether every box of the stack can be brought to its place, `own` being the stacks of the
        same pile, which grow with it, and `standing` what is finished."""


@dataclass
class Pile:
    column: int  # to the left of the middle one
    row: int  # towards the wall
    stacks: list[Stack]
    left_out: list[Stack]  # places the builder does not get to


@dataclass
class Yard:
    slots: list[Slot]  # in the order in which they are filled
    piles: list[Pile]
    missing: int  # boxes without a place

    @property
    def left_out(self) -> list[Stack]:
        return [s for p in self.piles for s in p.left_out]


@dataclass
class Floor:
    """The floor around the square. `things`: points on whatever stands there, N x 2. `keep`: places
    where the robot has to be able to stand, for example before other signs."""

    things: np.ndarray
    keep: Sequence[tuple[float, float]] = ()
    low: tuple[float, float] = (-4.0, -4.0)
    high: tuple[float, float] = (0.55, 4.0)
    free: np.ndarray = field(init=False)  # cells the middle of a robot may be in

    def __post_init__(self) -> None:
        self.things = np.asarray(self.things, float).reshape(-1, 2)
        n = [round((b - a) / CELL) for a, b in zip(self.low, self.high, strict=True)]
        self._x = self.low[0] + (np.arange(n[0]) + 0.5) * CELL
        self._y = self.low[1] + (np.arange(n[1]) + 0.5) * CELL
        near = np.zeros(n, bool)
        cells = np.unique(np.floor((self.things - self.low) / CELL).astype(int), axis=0)
        r = math.ceil(WAY / CELL)
        steps = np.array([d for d in np.ndindex(2 * r + 1, 2 * r + 1)]) - r
        steps = steps[np.hypot(*steps.T) * CELL < WAY]
        for i, j in cells:
            at = steps + (i, j)
            at = at[((at >= 0) & (at < n)).all(axis=1)]
            near[at[:, 0], at[:, 1]] = True
        # What is connected with the floor in front of the square, not what is behind a wall.
        free, best = ~near, None
        cells = np.argwhere(free)
        if len(cells):
            away = np.hypot(self._x[cells[:, 0]] - FRONT, self._y[cells[:, 1]])
            best = tuple(cells[np.argmin(away)])
        self.free = _connected(free, best)

    def without(self, stacks: Sequence[Stack]) -> Floor | None:
        """The same with these on it. None if they would cut off a part of the floor."""
        near = np.zeros_like(self.free)
        for s in stacks:
            dx = np.maximum(np.abs(self._x - s.x) - s.half[0], 0)[:, None]
            dy = np.maximum(np.abs(self._y - s.y) - s.half[1], 0)[None, :]
            near |= np.hypot(dx, dy) < WAY
        left = self.free & ~near
        result = replace(self, things=np.empty((0, 2)))
        result.things = self.things
        result.free = _largest(left)
        cut_off = np.count_nonzero(left) - np.count_nonzero(result.free)
        lost = any(self.passable(*k) and not result.passable(*k) for k in self.keep)
        return None if lost or cut_off * CELL**2 > NOOK else result

    def passable(self, x, y) -> np.ndarray:
        """Whether the middle of the robot may be there, and gets there."""
        i = np.floor((np.asarray(x) - self.low[0]) / CELL).astype(int)
        j = np.floor((np.asarray(y) - self.low[1]) / CELL).astype(int)
        inside = (i >= 0) & (j >= 0) & (i < self.free.shape[0]) & (j < self.free.shape[1])
        return inside & self.free[np.where(inside, i, 0), np.where(inside, j, 0)]


def _connected(free: np.ndarray, start: tuple[int, int] | None) -> np.ndarray:
    """The part of it that hangs together with a cell."""
    width = free.shape[1] + 2
    left = np.pad(free, 1).ravel()
    part = np.zeros_like(left)
    if start is not None:
        edge = np.array([(start[0] + 1) * width + start[1] + 1])
        while edge.size:
            part[edge], left[edge] = True, False
            around = np.concatenate([edge + d for d in (1, -1, width, -width)])
            edge = np.unique(around[left[around]])
    return part.reshape(free.shape[0] + 2, width)[1:-1, 1:-1]


def _largest(free: np.ndarray) -> np.ndarray:
    left, best = free.copy(), np.zeros_like(free)
    while np.count_nonzero(left) > np.count_nonzero(best):
        part = _connected(left, np.unravel_index(np.argmax(left), left.shape))
        left &= ~part
        if np.count_nonzero(part) > np.count_nonzero(best):
            best = part
    return best


def plan(boxes: Sequence[Box], high: float, floor: Floor, builder: Builder) -> Yard:
    """Slots for as many of the boxes as there is room for. One size for each pile. Of several
    sizes a row gets one pile each, as long as there are any: they grow side by side then."""
    kinds = sorted(set(boxes), key=lambda b: (-b.weight, b.size))
    if not kinds:
        return Yard([], [], 0)
    counts = {
        k: [_across(k.length), _across(k.width), int((high + TINY) / k.height)] for k in kinds
    }
    waiting = {k: [i for i, b in enumerate(boxes) if b == k] for k in kinds}
    pitch = [
        max(n[d] * (k.size[d] + GAP) for k, n in counts.items()) for d in (0, 1)
    ]  # fmt: skip
    rows, columns = (max(1, int((SQUARE + GAP) / p)) for p in pitch)

    def pile(kind: Box, column: int, row: int) -> list[Stack]:
        """The furthest stacks first."""
        nx, ny, layers = counts[kind]
        x, y = (row - (rows - 1) / 2) * pitch[0], (column - (columns - 1) / 2) * pitch[1]
        return [
            Stack(
                x + ((nx - 1) / 2 - i) * (kind.length + GAP),
                y + ((ny - 1) / 2 - j) * (kind.width + GAP),
                kind,
                layers,
            )
            for i in range(nx)
            for j in range(ny)
        ]

    done: list[Pile] = []
    standing: list[Stack] = []
    # The first box is to stand in the middle of the square, also if it remains the only one.
    middle = pile(kinds[0], (columns - 1) // 2, (rows - 1) // 2)
    first = min(middle, key=lambda s: math.hypot(s.x, s.y))
    single = [replace(first, layers=1)]

    def build(kind: Box, column: int, row: int, standing, floor: Floor):
        """The pile there and the floor that is left, None if there is no place for it. In the
        square stacks near a wall may be left out, beside it there are only whole piles."""
        stacks = pile(kind, column, row)
        there = [s for s in stacks if not _touches(s, floor.things)]
        left = floor.without(there) if there else None
        if left is None:
            return None
        rest = single if not any(_same(s, single[0]) for s in [*standing, *stacks]) else []
        ok = [s for s in there if builder(s, there, [*standing, *rest], left)]
        ok = _without_holes(stacks, ok)
        if not ok or (not 0 <= column < columns and len(ok) < len(stacks)):
            return None
        return Pile(column, row, ok, [s for s in stacks if s not in ok]), left

    def sequence(cells, standing, floor: Floor, wanted: list[Box]):
        """All piles of these cells in this order."""
        piles, standing = [], list(standing)
        for (column, row), kind in zip(cells, wanted, strict=False):
            if found := build(kind, column, row, standing, floor):
                one, floor = found
                piles.append(one)
                standing += one.stacks
        return piles, standing, floor

    def kinds_for(count: int) -> list[Box]:
        """For the next so many piles, one kind after the other."""
        left = {k: len(waiting[k]) for k in kinds}
        for p in done:
            left[p.stacks[0].box] -= sum(s.layers for s in p.stacks)
        result: list[Box] = []
        while len(result) < count and any(n > 0 for n in left.values()):
            kind = min((k for k in kinds if left[k] > 0), key=result.count)
            left[kind] -= math.prod(counts[kind])
            result.append(kind)
        return result

    # The square, the row at the wall first. Within a row the order that
    # leaves out least.
    for row in reversed(range(rows)):
        best, wanted = None, kinds_for(columns)
        near_middle = sorted(range(columns), key=lambda c: (abs(c - (columns - 1) / 2), c))
        for order in itertools.permutations(near_middle):
            cells = [(c, row) for c in order]
            found = sequence(cells, standing, floor, wanted)
            places = sum(len(p.stacks) * p.stacks[0].layers for p in found[0])
            if best is None or places > best[0]:
                best = places, found
            if places == sum(math.prod(counts[k]) for k in wanted):
                break
        piles, standing, floor = best[1]
        done += piles
    # Strips beside it, left and right in turns, each side until there is no room for a whole one.
    beside = [(columns, 1), (-1, -1)]
    while beside and (wanted := kinds_for(rows)):
        column, side = beside.pop(0)
        end = (column - (columns - 1) / 2) * pitch[1] * side + pitch[1] / 2 + GAP
        aside = side * floor.things[:, 1]
        level = np.abs(floor.things[:, 0]) < rows * pitch[0] / 2
        if (level & (aside > 0) & (aside < end)).any():
            continue  # something stands there, and behind it is another place
        cells = [(column, row) for row in reversed(range(rows))]
        piles, new_standing, new_floor = sequence(cells, standing, floor, wanted)
        if len(piles) == len(wanted):
            standing, floor = new_standing, new_floor
            done += piles
            beside.append((column + side, side))
    return _number(done, single[0], waiting)


def _without_holes(pile: list[Stack], ok: list[Stack]) -> list[Stack]:
    """Where a stack is left out, so are the ones behind it, towards the wall or the side."""

    def behind(a: Stack, b: Stack) -> bool:
        side = math.copysign(1, a.y)
        return a.x > b.x - TINY and side * a.y > side * b.y - TINY

    out = [s for s in pile if s not in ok]
    return [s for s in ok if not any(behind(s, o) for o in out)]


def _across(side: float) -> int:
    return max(1, round((PILE + GAP) / (side + GAP)))


def _same(a: Stack, b: Stack) -> bool:
    return math.hypot(a.x - b.x, a.y - b.y) < TINY


def _touches(stack: Stack, things: np.ndarray) -> bool:
    away = np.abs(things - (stack.x, stack.y)) - stack.half
    return bool((away < 2 * GAP).all(axis=1).any())


def _number(piles: list[Pile], first: Stack, waiting: dict[Box, list[int]]) -> Yard:
    """The slots of the piles, layer by layer, the first box before all others."""
    slots = []
    waiting = {k: list(v) for k, v in waiting.items()}
    order = [
        (s, layer)
        for p in piles
        for layer in range(p.stacks[0].layers)
        for s in p.stacks
    ]  # fmt: skip
    order.sort(key=lambda o: not (o[1] == 0 and _same(o[0], first)))  # stable: only that one moves
    for stack, layer in order:
        if left := waiting[stack.box]:
            z = layer * stack.box.height
            slots.append(Slot(left.pop(0), stack.x, stack.y, z, stack.box.size))
    return Yard(slots, piles, sum(map(len, waiting.values())))
