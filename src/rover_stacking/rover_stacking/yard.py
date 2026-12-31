"""Many piles side by side: where each of them stands, and in which order they are built.

The frame is that of the square on the floor before a wall: x points to the wall, y to the left, the
origin is the middle of the square. Piles of about 0.3 x 0.3 m stand in a straight grid, as far
apart as the boxes in them, so that together they look like one block. First the square is filled,
the row at the wall before the ones in front of it, then one strip after the other beside it.

What already stands decides. The grid follows from the sizes that are known at all, not from the
boxes that come, and every pile is planned around the ones that stand. So it makes no difference
whether one box is asked for or a thousand, nor whether the robot was switched off in between.

This module knows no robot. Whether a stack can be built is for a Builder to say.
"""

from __future__ import annotations

import itertools
import math
from collections.abc import Callable, Iterator, Sequence, Set
from dataclasses import dataclass, field, replace
from typing import Protocol

import numpy as np

from rover_stacking.pile import GAP, TINY, Box, Slot, next_free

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
    column: int  # to the left of the rightmost one in the square
    row: int  # towards the wall
    box: Box
    stacks: list[Stack]  # in the order in which each layer is laid
    left_out: list[Stack]  # places the builder does not get to
    slots: list[int]  # their numbers, in the order in which they are filled
    waits: bool = False  # it has only the first box of all, in the middle, and its turn comes later

    @property
    def cell(self) -> tuple[int, int]:
        return self.column, self.row


class Refused(Exception):
    """There is no place for a box."""


class Blocking(Refused):
    """There would be, but a pile there would close the way to one that is not finished."""


class Unseen(Refused):
    """The next place may be free, but it is hidden from where the camera is. `number`: its slot."""

    def __init__(self, number: int):
        super().__init__("I can't see whether there is room")
        self.number = number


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


# For the slots of one pile: which are taken, which are seen to be empty, None if that is known of
# all others, and which can carry something. By their places in the list.
Judge = Callable[[Sequence[Slot]], tuple[set[int], set[int] | None, set[int]]]


class Yard:
    """The piles of one area. `kinds`: all sizes there can be, the heaviest first."""

    def __init__(self, kinds: Sequence[Box], high: float, builder: Builder):
        self.kinds = list(dict.fromkeys(kinds))
        self.builder = builder
        self.piles: list[Pile] = []
        self.slots: list[Slot] = []  # of all these piles. Their numbers never change.
        self._answers: dict = {}  # for each pile, what was asked about its reach, and the answer
        self._counts = {
            k: (_across(k.length), _across(k.width), int((high + TINY) / k.height))
            for k in self.kinds
        }
        self.pitch = [
            max(n[d] * (k.size[d] + GAP) for k, n in self._counts.items()) for d in (0, 1)
        ]
        self.rows, self.columns = (max(1, int((SQUARE + GAP) / p)) for p in self.pitch)

    # -- the grid ---------------------------------------------------------------------------------

    def middle(self, column: int, row: int) -> tuple[float, float]:
        """Of the pile in that place."""
        return (
            (row - (self.rows - 1) / 2) * self.pitch[0],
            (column - (self.columns - 1) / 2) * self.pitch[1],
        )

    def stacks(self, kind: Box, column: int, row: int) -> list[Stack]:
        """The furthest first."""
        nx, ny, layers = self._counts[kind]
        x, y = self.middle(column, row)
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

    def at(self, cell: tuple[int, int]) -> Pile | None:
        return next((p for p in self.piles if p.cell == cell), None)

    def _in_square(self, cell: tuple[int, int]) -> bool:
        return 0 <= cell[0] < self.columns and 0 <= cell[1] < self.rows

    # -- what stands there ------------------------------------------------------------------------

    def restore(
        self, standing: dict[tuple[int, int], tuple[Box, Sequence[Stack]]], floor: Floor
    ) -> None:
        """Takes in what stands there already, perhaps the robot's own work before it was switched
        off: for each cell the size and the stacks, `layers` high, with a box in them. What it knows
        of already stays as it is. A place that is empty beside a second layer was left out, and
        stays so."""
        begun = []
        for cell, (kind, taken) in standing.items():
            if (known := self.at(cell)) and not (known.waits and known.box == kind):
                continue
            first = self._nearest(kind, self._centre)
            stacks = [(s.x, s.y, s.layers) for s in taken]
            if cell == self._centre and stacks == [(first.x, first.y, 1)]:
                if not known:
                    self._add(kind, cell, [first], waits=True)
            else:
                begun.append((cell, kind, taken))
        beside = {cell: self.stacks(kind, *cell) for cell, kind, _ in begun}
        for cell, kind, taken in begun:
            there = {(s.x, s.y) for s in taken}
            if max(s.layers for s in taken) > 1:
                ok = []
            else:
                others = [s for c, stacks in beside.items() if c != cell for s in stacks]
                others += [s for p in self.piles if p.cell not in beside for s in _whole(p)]
                left = floor.without([*others, *beside[cell]]) or floor
                ok = self._reached(kind, cell, others, left)
            self._add(kind, cell, [s for s in beside[cell] if s in ok or (s.x, s.y) in there])

    @property
    def _centre(self) -> tuple[int, int]:
        return (self.columns - 1) // 2, (self.rows - 1) // 2

    def _add(self, kind: Box, cell: tuple[int, int], stacks: list[Stack], waits=False) -> Pile:
        """Puts a pile there. If it is the one that has waited, its first box keeps its number."""
        pile = self.at(cell)
        first = (
            {(s.x, s.y): i for s, i in zip(pile.stacks, pile.slots, strict=True)} if pile else {}
        )
        numbers = []
        for layer, s in itertools.product(range(1 if waits else self._counts[kind][2]), stacks):
            number = first.get((s.x, s.y)) if layer == 0 else None
            if number is None:
                number = len(self.slots)
                self.slots.append(Slot(number, s.x, s.y, layer * kind.height, kind.size))
            numbers.append(number)
        out = [] if waits else [s for s in self.stacks(kind, *cell) if s not in stacks]
        new = Pile(*cell, kind, stacks, out, numbers, waits)
        self.piles = [new if p is pile else p for p in self.piles] if pile else [*self.piles, new]
        return new

    def _others(self, but: tuple[int, int]) -> list[Stack]:
        """What stands beside a place, or will before long."""
        return [s for p in self.piles if p.cell != but for s in _whole(p)]

    def around(self, number: int) -> tuple[Pile, Stack, list[Stack]]:
        """The pile and the stack a slot belongs to, and all stacks of the other piles."""
        pile = next(p for p in self.piles if number in p.slots)
        stack = pile.stacks[pile.slots.index(number) % len(pile.stacks)]
        return pile, stack, self._others(pile.cell)

    def _nearest(self, kind: Box, cell: tuple[int, int]) -> Stack:
        return min(self.stacks(kind, *cell), key=lambda s: round(math.hypot(s.x, s.y), 6))

    # -- the next box -----------------------------------------------------------------------------

    def next(self, kind: Box, judge: Judge, floor: Floor, near: bool = False) -> int:
        """The number of the slot for a box of that kind. Raises Refused. `near`: it will not be
        seen better, so what is hidden is passed over if there is another place in the pile."""
        if not any(self._judged(p, judge)[0] for p in self.piles):  # nothing stands there
            waits = [p for p in self.piles if p.waits and p.box == kind]
            self.piles = waits if len(self.piles) == 1 else []
        elif len(self.piles) > 1:  # the first box may have been taken away
            self.piles = [p for p in self.piles if not p.waits or self._judged(p, judge)[0]]
        if not self.piles:
            first = self._nearest(kind, self._centre)
            if self.builder(first, [first], [], floor.without([first]) or floor):
                self._add(kind, self._centre, [first], waits=True)
        lost = {p.cell: self._lost(p, judge, floor) for p in self.piles if not p.waits}
        for pile in self.piles:
            out = lost.get(pile.cell, set())
            if pile.box == kind and (n := self._free(pile, judge, near, out)) is not None:
                if self.slots[n].z > 0:
                    self._leave_out(pile, out, judge)
                return n
        blocking = False
        for cell, usual in self._places(kind, floor):
            behind = cell[0], cell[1] + 1
            if not self._in_square(cell) and behind[1] < self.rows and not self.at(behind):
                continue  # nothing goes in front of an empty place in a strip
            found = self._built(kind, cell, self._others(cell), floor)
            if not found:
                continue
            if self._blocks(kind, cell, judge, floor, lost, all_of=not usual):
                blocking = True
                continue
            pile = self._add(kind, cell, found[0])
            if (number := self._free(pile, judge, near)) is not None:
                return number
            lost[cell] = self._lost(pile, judge, floor)  # one stands there that it did not know
        if blocking:
            raise Blocking("a box of this size would be in the way of a pile that isn't finished")
        if any(p.left_out for p in self.piles) or any(lost.values()):
            raise Refused("the area is full, as far as my arm gets there")
        raise Refused("the area is full")

    def _judged(self, pile: Pile, judge: Judge):
        return judge([self.slots[n] for n in pile.slots])

    def _open(self, pile: Pile, judge: Judge) -> set[int]:
        """The stacks of a pile that are not finished, by their places in the list."""
        full, count = self._judged(pile, judge)[0], len(pile.stacks)
        return {i % count for i in range(len(pile.slots)) if i not in full}

    def _lost(self, pile: Pile, judge: Judge, floor: Floor) -> set[int]:
        """The open stacks of a pile that nothing can be put on any more. Out of reach: somebody
        else has begun it, the map has moved since, or somebody stands there. Or left behind while
        they were: the arm does not go down beside boxes of its own pile that are two layers up."""
        full, empty, _ = self._judged(pile, judge)
        count, lost = len(pile.stacks), set()
        if len(full) == len(pile.slots):
            return lost
        heights = [sum(i in full for i in range(n, len(pile.slots), count)) for n in range(count)]
        unreached = self._unreached(pile, floor)
        for i in self._open(pile, judge):
            seen = empty is None or i + heights[i] * count in empty
            deep = seen and heights[i] < max(heights) - 1
            if deep or i in unreached:
                lost.add(i)
        return lost

    def _unreached(self, pile: Pile, floor: Floor) -> set[int]:
        """Its stacks that are out of reach. Asked for every box, it changes only with the piles or
        with the floor."""
        others = self._others(pile.cell)
        asked = floor, self.builder, [*pile.stacks], others
        before, found = self._answers.get(pile.cell, (None, set()))
        if before is None or before[0] is not floor or before[1:] != asked[1:]:
            left = floor.without([*others, *pile.stacks]) or floor
            reached = [self.builder(s, pile.stacks, others, left) for s in pile.stacks]
            found = {i for i, ok in enumerate(reached) if not ok}
            self._answers[pile.cell] = asked, found
        return found

    def _leave_out(self, pile: Pile, lost: set[int], judge: Judge) -> None:
        """For good, now that the second layer begins, those of them without a box. After a restart
        it would be the same."""
        full, count = self._judged(pile, judge)[0], len(pile.stacks)
        out = {i for i in lost if i not in full}
        pile.left_out += [pile.stacks[i] for i in sorted(out)]
        pile.slots = [n for i, n in enumerate(pile.slots) if i % count not in out]
        pile.stacks = [s for i, s in enumerate(pile.stacks) if i not in out]

    def _free(self, pile: Pile, judge: Judge, near: bool, lost: Set[int] = frozenset()):
        """The number of its next slot, None if there is none. Nothing goes on the `lost` stacks."""
        slots = [self.slots[n] for n in pile.slots]
        full, empty, stable = judge(slots)
        full = full | {i for i in range(len(slots)) if i % len(pile.stacks) in lost}
        first = next_free(slots, full, pile.box, None, stable)
        seen = next_free(slots, full, pile.box, empty, stable)
        if first is not None and (seen is None or (seen != first and not near)):
            raise Unseen(pile.slots[first])
        return None if seen is None else pile.slots[seen]

    def _reached(self, kind: Box, cell, others: list[Stack], floor: Floor) -> list[Stack]:
        """The stacks of a pile there that can be built. In the square some near a wall may be left
        out, beside it there are only whole piles."""
        stacks = self.stacks(kind, *cell)
        there = [s for s in stacks if not _touches(s, floor.things)]
        ok = _without_holes(stacks, [s for s in there if self.builder(s, there, others, floor)])
        return ok if self._in_square(cell) or len(ok) == len(stacks) else []

    def _built(self, kind: Box, cell, others: list[Stack], floor: Floor):
        """The stacks of a new pile there and the floor that is left, None if it can not be."""
        there = [s for s in self.stacks(kind, *cell) if not _touches(s, floor.things)]
        left = floor.without([*others, *there]) if there else None
        ok = self._reached(kind, cell, others, left) if left else []
        return (ok, left) if ok else None

    def _blocks(
        self, kind: Box, cell, judge: Judge, floor: Floor, lost: dict, all_of: bool
    ) -> bool:
        """Whether a pile there would take a stack out of reach that is not finished. The `lost`
        ones of every pile are so anyway. `all_of`: also one in a part of the square where nothing
        has been begun."""
        mine = [s for s in self.stacks(kind, *cell) if not _touches(s, floor.things)]
        for pile in self.piles:
            if pile.cell == cell or pile.waits:
                continue
            open_ones = self._open(pile, judge) - lost[pile.cell]
            if not open_ones:
                continue
            others = [*self._others(pile.cell), *mine]
            left = floor.without([*others, *pile.stacks]) or floor
            if not all(self.builder(pile.stacks[i], pile.stacks, others, left) for i in open_ones):
                return True
        if all_of:
            for free in itertools.product(range(self.columns), range(self.rows)):
                there = self.at(free)
                if free == cell or (there and not there.waits):
                    continue
                others, box = self._others(free), there.box if there else kind
                before = self._built(box, free, others, floor)
                after = before and self._built(box, free, [*others, *mine], floor)
                if before and (not after or len(after[0]) < len(before[0])):
                    return True
        return False

    def _places(self, kind: Box, floor: Floor) -> Iterator[tuple[tuple[int, int], bool]]:
        """Where a pile may go, the best place first, and whether that is the usual order."""
        usual = True
        # The square, the row at the wall first. Within a row the order that leaves out least.
        for row in reversed(range(self.rows)):
            free = [(c, row) for c in range(self.columns)]
            free = [c for c in free if not (p := self.at(c)) or (p.waits and p.box == kind)]
            free.sort(key=lambda c: (abs(c[0] - (self.columns - 1) / 2), c[0]))
            order = self._best_order(kind, free, floor)
            yield from ((cell, usual) for cell in order)
            usual = usual and not order
        # Strips beside it, left and right in turns, each side until there is no room for one.
        sides = []
        for side, column in ((1, self.columns), (-1, -1)):
            while all(self.at((column, row)) for row in range(self.rows)):
                column += side
            sides.append((abs(column - (self.columns - 1) / 2), -side, column, side))
        for *_, column, side in sorted(sides):
            if self._room_beside(kind, column, side, floor):
                for row in reversed(range(self.rows)):
                    if not self.at((column, row)):
                        yield (column, row), usual

    def _best_order(self, kind: Box, free: list, floor: Floor) -> list[tuple[int, int]]:
        """The cells in the order in which the piles there get most places."""
        best, most = [], 0
        for order in itertools.permutations(free):
            added: list[Stack] = []
            places, good, possible = 0, [], 0
            for cell in order:
                possible += len(self.stacks(kind, *cell))
                if found := self._built(kind, cell, [*self._others(cell), *added], floor):
                    added += found[0]
                    places += len(found[0])
                    good.append(cell)
            if places > most:
                best, most = good, places
            if places == possible:
                break
        return best

    def _room_beside(self, kind: Box, column: int, side: int, floor: Floor) -> bool:
        """Whether a whole strip fits there."""
        cells = [(column, row) for row in reversed(range(self.rows))]
        end = side * self.middle(column, 0)[1] + self.pitch[1] / 2 + GAP
        aside = side * floor.things[:, 1]
        level = np.abs(floor.things[:, 0]) < self.rows * self.pitch[0] / 2
        if (level & (aside > 0) & (aside < end)).any():
            return False  # something stands there, and behind it is another place
        if any(self.at(cell) for cell in cells):
            return True  # it has begun
        added: list[Stack] = []
        for cell in cells:
            if not (found := self._built(kind, cell, [*self._others(cell), *added], floor)):
                return False
            added += found[0]
        return True


@dataclass
class Plan:
    slots: list[Slot]  # in the order in which they are filled
    yard: Yard
    missing: int  # boxes without a place

    @property
    def piles(self) -> list[Pile]:
        return self.yard.piles

    @property
    def left_out(self) -> list[Stack]:
        return [s for p in self.piles for s in p.left_out]


def plan(boxes: Sequence[Box], yard: Yard, floor: Floor, full: Sequence[int] = ()) -> Plan:
    """A slot for every box, one after the other as they come, as far as there is room. `full`: the
    slots that are taken already."""
    taken, slots = set(full), []

    def judge(of_pile):
        there = {i for i, s in enumerate(of_pile) if s.box in taken}
        return there, None, there

    no_room = set()
    for number, box in enumerate(boxes):
        if box in no_room:
            continue
        try:
            place = yard.next(box, judge, floor)
        except Blocking:
            continue
        except Refused:
            no_room.add(box)
            continue
        taken.add(place)
        slots.append(replace(yard.slots[place], box=number))
    return Plan(slots, yard, len(boxes) - len(slots))


def _whole(pile: Pile) -> list[Stack]:
    """Its stacks as high as they will be. While it waits, only the one box."""
    return [replace(s, layers=1) for s in pile.stacks] if pile.waits else pile.stacks


def _without_holes(pile: list[Stack], ok: list[Stack]) -> list[Stack]:
    """Where a stack is left out, so are the ones behind it, towards the wall or the side."""

    def behind(a: Stack, b: Stack) -> bool:
        side = math.copysign(1, a.y)
        return a.x > b.x - TINY and side * a.y > side * b.y - TINY

    out = [s for s in pile if s not in ok]
    return [s for s in ok if not any(behind(s, o) for o in out)]


def _across(side: float) -> int:
    return max(1, round((PILE + GAP) / (side + GAP)))


def _touches(stack: Stack, things: np.ndarray) -> bool:
    away = np.abs(things - (stack.x, stack.y)) - stack.half
    return bool((away < 2 * GAP).all(axis=1).any())
