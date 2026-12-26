"""The shortest way through all stops, from the lengths of the paths between them."""

from __future__ import annotations

import itertools
import math
from collections.abc import Sequence

HERE = ""  # where the robot stands
MOST = 7  # stops: 5040 orders


def pairs(stops: Sequence[str]) -> list[tuple[str, str]]:
    """The paths whose length is needed: from here to every stop, and between stops once."""
    return [(HERE, s) for s in stops] + list(itertools.combinations(stops, 2))


def length(order: Sequence[str], lengths: dict[tuple[str, str], float]) -> float:
    """From here through the stops in this order. A path counts the same both ways."""
    total, at = 0.0, HERE
    for stop in order:
        total += lengths.get((at, stop), lengths.get((stop, at), math.inf))
        at = stop
    return total


def best(stops: Sequence[str], lengths: dict[tuple[str, str], float]) -> list[str]:
    """Every order is tried. Of equally short ones the spoken one wins."""
    return list(min(itertools.permutations(stops), key=lambda order: length(order, lengths)))


def spoken(names: Sequence[str]) -> str:
    return names[0] if len(names) == 1 else f"{', '.join(names[:-1])} and {names[-1]}"


def announcement(said: Sequence[str], chosen: Sequence[str], lengths: dict) -> str:
    before, after = length(said, lengths), length(chosen, lengths)
    if before - after < 1.0:
        return f"That is already a good order: {after:.0f} metres."
    return f"I'll go to {spoken(chosen)}: {after:.0f} metres instead of {before:.0f}."
