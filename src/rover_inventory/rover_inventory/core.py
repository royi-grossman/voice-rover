"""Where the labelled stock stands, from repeated sightings. No ROS in here."""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass


def locate(
    corners: Sequence[tuple[float, float]], size: float, fx: float, fy: float, cx: float, cy: float
) -> tuple[float, float, float]:
    """A label's centre in the camera's optical frame (x right, y down, z ahead).

    The distance follows from the height of the two upright edges: the camera is level, so these
    are at one depth each. Level edges would mislead: off to the side of a wide lens, a label seen
    at an angle looks wider than one seen head on.
    """
    edges = zip(corners, [*corners[1:], corners[0]], strict=True)
    heights = sorted(abs(a[1] - b[1]) for a, b in edges)
    height = (heights[-1] + heights[-2]) / 2
    if height <= 0:
        return 0.0, 0.0, 0.0
    u = sum(c[0] for c in corners) / len(corners)
    v = sum(c[1] for c in corners) / len(corners)
    depth = fy * size / height
    return (u - cx) / fx * depth, (v - cy) / fy * depth, depth


@dataclass
class Item:
    name: str
    x: float = 0.0
    y: float = 0.0
    sightings: int = 0
    weight: float = 0.0
    seen: float = 0.0  # seconds since 1970, of the last sighting


class Stock:
    def __init__(self, names: dict[int, str], min_sightings: int = 3) -> None:
        self._items = {tag: Item(name) for tag, name in names.items()}
        self._min = min_sightings

    def see(self, tag: int, x: float, y: float, distance: float, when: float) -> bool:
        """Returns whether the list changed enough to be published again."""
        item = self._items.get(tag)
        if item is None or not all(map(math.isfinite, (x, y, distance))) or distance <= 0:
            return False
        # Somebody has moved it: forget where it was.
        if item.sightings and math.dist((item.x, item.y), (x, y)) > 1.0:
            item.sightings, item.weight = 0, 0.0
        weight = 1.0 / distance**2
        total = item.weight + weight
        item.x += (x - item.x) * weight / total
        item.y += (y - item.y) * weight / total
        item.weight = min(total, 20.0)
        item.sightings += 1
        item.seen = when
        return item.sightings == self._min or item.sightings % 20 == 0

    def listed(self) -> list[Item]:
        return sorted(
            (i for i in self._items.values() if i.sightings >= self._min), key=lambda i: i.name
        )


def nearest(x: float, y: float, places: Sequence[tuple[str, float, float]]) -> str:
    """'2 metres from area B', or '' when no place is known."""
    if not places:
        return ""
    distance, name = min((math.dist((x, y), (px, py)), name) for name, px, py in places)
    metres = round(distance)
    if metres < 1:
        return f"at {name}"
    return f"{metres} metre{'s' if metres > 1 else ''} from {name}"
