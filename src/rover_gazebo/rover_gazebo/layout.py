"""Access to the warehouse layout file."""

import math
from dataclasses import dataclass
from pathlib import Path

import yaml

WALL_THICKNESS = 0.2


@dataclass(frozen=True)
class Box:
    """A box standing on the floor, rotated by yaw."""

    name: str
    x: float
    y: float
    yaw: float
    size_x: float
    size_y: float
    size_z: float

    def distance(self, px: float, py: float) -> float:
        """Distance on the floor plane from a point to this box, 0 inside it."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        dx, dy = px - self.x, py - self.y
        u = max(abs(c * dx + s * dy) - self.size_x / 2, 0.0)
        v = max(abs(-s * dx + c * dy) - self.size_y / 2, 0.0)
        return math.hypot(u, v)


def find(name_or_path, share) -> Path:
    """The layout file of a name such as "warehouse_large", or of a path."""
    given = Path(name_or_path)
    path = given if given.suffix == ".yaml" else Path(share) / "config" / f"{given}.yaml"
    if not path.is_file():
        raise ValueError(f"no warehouse layout {str(name_or_path)!r}, looked for {path}")
    return path


def load(path) -> dict:
    return yaml.safe_load(Path(path).read_text())


def boxes(layout: dict, group: str) -> list[Box]:
    """Boxes of one group: "walls", "racks", "low_obstacles" or "props"."""
    result = []
    for item in layout[group]:
        size = item["size"]
        height = size[2] if len(size) > 2 else layout["wall_height"]
        x, y, yaw = item["pose"]
        offset = item.get("offset", 0.0)
        x, y = x + offset * math.cos(yaw), y + offset * math.sin(yaw)
        result.append(Box(item["name"], x, y, yaw, size[0], size[1], height))
    if group == "walls":
        width, depth = layout["size"]
        t, h = WALL_THICKNESS, layout["wall_height"]
        result += [
            Box("wall_north", 0.0, depth / 2 + t / 2, 0.0, width + 2 * t, t, h),
            Box("wall_south", 0.0, -depth / 2 - t / 2, 0.0, width + 2 * t, t, h),
            Box("wall_east", width / 2 + t / 2, 0.0, 0.0, t, depth, h),
            Box("wall_west", -width / 2 - t / 2, 0.0, 0.0, t, depth, h),
        ]
    return result


def all_boxes(layout: dict) -> list[Box]:
    return [
        b for group in ("walls", "racks", "low_obstacles", "props") for b in boxes(layout, group)
    ]
