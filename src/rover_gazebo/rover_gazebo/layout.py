"""Access to the warehouse layout file."""

import math
from dataclasses import dataclass
from pathlib import Path

import yaml

WALL_THICKNESS = 0.2
PLATE = (0.02, 0.40, 0.52)  # thickness, width and height of a sign
ON_WALL = 0.65  # m above the floor: over a pile of four layers of the highest boxes
ON_BLADE = 0.24  # low enough for the lidar, which has to steer the robot round it
ITEM_SIZE = (0.09, 0.09, 0.12)  # the boxes the arm handles, unless one has a `size` of its own
ITEM_INSET = 0.07  # from the front edge of the table to the middle of a box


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


def stations(layout: dict) -> list[Box]:
    """The tables of the arm, which only stand there with arm:=true."""
    return [Box(s["name"], *s["pose"], *s["size"]) for s in layout.get("stations", [])]


def item_size(item: dict) -> tuple[float, float, float]:
    return tuple(item.get("size", ITEM_SIZE))


def item_poses(layout: dict) -> dict[str, tuple[float, float, float, float]]:
    """Where each box starts: x and y of its middle, z of its underside, yaw. That is on a table,
    `offset` along its front edge, or wherever its `pose` is."""
    tables = {s["name"]: s for s in layout.get("stations", [])}
    result = {}
    for item in layout.get("items", []):
        if "pose" in item:
            result[item["name"]] = tuple(item["pose"])
            continue
        (x, y, yaw), size = tables[item["station"]]["pose"], tables[item["station"]]["size"]
        ahead = size[0] / 2 - max(ITEM_INSET, item_size(item)[0] / 2 + 0.01)
        dx, dy = ahead, item["offset"]
        result[item["name"]] = (
            x + dx * math.cos(yaw) - dy * math.sin(yaw),
            y + dx * math.sin(yaw) + dy * math.cos(yaw),
            size[2],
            yaw,
        )
    return result


def all_boxes(layout: dict) -> list[Box]:
    return [
        b for group in ("walls", "racks", "low_obstacles", "props") for b in boxes(layout, group)
    ]


def plate_bottom(sign: dict) -> float:
    return ON_BLADE if sign.get("two_sided") else ON_WALL


def sign_boxes(layout: dict, lidar: bool = False) -> list[Box]:
    """The signs, down to the floor. `lidar`: only what it sees, not the ones high on a wall."""
    return [
        Box(f"sign_{s['id']}", *s["pose"], *PLATE[:2], plate_bottom(s) + PLATE[2])
        for s in layout["signs"]
        if s.get("two_sided") or not lidar
    ]


def before(sign: dict, ahead: float) -> list[tuple[float, float]]:
    """The points so far in front of a sign, one for each of its faces."""
    x, y, yaw = sign["pose"]
    sides = (1, -1) if sign.get("two_sided") else (1,)
    return [(x + s * ahead * math.cos(yaw), y + s * ahead * math.sin(yaw)) for s in sides]
