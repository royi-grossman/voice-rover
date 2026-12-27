"""Geometry and SDF of the film cameras of config/film.yaml."""

import math
from pathlib import Path

import yaml

from rover_gazebo import layout as layout_lib
from rover_gazebo import scenery

WALL_MARGIN = 0.25
LIVE = "chase_view"  # the camera of the live demo, under "live" in film.yaml


def load(path) -> dict:
    return yaml.safe_load(Path(path).read_text())


def names(film: dict, wanted: str = "all") -> tuple[str, ...]:
    """The camera names asked for: "all" or a comma-separated list."""
    if wanted == "all":
        return tuple(film["cameras"])
    result = tuple(n.strip() for n in wanted.split(",") if n.strip())
    unknown = set(result) - set(film["cameras"])
    if unknown:
        raise ValueError(f"unknown film cameras {sorted(unknown)}, have {list(film['cameras'])}")
    return result


def look_at(position, target) -> tuple[float, ...]:
    """Pose (x, y, z, roll, pitch, yaw) of a camera at position looking at target."""
    dx, dy, dz = (t - p for p, t in zip(position, target, strict=True))
    return (*position, 0.0, math.atan2(-dz, math.hypot(dx, dy)), math.atan2(dy, dx))


def settings(name: str, film: dict) -> tuple[dict, dict]:
    """The camera and its image format."""
    if name == LIVE:
        return film["live"][name], film["live"]["image"]
    return film["cameras"][name], film["image"]


def camera_model(name: str, film: dict) -> str:
    camera, image = settings(name, film)
    pose = (
        look_at(camera["position"], camera["look_at"])
        if "position" in camera
        else (-11.5, -5.5, camera["height"], 0.0, 0.5, 0.0)
    )
    hidden = scenery.CEILING | scenery.FRONT_WALL if camera.get("cutaway") else 0
    return f"""
    <model name="film_{name}">
      <static>true</static>
      <pose>{" ".join(str(round(v, 4)) for v in pose)}</pose>
      <link name="link">
        <sensor name="camera" type="camera">
          <topic>film/{name}</topic>
          <update_rate>{image["rate"]}</update_rate>
          <always_on>true</always_on>
          <camera>
            <visibility_mask>{scenery.EVERYTHING & ~hidden}</visibility_mask>
            <horizontal_fov>{camera["fov"]}</horizontal_fov>
            <image>
              <width>{image["width"]}</width><height>{image["height"]}</height>
              <anti_aliasing>{image.get("anti_aliasing", 8)}</anti_aliasing>
            </image>
            <clip><near>0.05</near><far>{camera.get("far", 80)}</far></clip>
          </camera>
        </sensor>
      </link>
    </model>"""


class Chase:
    """A damped camera operator who walks behind the robot and stays out of the furniture."""

    def __init__(self, settings: dict, layout: dict):
        self.settings = settings
        self.half = (layout["size"][0] / 2 - WALL_MARGIN, layout["size"][1] / 2 - WALL_MARGIN)
        self.obstacles = [
            b
            for group in ("racks", "walls", "props")
            for b in layout_lib.boxes(layout, group)
            if b.size_z > settings["height"] - 0.3
        ]
        self.state = None

    def reachable(self, x, y, tx, ty) -> tuple[float, float]:
        """The farthest point towards (tx, ty) from the robot at (x, y) that is in the open."""
        best = (x, y)
        for i in range(1, 21):
            px, py = x + (tx - x) * i / 20, y + (ty - y) * i / 20
            if abs(px) > self.half[0] or abs(py) > self.half[1]:
                break
            if any(b.distance(px, py) < WALL_MARGIN for b in self.obstacles):
                break
            best = (px, py)
        return best

    def update(self, x: float, y: float, yaw: float, dt: float) -> tuple[float, ...]:
        """Camera pose for the robot pose after dt seconds of simulated time."""
        s = self.settings
        if self.state is None:
            self.state = [yaw, None, None]
        heading = self.state[0]
        heading += math.remainder(yaw - heading, math.tau) * (1 - math.exp(-dt / s["heading_lag"]))
        goal = (x - s["distance"] * math.cos(heading), y - s["distance"] * math.sin(heading))
        goal = self.reachable(x, y, *goal)
        if self.state[1] is None:
            px, py = goal
        else:
            k = 1 - math.exp(-dt / s["position_lag"])
            px = self.state[1] + (goal[0] - self.state[1]) * k
            py = self.state[2] + (goal[1] - self.state[2]) * k
        self.state = [heading, px, py]
        # With its back to a wall the operator looks down, or the robot would leave the picture.
        room = min(1.0, math.dist((x, y), (px, py)) / s["distance"])
        ahead = s["ahead"] * room**1.3
        target = (
            x + ahead * math.cos(heading),
            y + ahead * math.sin(heading),
            s["aim_height"],
        )
        return look_at((px, py, s["height"]), target)
