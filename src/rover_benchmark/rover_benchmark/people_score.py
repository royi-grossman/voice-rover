"""How well people are recognised and tracked, compared with where they really are. No ROS.

Boxes are judged in the image, tracks on the floor. A person who is partly hidden, or cut off by
the edge of the image, may be missed and may be found: neither counts.
"""

import math
from dataclasses import dataclass, field

import numpy as np

BODY_RADIUS = 0.3  # m, a stride included
BODY_HEIGHT = 1.8
MIN_OVERLAP = 0.3  # intersection over union of a box that shows a person
# m: what is lower hides at most the legs from a camera at 1.13 m, never the upper half.
BLOCKING_HEIGHT = 0.9
SAME_PERSON = 1.0  # m between a track and the person it stands for
SHORT_ABSENCE = 2.5  # s out of sight after which the person should still have the same id
BINS = (0, 2, 3, 4, 5, 6, 8, 10, 14)  # m from the camera


@dataclass(frozen=True)
class Camera:
    """Pinhole camera at `position` in the world, `rotation` from optical to world axes."""

    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int
    rotation: np.ndarray
    position: np.ndarray


@dataclass(frozen=True)
class Truth:
    name: str
    x: float
    y: float
    vx: float = 0.0
    vy: float = 0.0


def true_box(camera: Camera, x: float, y: float) -> tuple[float, float, float, float] | None:
    """The box a person at (x, y) should have in the image, None if it is not wholly in view."""
    angles = np.linspace(0, math.tau, 12, endpoint=False)
    ring = np.column_stack([x + BODY_RADIUS * np.cos(angles), y + BODY_RADIUS * np.sin(angles)])
    points = np.vstack([np.column_stack([ring, np.full(12, z)]) for z in (0.0, BODY_HEIGHT)])
    right, down, ahead = ((points - camera.position) @ camera.rotation).T
    if ahead.min() < 0.1:
        return None
    u = camera.fx * right / ahead + camera.cx
    v = camera.fy * down / ahead + camera.cy
    if u.min() < 0 or u.max() > camera.width:
        return None
    # Close up, head and feet leave the image; the person is still well visible.
    return u.min(), max(v.min(), 0.0), u.max(), min(v.max(), camera.height)


def overlap(a, b) -> float:
    width = min(a[2], b[2]) - max(a[0], b[0])
    height = min(a[3], b[3]) - max(a[1], b[1])
    if width <= 0 or height <= 0:
        return 0.0
    common = width * height
    return common / ((a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - common)


def blocked(start, end, box) -> bool:
    """Whether a layout box lies across the straight line from start to end."""
    c, s = math.cos(box.yaw), math.sin(box.yaw)
    low, high = 0.0, 1.0
    a, b = np.subtract(start, (box.x, box.y)), np.subtract(end, (box.x, box.y))
    for axis, half in (((c, s), box.size_x / 2), ((-s, c), box.size_y / 2)):
        p, q = float(np.dot(a, axis)), float(np.dot(b, axis))
        if abs(q - p) < 1e-9:
            if abs(p) > half:
                return False
            continue
        t = sorted(((-half - p) / (q - p), (half - p) / (q - p)))
        low, high = max(low, t[0]), min(high, t[1])
    return low < high


def visible(eye, person: Truth, boxes, others) -> bool:
    """Whether the whole width of the person can be seen from `eye`."""
    dx, dy = person.x - eye[0], person.y - eye[1]
    distance = math.hypot(dx, dy)
    side = (-dy / distance * BODY_RADIUS, dx / distance * BODY_RADIUS)
    for k in (-1.0, 0.0, 1.0):
        end = (person.x + k * side[0], person.y + k * side[1])
        if any(b.size_z > BLOCKING_HEIGHT and blocked(eye, end, b) for b in boxes):
            return False
    for other in others:
        ox, oy = other.x - eye[0], other.y - eye[1]
        along = (ox * dx + oy * dy) / distance
        across = abs(ox * dy - oy * dx) / distance
        # The other one's shadow widens with the distance.
        if 0 < along < distance and across < BODY_RADIUS * (1 + along / distance):
            return False
    return True


def match(scores: np.ndarray, least: float) -> list[tuple[int, int]]:
    """Pairs of rows and columns, best score first."""
    pairs, scores = [], scores.astype(float).copy()
    while scores.size and scores.max() >= least:
        row, column = np.unravel_index(int(scores.argmax()), scores.shape)
        pairs.append((int(row), int(column)))
        scores[row, :] = scores[:, column] = -math.inf
    return pairs


@dataclass
class Score:
    """Collects what was seen image by image; `report` sums it up."""

    boxes: list  # of the layout, without those that are people
    images: int = 0
    tracked_images: int = 0
    seen: dict = field(default_factory=dict)  # bin -> [found, visible]
    false_boxes: int = 0
    position: list = field(default_factory=list)  # (distance, error)
    velocity: list = field(default_factory=list)  # (error, true speed)
    guessed: list = field(default_factory=list)  # position errors of tracks without a detection
    covered: list = field(default_factory=lambda: [0, 0])  # visible people with a track
    false_tracks: dict = field(default_factory=dict)  # id -> images
    ids: dict = field(default_factory=dict)  # name -> (id, time it was last tracked)
    switches: list = field(default_factory=list)
    returned: int = 0

    def add_boxes(self, camera: Camera, people: list[Truth], found: list[tuple]) -> None:
        """`found`: boxes (left, top, right, bottom) of one image."""
        self.images += 1
        eye = camera.position[:2]
        expected = [true_box(camera, p.x, p.y) for p in people]
        table = np.array([[overlap(e, f) if e else 0.0 for f in found] for e in expected])
        matched = dict(match(table.reshape(len(people), len(found)), MIN_OVERLAP))
        for index, person in enumerate(people):
            others = [p for p in people if p is not person]
            if expected[index] and visible(eye, person, self.boxes, others):
                near = math.hypot(person.x - eye[0], person.y - eye[1])
                counts = self.seen.setdefault(self.bin(near), [0, 0])
                counts[0] += index in matched
                counts[1] += 1
        for index, box in enumerate(found):
            if index not in matched.values() and not self.shows_someone(camera, people, box):
                self.false_boxes += 1

    def shows_someone(self, camera: Camera, people: list[Truth], box) -> bool:
        """Partly hidden and cut-off people have odd boxes: their bearing is what counts."""
        u = ((box[0] + box[2]) / 2 - camera.cx) / camera.fx
        v = ((box[1] + box[3]) / 2 - camera.cy) / camera.fy  # the camera looks down
        ray = camera.rotation @ np.array([u, v, 1.0])
        bearing = math.atan2(ray[1], ray[0])
        for p in people:
            dx, dy = p.x - camera.position[0], p.y - camera.position[1]
            off = abs(math.remainder(math.atan2(dy, dx) - bearing, math.tau))
            if off < math.atan2(2 * BODY_RADIUS, math.hypot(dx, dy)) + 0.02:
                return True
        return False

    @staticmethod
    def bin(distance: float) -> int:
        return max(b for b in BINS if b <= distance)

    def add_tracks(self, stamp: float, eye, reach: float, camera, people, tracks) -> None:
        """`tracks`: (id, x, y, vx, vy, unseen) in world coordinates."""
        self.tracked_images += 1
        gaps = np.array([[-math.dist((p.x, p.y), t[1:3]) for t in tracks] for p in people])
        pairs = match(gaps.reshape(len(people), len(tracks)), -SAME_PERSON)
        for row, column in pairs:
            person, (number, x, y, vx, vy, unseen) = people[row], tracks[column]
            error = math.dist((person.x, person.y), (x, y))
            if unseen > 0:
                self.guessed.append(error)
            else:
                near = math.dist((person.x, person.y), eye)
                self.position.append((near, error))
                speed = math.hypot(person.vx, person.vy)
                self.velocity.append((math.hypot(vx - person.vx, vy - person.vy), speed))
            before, last = self.ids.get(person.name, (number, stamp))
            if before != number:
                if stamp - last <= SHORT_ABSENCE:
                    self.switches.append((round(stamp, 1), person.name, before, number))
                else:
                    self.returned += 1
            self.ids[person.name] = (number, stamp)
        for column, track in enumerate(tracks):
            if track[5] == 0 and all(column != c for _, c in pairs):
                self.false_tracks[track[0]] = self.false_tracks.get(track[0], 0) + 1
        tracked = {row for row, _ in pairs}
        for row, person in enumerate(people):
            others = [p for p in people if p is not person]
            if (
                math.dist((person.x, person.y), eye) < reach
                and true_box(camera, person.x, person.y)
                and visible(eye, person, self.boxes, others)
            ):
                self.covered[0] += row in tracked
                self.covered[1] += 1

    def report(self) -> dict:
        edges = dict(zip(BINS, BINS[1:], strict=False))
        errors = [e for _, e in self.position]
        by_distance = {
            f"{b}-{edges.get(b, '')}": spread([e for d, e in self.position if self.bin(d) == b])
            for b in sorted({self.bin(d) for d, _ in self.position})
        }
        return {
            "images": self.images,
            "detection_rate_by_distance_m": {
                f"{b}-{edges.get(b, '')}": {"rate": round(f / n, 3), "of": n}
                for b, (f, n) in sorted(self.seen.items())
            },
            "false_boxes": self.false_boxes,
            "track_updates": self.tracked_images,
            "visible_people_with_a_track": share(*self.covered),
            "position_error_m": spread(errors),
            "position_error_by_distance_m": by_distance,
            "position_error_while_unseen_m": spread(self.guessed),
            "velocity_error_walking_m_s": spread([e for e, s in self.velocity if s > 0.3]),
            "velocity_error_standing_m_s": spread([e for e, s in self.velocity if s < 0.05]),
            "id_switches": len(self.switches),
            "id_switch_list": self.switches,
            "new_ids_after_long_absence": self.returned,
            "false_tracks": len(self.false_tracks),
            "false_track_updates": sum(self.false_tracks.values()),
        }


def share(part: int, whole: int) -> float | None:
    return round(part / whole, 3) if whole else None


def spread(values: list) -> dict | None:
    if not values:
        return None
    return {
        "median": round(float(np.median(values)), 3),
        "p95": round(float(np.percentile(values, 95)), 3),
        "of": len(values),
    }
