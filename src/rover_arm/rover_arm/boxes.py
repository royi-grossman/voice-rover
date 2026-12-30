"""Finds parcels by their shape and the colour of their tape. No ROS in here.

A box is a cuboid of known size with tape all the way round at a known height. The colour says where
to look and which box it is; the pose is the one whose tape, projected into the picture, fits the
edges found there. Side and turn come out within millimetres; the distance is less certain from
further away, and there the depth picture corrects it. Near enough to grip, the depth picture ends
below the boxes on the table, and the camera alone has to do.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass, replace

import cv2
import numpy as np

from rover_arm.vision import Upright

STARTS = np.radians(range(-40, 41, 10))  # a box looks alike every quarter turn
LYING_STARTS = np.radians([s * a for a in (22, 45, 68, 90, 112, 135, 158) for s in (1, -1)])
ROUGH, FINE = 3, 5  # rounds: for every start, and for the best three
SAMPLES = 14  # per edge
STEP = 0.5  # pixels between two samples across an edge
INSET = 0.12  # pixels an edge appears inside the true one, measured: else boxes seem 1 % too far
MISSING = 3.0  # pixels of error that an outline without any edges is worth
MAX_ERROR, MIN_SUPPORT = 0.4, 0.65  # pixels, share: real boxes had 0.24 at most, 0.68 at least
DEPTH_POINTS = 12
# The upper side of a lying box shines and its tape loses its colour there, so that the distance is
# further off. It is not needed: the robot only has to know that the box lies there.
LYING_REACH = 0.25
HEIGHT_REACH = 0.04  # m
HELD = 1e9  # keeps _refine() from changing the height
SAME_SIZE = 0.25  # share the width of a patch may differ from that of the tape
DEPTH_REACH = 0.06  # share of the distance: a box on a pallet, taken for one on the floor, has 0.11
BESIDE = 0.008  # m from the edge of the tape to where cardboard is expected
MIN_LONG, MIN_SHORT = 8, 3  # pixels of tape: from the mast it looks narrow
NARROW, WIDE = 2.5, 4.0  # pixels: tape the mask may lack; whose edges can both be measured
FAR = 2.5  # m along the floor: racks further away than that were taken for a box
PATCHES = 5  # of each colour that are looked at, the largest first
# Length of a patch, as a share of the side of a box that stands where the patch is seen.
SHORTEST, LONGEST = 0.35, 2.2
# For the camera at the wrist, see closer().
CLOSE_AREA = 300  # pixels of tape
CLOSE_ERROR = 1.0  # pixels; one of them is half a millimetre
ASTRAY = 0.05  # m
# For a pile as a whole, see straighten().
ABOUT = np.arange(-0.03, 0.031, 0.006)  # m: places that are tried, along and across
TURNS = np.radians((-1.5, -0.75, 0.0, 0.75, 1.5))
PROBE = 0.004  # m from the edge of the tape, to both sides
PARTLY, WHOLE = np.arange(0.12, 0.61, 0.06), np.array((0.94, 1.0, 1.06))  # of a slot, further along
NEARLY = 0.5  # as good as the best place: worth a closer look
BEST = 4  # of them are looked at closely
PILE_REACH = 2.5, 2.0  # pixels: at first, and in the end
PILE_ERROR, PILE_SUPPORT = 0.6, 0.35  # pixels, share of the edges: wrong ones had 0.36 at most
NEAREST = 0.2  # m: boxes further from where the next one goes count less


@dataclass(frozen=True)
class Parcel:
    """What all boxes have in common, in metres."""

    side: float  # of the square footprint
    height: float  # from the underside to the lid
    band: tuple[float, float]  # lower and upper edge of the tape above the underside
    lying: bool = False  # on one of its sides

    def axes(self, yaw: float) -> np.ndarray:
        """Two sides to look at and the way from the underside to the lid, right-handed. `yaw` is
        where the first side of a standing box looks, or the lid of a lying one."""
        c, s = math.cos(yaw), math.sin(yaw)
        if self.lying:
            return np.array(((-s, c, 0.0), (0.0, 0.0, 1.0), (c, s, 0.0)))
        return np.array(((c, s, 0.0), (-s, c, 0.0), (0.0, 0.0, 1.0)))


@dataclass(frozen=True)
class Camera:
    """A pinhole camera and where it is in a frame whose z axis points up."""

    matrix: np.ndarray
    rotation: np.ndarray
    translation: np.ndarray

    def project(self, points: np.ndarray) -> np.ndarray:
        seen = (points - self.translation) @ self.rotation @ self.matrix.T
        return seen[..., :2] / np.maximum(seen[..., 2:], 1e-3)

    def ray(self, u: float, v: float) -> np.ndarray:
        """The direction a pixel looks in, one metre deep."""
        return self.rotation @ np.linalg.solve(self.matrix, (u, v, 1.0))


@dataclass(frozen=True)
class Found:
    box: Upright  # the middle of the underside; see Parcel.axes() for the direction
    lying: bool
    error: float  # pixels between the edges in the picture and those of the box, mean
    support: float  # share of the edges that were found


def tape_mask(hsv: np.ndarray, hue: float, spread: float = 18.0) -> np.ndarray:
    """Where the picture has the colour of a tape. `hue` in degrees; in a shadow it is off by up to
    15."""
    away = np.abs((hsv[..., 0].astype(np.int16) * 2 - round(hue) + 180) % 360 - 180)
    return ((away < spread) & (hsv[..., 1] > 110) & (hsv[..., 2] > 25)).astype(np.uint8)


def patches(mask: np.ndarray) -> list[tuple[float, ...]]:
    """Left, top, width, height and the centre of mass (x, y) of everything large enough to be tape,
    the largest first."""
    _, _, stats, middles = cv2.connectedComponentsWithStats(mask, connectivity=8)
    large = [
        (*(int(v) for v in s[:4]), float(m[0]) + 0.5, float(m[1]) + 0.5, int(s[4]))
        for s, m in zip(stats[1:], middles[1:], strict=True)
        if max(s[2:4]) >= MIN_LONG and min(s[2:4]) >= MIN_SHORT
    ]
    return [p[:6] for p in sorted(large, key=lambda p: -p[6])]


def possible(patch, parcel: Parcel, camera: Camera, surfaces: Sequence[float]) -> bool:
    """Whether tape can look that long there. Behind a box on the floor there can be blue bins and
    trousers, with patches larger than its tape."""
    ray = camera.ray(*patch[4:6])
    for height in surfaces:
        level = height + parcel.height / 2 - camera.translation[2]
        if ray[2] * level > 0:
            side = parcel.side * camera.matrix[0, 0] * ray[2] / level
            if SHORTEST * side < max(patch[2:4]) < LONGEST * side:
                return True
    return False


def _facing(pose: np.ndarray, parcel: Parcel, eye: np.ndarray) -> list[bool]:
    """Which of the four sides with tape can be seen from `eye`."""
    ahead = parcel.axes(pose[3])[:2] @ (eye - pose[:3])
    return (np.concatenate((ahead, -ahead)) > parcel.side / 2).tolist()


def _edges(pose: np.ndarray, parcel: Parcel, facing: list[bool]) -> np.ndarray:
    """The outline of the tape on the sides that are seen: segments (N x 2 ends x xyz), for each
    side first the lower edge and then the upper one."""
    a, b, up = parcel.axes(pose[3])
    out = np.array((a, b, -a, -b))
    # corner i lies between side i and side i + 1
    corners = pose[:3] + parcel.side / 2 * (out + np.roll(out, -1, axis=0))
    low, high = corners + parcel.band[0] * up, corners + parcel.band[1] * up
    result = []
    for i in range(4):
        if not facing[i]:
            continue
        result += [(low[i - 1], low[i]), (high[i], high[i - 1])]
        if not facing[i - 1]:
            result.append((high[i - 1], low[i - 1]))
        if not facing[(i + 1) % 4]:
            result.append((low[i], high[i]))
    return np.array(result)


def _sampled(
    pose, parcel: Parcel, camera: Camera, facing
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Points along the projected outline, the directions out of the tape, and the length of
    outline each point stands for: a side seen edge-on says next to nothing.
    """
    ends = camera.project(_edges(pose, parcel, facing))
    share = _measurable(ends, facing)
    along = (np.arange(SAMPLES) + 0.5) / SAMPLES
    points = ends[:, :1] + along[None, :, None] * (ends[:, 1:] - ends[:, :1])
    way = ends[:, 1] - ends[:, 0]
    length = np.maximum(np.linalg.norm(way, axis=1), 1e-6)
    outward = np.column_stack((-way[:, 1], way[:, 0])) / length[:, None]  # they run round the tape
    return (
        points.reshape(-1, 2),
        np.repeat(outward, SAMPLES, axis=0),
        np.repeat(share * length / SAMPLES, SAMPLES),
    )


def _measurable(ends: np.ndarray, facing) -> np.ndarray:
    """0 to 1 for each segment of _edges(): the two edges of a strip that is only a pixel wide in
    the picture cannot be told apart."""
    return np.concatenate(
        [[min(_width(strip) / WIDE, 1.0) ** 2] * count for strip, count in _strips(ends, facing)]
    )


def _width(strip: np.ndarray) -> float:
    """Of the four corners of a strip of tape, in pixels."""
    a, b = strip[:2]
    return cv2.contourArea(strip.astype(np.float32)) / max(math.hypot(*(b - a)), 1e-6)


def _strips(ends: np.ndarray, facing) -> list[tuple[np.ndarray, int]]:
    """The four corners of each side's tape, and how many segments of _edges() it has."""
    result, i = [], 0
    for side in range(4):
        if facing[side]:
            result.append((ends[i : i + 2].reshape(4, 2), 4 - facing[side - 1] - facing[side - 3]))
            i += result[-1][1]
    return result


def _offsets(picture: np.ndarray, points, outward, reach: float) -> np.ndarray:
    """How far outside each point the edge of the tape is, in pixels. NaN where there is none.

    The fourth channel of the picture says where the tape is: other edges are near, such as that of
    the lid.
    """
    steps = np.arange(-reach, reach + STEP / 2, STEP)
    # The camera matrix counts from the corner of the first pixel, OpenCV from its middle.
    where = (points[:, None] + steps[None, :, None] * outward[:, None] - 0.5).astype(np.float32)
    rows = cv2.remap(
        picture, where[..., 0], where[..., 1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE
    )
    is_tape, rows = rows[..., 3], rows[..., :3]
    ends_there = (is_tape[:, :2].mean(axis=1) > 0.5) & (is_tape[:, -2:].mean(axis=1) < 0.5)
    tape, beyond = rows[:, :2].mean(axis=1), rows[:, -2:].mean(axis=1)
    contrast = tape - beyond
    strength = (contrast**2).sum(axis=1)
    share = ((rows - beyond[:, None]) * contrast[:, None]).sum(axis=2) / np.maximum(strength, 1)[
        :, None
    ]
    edge = INSET + steps[0] + STEP * (np.clip(share, 0, 1).sum(axis=1) - 0.5)
    h, w = picture.shape[:2]
    inside = ((points > 1) & (points < (w - 2, h - 2))).all(axis=1)
    return np.where((strength > 25**2) & inside & ends_there, edge, np.nan)


def _refine(picture, pose, parcel: Parcel, camera: Camera, reach: float, rounds: int, hold=1.0):
    """Moves the box until its tape lies on the edges in the picture. `hold`: how much speaks
    against a change of its height."""
    for _ in range(rounds):
        facing = _facing(pose, parcel, camera.translation)
        if not any(facing):
            return None
        points, outward, length = _sampled(pose, parcel, camera, facing)
        offsets = _offsets(picture, points, outward, reach)
        good = np.isfinite(offsets)
        if good.sum() < 2 * SAMPLES:
            return None
        rows = []
        for i, d in enumerate((0.001, 0.001, 0.001, 0.005)):
            moved = np.array(pose)
            moved[i] += d
            shifted, *_ = _sampled(moved, parcel, camera, facing)
            rows.append(((shifted - points) * outward).sum(axis=1) / d)
        slopes = np.array(rows).T[good]
        wanted = offsets[good]
        spread = max(0.3, 1.5 * float(np.median(np.abs(wanted))))
        weight = length[good] / (1 + (wanted / spread) ** 2)
        normal = slopes.T @ (slopes * weight[:, None]) + np.diag((1.0, 1.0, hold, 0.1))
        change = np.linalg.solve(normal, slopes.T @ (weight * wanted))
        change = np.clip(change, -0.1, 0.1)
        pose = pose + change
    good = np.isfinite(offsets)
    error = float(np.average(np.abs(offsets[good]), weights=length[good]))
    return pose, error, float(length[good].sum() / length.sum())


def _start(patch, turn: float, parcel: Parcel, camera: Camera) -> np.ndarray | None:
    """Where a box turned by `turn` has to be for its tape to cover the patch. None: nowhere."""
    left, top, *size = patch[:4]
    ray = camera.ray(left + size[0] / 2, top + size[1] / 2)
    # The corner nearest to the camera reaches furthest up in the picture, or down if seen from
    # above. The far ends of the sides depend much on the turn.
    end = 0 if ray[2] > 0 else 1
    wanted = np.array((left + size[0] / 2, top + end * size[1]))
    yaw = math.atan2(-ray[1], -ray[0]) + turn  # turned from looking at the camera
    long = int(parcel.lying)  # tape round a standing box is wide, round a lying one high
    offset = parcel.axes(yaw)[2] * sum(parcel.band) / 2
    offset[2] += (parcel.side if parcel.lying else np.ptp(parcel.band)) * (0.5 - end)
    deep, aim = parcel.side * camera.matrix[0, 0] / size[long] + parcel.side / 2, wanted
    for _ in range(4):
        pose = np.array((*(camera.translation + camera.ray(*aim) * deep - offset), yaw))
        facing = _facing(pose, parcel, camera.translation)
        if not any(facing):  # so large that the camera would be in the box
            return None
        ends = camera.project(_edges(pose, parcel, facing)).reshape(-1, 2)
        low, high = ends.min(axis=0), ends.max(axis=0)
        deep *= (high[long] - low[long]) / size[long]
        aim = aim + wanted - ((low[0] + high[0]) / 2, (low, high)[end][1])
    return pose


def _start_on(
    height: float, patch, turn: float, parcel: Parcel, camera: Camera, least: float
) -> np.ndarray | None:
    """The same for a standing box whose underside is at a known height. None: it would look much
    larger or smaller than the patch. `least`: pixels a side is wide that counts; the mask lacks the
    ones that are seen nearly edge-on."""
    _, _, width, _, *wanted = patch
    eye = camera.translation
    level = height + sum(parcel.band) / 2 - eye[2]
    ray = camera.ray(*wanted)
    if ray[2] * level <= 0:  # above the horizon, or below it
        return None
    spot = eye[:2] + ray[:2] * level / ray[2]
    pose = np.array((*spot, height, math.atan2(-ray[1], -ray[0]) + turn))
    for _ in range(4):
        facing = _facing(pose, parcel, eye)
        if not any(facing):
            return None
        ends = camera.project(_edges(pose, parcel, facing))
        strips = [strip for strip, _ in _strips(ends, facing) if _width(strip) >= least]
        if not strips:
            return None
        areas = [cv2.contourArea(strip.astype(np.float32)) + 1e-6 for strip in strips]
        middle = np.average([strip.mean(axis=0) for strip in strips], axis=0, weights=areas)
        there = camera.ray(*middle)
        pose[:2] += (ray / ray[2] - there / there[2])[:2] * level
    size = np.ptp(np.concatenate(strips)[:, 0])
    return pose if abs(size / width - 1) < SAME_SIZE else None


def _cost(result) -> float:
    return result[1] + MISSING * (1 - result[2])


def fit(
    picture: np.ndarray, patch, parcel: Parcel, camera: Camera, surfaces: Sequence[float]
) -> list[Found]:
    """The poses of a box whose tape is the `patch` of the picture, the best first.

    A standing box is on one of the `surfaces`. From above, its distance follows from that much
    more exactly than from its size in the picture: what is too large or too small there is none.

    There can be several: the tape of a lying box looks much the same from its lid's side and from
    its underside.

    `picture`: red, green, blue and the mask of the tape, float32.
    """
    if parcel.lying:
        starts = [(_start(patch, turn, parcel, camera), turn) for turn in LYING_STARTS]
        hold = 1.0
    else:
        starts = [
            (_start_on(height, patch, turn, parcel, camera, least), turn)
            for height in surfaces
            for least in (0.0, NARROW)
            for turn in STARTS
        ]
        hold = HELD
    rough = []
    for pose, turn in starts:
        if pose is None:
            continue
        # Edges are looked for as far away as the tape allows: it must not end on the other side.
        ray = pose[:3] - camera.translation
        away = float(np.linalg.norm(ray))
        flat = math.hypot(ray[0], ray[1]) / away  # from above, the tape looks narrower
        width = np.ptp(parcel.band) * (abs(math.sin(turn)) if parcel.lying else flat)
        reach = float(np.clip(0.4 * width * camera.matrix[0, 0] / away, 2.0, 5.0))
        if result := _refine(picture, pose, parcel, camera, reach, ROUGH, hold):
            rough.append((_cost(result), reach, result[0]))
    rough = sorted(rough, key=lambda r: r[0])[:3]
    fine = [
        _refine(picture, pose, parcel, camera, max(0.6 * reach, 1.5), FINE, hold)
        for _, reach, pose in rough
    ]
    good = [r for r in fine if r and r[1] < MAX_ERROR and r[2] > MIN_SUPPORT]
    return [
        Found(Upright(*(float(v) for v in pose)), parcel.lying, error, support)
        for pose, error, support in sorted(good, key=_cost)
    ]


def with_depth(found: Found, parcel: Parcel, eye: np.ndarray, points: np.ndarray) -> Found | None:
    """The same box, a lying one at the distance the depth camera measured, if it saw enough of it.
    None if it saw something else there, much nearer or further away.

    `points`: N x 3, in the frame of the box. `eye`: where they were seen from.
    """
    for _ in range(3):  # which side a point is on becomes clearer with the distance
        share = _depth_share(found, replace(parcel, lying=found.lying), eye, points)
        if share is None:
            break
        if abs(share - 1) > (LYING_REACH if found.lying else DEPTH_REACH):
            return None
        if not found.lying:  # its distance is known better from where it stands
            break
        box = found.box
        x, y, z = eye + (np.array((box.x, box.y, box.z)) - eye) * share
        found = replace(found, box=Upright(float(x), float(y), float(z), box.yaw))
    return found


def closer(
    picture: np.ndarray, hue: float, parcel: Parcel, camera: Camera, box: Upright
) -> Upright | None:
    """Where exactly a box stands that is known to be near `box`, seen from just above it. None if
    there is none within ASTRAY.

    From there only a strip of tape on the side towards the camera shows, seen at a flat angle. Its
    height is known, from the first look, so that this is enough.
    """
    mask = tape_mask(cv2.cvtColor(picture, cv2.COLOR_RGB2HSV), hue)
    layers = np.dstack((picture, mask)).astype(np.float32)
    level = box.z + sum(parcel.band) / 2
    _, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    results = []
    for label in np.flatnonzero(stats[1:, cv2.CC_STAT_AREA] >= CLOSE_AREA) + 1:
        rows, columns = np.nonzero(labels == label)
        rays = np.column_stack((columns + 0.5, rows + 0.5, np.ones(len(rows))))
        rays = rays @ np.linalg.inv(camera.matrix).T @ camera.rotation.T
        points = (camera.translation + rays * ((level - camera.translation[2]) / rays[:, 2:]))[
            :, :2
        ]
        # The strip runs across the side it is on, and that side looks towards the camera.
        middle = points.mean(axis=0)
        along = np.linalg.svd(points - middle, full_matrices=False)[2][0]
        yaw = math.atan2(-along[0], along[1])
        if np.dot((math.cos(yaw), math.sin(yaw)), camera.translation[:2] - middle) < 0:
            yaw += math.pi
        middle -= parcel.side / 2 * np.array((math.cos(yaw), math.sin(yaw)))
        yaw = box.yaw + math.remainder(yaw - box.yaw, math.pi / 2)
        pose = np.array((*middle, box.z, yaw))
        for reach in (4.0, 2.0):  # so near to other edges, the longer one may find nothing
            if found := _refine(layers, pose, parcel, camera, reach, FINE, HELD):
                pose = found[0]
        if found and found[1] < CLOSE_ERROR and found[2] > MIN_SUPPORT:
            results.append(found)
    results = [r for r in results if math.hypot(r[0][0] - box.x, r[0][1] - box.y) < ASTRAY]
    return Upright(*(float(v) for v in min(results, key=_cost)[0])) if results else None


def _hidden(points: np.ndarray, eye: np.ndarray, low: np.ndarray, high: np.ndarray) -> np.ndarray:
    """Which of the points cannot be seen from `eye`: a block, given by two corners, is between."""
    ways = points - eye
    with np.errstate(divide="ignore", invalid="ignore"):
        a, b = (low - eye) / ways[:, None], (high - eye) / ways[:, None]
    enter, leave = np.minimum(a, b).max(axis=2), np.maximum(a, b).min(axis=2)
    return ((enter < leave) & (enter < 0.995) & (leave > 0)).any(axis=1)


def _apart(found: list) -> list:
    """Without those that ended where a better one did."""
    kept = []
    for one in found:
        if all(math.dist(one[0][:2], other[0][:2]) > 0.002 for other in kept):
            kept.append(one)
    return kept


def straighten(
    picture: np.ndarray,
    standing: Sequence[tuple[tuple[float, ...], Parcel, tuple[float, float, float]]],
    camera: Camera,
    frame: tuple[float, float, float],
    around: tuple[float, float],
    only: int | None = None,
    turned: bool = True,
    hiding: Sequence[tuple[Parcel, tuple[float, float, float]]] = (),
) -> tuple[float, float, float] | None:
    """Where exactly a pile stands, x, y and turn, whose boxes are known: all of their tapes at once
    are laid on the edges in the picture. None if they do not fit.

    One by one they are not found there: the tapes of neighbours with the same colour look like one
    long strip. `standing`: for each box the hues its tape may have, the parcel and x, y, z of the
    underside in the frame of the pile. `frame`: where the pile is thought to be, within 3 cm.
    `around`: where it matters most, in the frame of the pile. `only`: the number of the one box
    whose tape counts; the others are what may hide it. Not `turned`: `frame` has the exact
    turn, only the place is looked for. By a few tapes the turn can be a degree or two wrong.
    `hiding`: boxes further away, whose tapes do not count, but which may stand in front of others.
    """
    hsv = cv2.cvtColor(picture, cv2.COLOR_RGB2HSV)
    layers = {
        hues: np.dstack((picture, np.max([tape_mask(hsv, h) for h in hues], axis=0))).astype(
            np.float32
        )
        for hues in {hues for hues, _, _ in standing}
    }
    c, s = math.cos(frame[2]), math.sin(frame[2])
    eye = camera.translation - (frame[0], frame[1], 0.0)
    eye = np.array((c * eye[0] + s * eye[1], c * eye[1] - s * eye[0], eye[2]))
    stacks = {}  # as one block each: that is much faster
    for p, (x, y, z) in [*((p, spot) for _, p, spot in standing), *hiding]:
        low, high = stacks.get((x, y, p.side), (z, z))
        stacks[x, y, p.side] = min(low, z), max(high, z + p.height)
    low = np.array([(x - d / 2, y - d / 2, z) for (x, y, d), (z, _) in stacks.items()]) + 0.002
    high = np.array([(x + d / 2, y + d / 2, z) for (x, y, d), (_, z) in stacks.items()])
    high -= 0.002
    along = ((np.arange(SAMPLES) + 0.5) / SAMPLES)[None, :, None]

    def visible(eye) -> tuple[list, list]:
        seen, probes = [], []
        for hues, parcel, spot in standing if only is None else [standing[only]]:
            pose = np.array((*spot, 0.0))
            facing = _facing(pose, parcel, eye)
            if not any(facing):
                continue
            ends = _edges(pose, parcel, facing)
            points = (ends[:, :1] + along * (ends[:, 1:] - ends[:, :1])).reshape(-1, 3)
            shown = ~_hidden(points, eye, low, high)
            if not shown.any():
                continue
            weight = math.exp(-math.dist(spot[:2], around) / NEAREST)
            seen.append((layers[hues], parcel, spot, facing, shown, weight))
            level = (
                np.abs(ends[:, 0, 2] - ends[:, 1, 2]) < 1e-6
            )  # not the upright ones: beside those
            level = np.repeat(level, SAMPLES) & shown  # there may be the tape of a neighbour
            up = np.where(points[:, 2] > spot[2] + sum(parcel.band) / 2, PROBE, -PROBE)[level]
            for way, wanted in ((-1, 1.0), (1, 0.0)):
                probe = points[level] + np.outer(way * up, (0.0, 0.0, 1.0))
                probes.append((layers[hues][..., 3], probe, wanted, weight))
        return seen, probes

    looked = visible(eye)
    if not looked[0]:
        return None

    def outline(at, seen):
        c, s = math.cos(at[2]), math.sin(at[2])
        for _, parcel, (x, y, z), facing, shown, _ in seen:
            pose = np.array((at[0] + c * x - s * y, at[1] + s * x + c * y, z, at[2]))
            yield tuple(v[shown] for v in _sampled(pose, parcel, camera, facing))

    def refined(at, reach: float, rounds: int, seen=looked[0]):
        for _ in range(rounds):
            now = list(outline(at, seen))
            offsets = np.concatenate(
                [
                    _offsets(box[0], points, outward, reach)
                    for box, (points, outward, _) in zip(seen, now, strict=True)
                ]
            )
            length = np.concatenate(
                [box[5] * length for box, (*_, length) in zip(seen, now, strict=True)]
            )
            good = np.isfinite(offsets)
            if good.sum() < 2 * SAMPLES or length[good].sum() < 1e-6:
                return None
            slopes = []
            for i, d in enumerate((0.001, 0.001, 0.002)):
                moved = np.array(at)
                moved[i] += d
                slopes.append(
                    np.concatenate(
                        [
                            ((to - points) * outward).sum(axis=1) / d
                            for (points, outward, _), (to, *_) in zip(
                                now, outline(moved, seen), strict=True
                            )
                        ]
                    )
                )
            slopes, wanted = np.array(slopes).T[good], offsets[good]
            spread = max(0.3, 1.5 * float(np.median(np.abs(wanted))))
            weight = length[good] / (1 + (wanted / spread) ** 2)
            normal = slopes.T @ (slopes * weight[:, None]) + np.diag(
                (1.0, 1.0, 1.0 if turned else 1e12)
            )
            at = at + np.clip(np.linalg.solve(normal, slopes.T @ (weight * wanted)), -0.03, 0.03)
        error = float(np.average(np.abs(wanted), weights=length[good]))
        return at, error, float(length[good].sum() / length.sum())

    def agreement(at, probes=looked[1]) -> float:
        c, s = math.cos(at[2]), math.sin(at[2])
        turned = np.array(((c, s, 0.0), (-s, c, 0.0), (0.0, 0.0, 1.0)))
        total = 0.0
        for mask, points, wanted, weight in probes:
            u, v = camera.project(points @ turned + (at[0], at[1], 0.0)).astype(int).T
            there = (u >= 0) & (v >= 0) & (u < mask.shape[1]) & (v < mask.shape[0])
            total += weight * (mask[v[there], u[there]] == wanted).sum()
        return total

    starts = [
        np.array((frame[0] + dx, frame[1] + dy, frame[2] + turn))
        for dx in ABOUT
        for dy in ABOUT
        for turn in (TURNS if turned else (0.0,))
    ]
    # One gap further along a row the tapes of the neighbours nearly fit too. So the best start of
    # every line of places has its turn, not only the best ones, which may all be beside it.
    starts.sort(key=agreement, reverse=True)
    lines = {}
    for at in starts:
        for axis in (0, 1):
            lines.setdefault((axis, round(float(at[axis]), 4)), at)
    starts = list({id(at): at for at in [*starts[:BEST], *lines.values()]}.values())
    rough = [r for r in (refined(at, PILE_REACH[0], ROUGH) for at in starts) if r]
    rough = _apart(sorted(rough, key=_cost))[:BEST]
    fine = [r for r in (refined(at, PILE_REACH[1], FINE) for at, *_ in rough) if r]
    fine = [r for r in fine if r[1] < PILE_ERROR and r[2] > PILE_SUPPORT]
    if not fine:
        return None
    best = min(fine, key=_cost)
    # Rows of boxes look alike a slot further along, and from there half of the edges fit. The place
    # that is told may be as far off, so it has to fit better than what is up to a slot away.
    x, y, turn = best[0]
    c, s = math.cos(turn), math.sin(turn)
    apart = [math.dist(standing[0][2][:2], spot[:2]) for _, _, spot in standing]
    slot = min((d for d in apart if d > 0.01), default=None)
    for way in ((1, 0), (-1, 0), (0, 1), (0, -1)) if slot else ():
        # A whole slot away others are hidden.
        there = visible(eye - (slot * way[0], slot * way[1], 0.0))
        for part, (seen, probes) in ((PARTLY, looked), (WHOLE, there)):
            places = [
                (x + d * (c * way[0] - s * way[1]), y + d * (s * way[0] + c * way[1]), turn)
                for d in slot * part
            ]
            other = max(places, key=lambda at: agreement(at, probes))
            other = refined(np.array(other), PILE_REACH[0], ROUGH, seen)
            if other and _cost(other) < _cost(best) + NEARLY:
                other = refined(other[0], PILE_REACH[1], FINE, seen)
                if other and math.dist(other[0][:2], (x, y)) > 0.005 and _cost(other) < _cost(best):
                    return None
    return tuple(float(v) for v in best[0])


def on_cardboard(hsv: np.ndarray, found: Found, parcel: Parcel, camera: Camera) -> bool:
    """Whether there is cardboard on both sides of the tape. A hall is full of red and blue things
    that are as large as a strip of tape: parts of racks, signs, clothes."""
    parcel = replace(parcel, lying=found.lying)
    box = found.box
    pose = np.array((box.x, box.y, box.z, box.yaw))
    facing = _facing(pose, parcel, camera.translation)
    h, w = hsv.shape[:2]
    for middle in (parcel.band[0] - BESIDE, parcel.band[1] + BESIDE):
        ends = camera.project(_edges(pose, replace(parcel, band=(middle, middle)), facing))
        length = np.linalg.norm(ends[:, 1] - ends[:, 0], axis=1)  # a side seen edge-on: nothing
        share = np.linspace(0.1, 0.9, 9)[None, :, None]
        spots = (ends[:, :1] + share * (ends[:, 1:] - ends[:, :1])).reshape(-1, 2).astype(int)
        inside = ((spots >= 0) & (spots < (w, h))).all(axis=1)
        if not inside.any():
            return False
        hue, saturation, value = hsv[spots[inside, 1], spots[inside, 0]].T.astype(int)
        brown = (abs(hue * 2 - 30) <= 10) & (saturation > 60) & (saturation < 170) & (value > 25)
        if np.average(brown, weights=np.repeat(length, 9)[inside]) < 0.5:
            return False
    return True


def near(found: Found, eye: np.ndarray) -> bool:
    return math.hypot(found.box.x - eye[0], found.box.y - eye[1]) < FAR


def on_a_surface(found: Found, parcel: Parcel, surfaces: Sequence[float]) -> bool:
    """Whether the box stands or lies on something it can be on, given as heights in metres."""
    lowest = found.box.z - parcel.side / 2 * found.lying
    return any(abs(lowest - height) < HEIGHT_REACH for height in surfaces)


def _depth_share(found: Found, parcel: Parcel, eye: np.ndarray, points: np.ndarray):
    """How far away the sides of the box are, as a share of what was thought. None if not seen."""
    box = found.box
    axes = parcel.axes(box.yaw)
    origin = np.array((box.x, box.y, box.z))
    half = parcel.side / 2
    if parcel.lying:  # what it lies on is near, too, and seen through the same pixels
        points = points[points[:, 2] > box.z - half + 0.01]
    rays = points - eye
    seen = []
    for side in (*axes[:2], *-axes[:2]):
        ahead = float((eye - origin) @ side) - half
        if ahead <= 0:
            continue
        towards = -(rays @ side)
        with np.errstate(divide="ignore", invalid="ignore"):
            share = np.where(towards > 1e-6, ahead / towards, np.nan)  # of the ray, to the side
        hits = eye + rays * share[:, None] - origin
        across, up = np.abs(hits @ np.cross(axes[2], side)), hits @ axes[2]
        on_it = (across < half - 0.005) & (up > 0.005) & (up < parcel.height - 0.005)
        seen.append(1 / share[on_it])
    measured = np.concatenate(seen) if seen else np.empty(0)
    return float(np.median(measured)) if len(measured) >= DEPTH_POINTS else None


def find(
    picture: np.ndarray,
    hues: Sequence[float],
    parcels: Sequence[Parcel],
    camera: Camera,
    surfaces: Sequence[float] = (0.0,),
    points: np.ndarray | None = None,
) -> list[list[Found]]:
    """All boxes in an RGB picture, one list for each hue, the best first.

    `parcels`: what the boxes with each hue look like. `surfaces`: heights a box may stand at.
    `points`: the depth picture, N x 3, in the frame the camera is given in.
    """
    hsv = cv2.cvtColor(picture, cv2.COLOR_RGB2HSV)
    result = []
    for hue, parcel in zip(hues, parcels, strict=True):
        mask = tape_mask(hsv, hue)
        layers = np.dstack((picture, mask)).astype(np.float32)

        found = []
        tapes = [p for p in patches(mask) if possible(p, parcel, camera, surfaces)]
        for patch in tapes[:PATCHES]:
            candidates = fit(layers, patch, parcel, camera, surfaces)
            if patch[3] > patch[2]:
                candidates += fit(layers, patch, replace(parcel, lying=True), camera, surfaces)
            for box in candidates:
                if not near(box, camera.translation):
                    continue
                if not on_cardboard(hsv, box, parcel, camera):
                    continue
                if points is not None:
                    box = with_depth(box, parcel, camera.translation, points)
                if box and on_a_surface(box, parcel, surfaces):
                    found.append(box)
                    break
        result.append(sorted(found, key=lambda f: f.error))
    return result
