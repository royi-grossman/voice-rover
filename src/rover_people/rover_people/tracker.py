"""Follows several people over time. No ROS in here.

One Kalman filter per person with a constant velocity on the floor. Detections are assigned to
tracks all at once (smallest total distance), so that two people who pass each other keep their
ids. A track that is not seen coasts on its prediction for a short time before it is given up.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass, field

import numpy as np

FORBIDDEN = 1e6


@dataclass(frozen=True)
class Settings:
    acceleration: float = 1.0  # m/s^2: how abruptly people start, stop and turn
    start_speed: float = 0.8  # m/s: standard deviation of a new person's unknown velocity
    gate: float = 9.21  # squared Mahalanobis distance, 99 % of the true matches in 2 D
    max_jump: float = 1.0  # m between prediction and detection, however unsure the track is
    confirm_hits: int = 3  # detections before a person is reported
    confirm_gap: float = 0.5  # s an unconfirmed track may go unseen
    max_unseen: float = 2.5  # s a confirmed track is kept without a detection
    damping: float = 1.5  # s after which an unseen person's assumed speed has dropped to 37 %
    separation: float = 0.6  # m: two people are not closer, so a nearer detection starts no track


@dataclass(frozen=True)
class Detection:
    x: float
    y: float
    sigma: float  # m, standard deviation of the position
    confidence: float = 1.0


@dataclass
class Track:
    id: int
    state: np.ndarray  # x, y, vx, vy
    covariance: np.ndarray
    confidence: float
    hits: int = 1
    unseen: float = 0.0
    confirmed: bool = field(default=False)


def assign(cost: np.ndarray) -> list[tuple[int, int]]:
    """Pairs (row, column) with the smallest total cost: the Hungarian algorithm.

    Written out because scipy would be a large dependency for a handful of people.
    """
    cost = np.asarray(cost, dtype=float)
    if cost.size == 0:
        return []
    if cost.shape[0] > cost.shape[1]:
        return sorted((row, column) for column, row in assign(cost.T))
    rows, columns = cost.shape
    row_price, column_price = np.zeros(rows + 1), np.zeros(columns + 1)
    match = np.zeros(columns + 1, dtype=int)  # row of each column, from 1; 0 is free
    for row in range(1, rows + 1):
        match[0], column = row, 0
        slack, previous = np.full(columns + 1, np.inf), np.zeros(columns + 1, dtype=int)
        used = np.zeros(columns + 1, dtype=bool)
        while match[column]:
            used[column] = True
            current = match[column]
            reduced = cost[current - 1] - row_price[current] - column_price[1:]
            better = ~used[1:] & (reduced < slack[1:])
            slack[1:][better], previous[1:][better] = reduced[better], column
            nearest = int(np.argmin(np.where(used, np.inf, slack)[1:])) + 1
            step = slack[nearest]
            row_price[match[used]] += step
            column_price[used] -= step
            slack[~used] -= step
            column = nearest
        while column:
            match[column] = match[previous[column]]
            column = previous[column]
    return sorted((int(match[c]) - 1, c - 1) for c in range(1, columns + 1) if match[c])


class Tracker:
    def __init__(self, settings: Settings | None = None):
        self._settings = settings or Settings()
        self._tracks: list[Track] = []
        self._time: float | None = None
        self._next_id = 1

    @property
    def people(self) -> list[Track]:
        return [track for track in self._tracks if track.confirmed]

    def update(self, stamp: float, detections: Sequence[Detection]) -> list[Track]:
        """Advances to the time of an image and takes in what was detected in it."""
        dt = 0.0 if self._time is None else stamp - self._time
        if dt < 0.0:
            return self.people  # an image overtaken by a later one
        self._time = stamp
        for track in self._tracks:
            self._predict(track, dt)

        pairs = self._associate(detections)
        for index, chosen in pairs:
            self._correct(self._tracks[index], detections[chosen])
        self._tracks = [track for track in self._tracks if self._alive(track)]
        seen = {chosen for _, chosen in pairs}
        for index, detection in enumerate(detections):
            if index not in seen and not self._beside_a_seen_person(detection):
                self._begin(detection)
        return self.people

    def _predict(self, track: Track, dt: float) -> None:
        s = self._settings
        if track.unseen > 0.0:
            # Nobody is expected to walk on for ever behind a rack.
            track.state[2:] *= np.exp(-dt / s.damping)
        move = np.eye(4)
        move[0, 2] = move[1, 3] = dt
        push = np.array([[dt * dt / 2, 0], [0, dt * dt / 2], [dt, 0], [0, dt]]) * s.acceleration
        track.state = move @ track.state
        track.covariance = move @ track.covariance @ move.T + push @ push.T
        track.unseen += dt

    def _associate(self, detections: Sequence[Detection]) -> list[tuple[int, int]]:
        cost = np.full((len(self._tracks), len(detections)), FORBIDDEN)
        for i, track in enumerate(self._tracks):
            for j, detection in enumerate(detections):
                offset = np.array([detection.x, detection.y]) - track.state[:2]
                spread = track.covariance[:2, :2] + np.eye(2) * detection.sigma**2
                distance = float(offset @ np.linalg.solve(spread, offset))
                if distance <= self._settings.gate and np.hypot(*offset) <= self._settings.max_jump:
                    # The determinant keeps a vague track from taking a sure one's detection.
                    cost[i, j] = distance + np.log(np.linalg.det(spread)) + 20.0
                    if not track.confirmed:
                        cost[i, j] += self._settings.gate
        return [(i, j) for i, j in assign(cost) if cost[i, j] < FORBIDDEN]

    def _correct(self, track: Track, detection: Detection) -> None:
        noise = np.eye(2) * detection.sigma**2
        gain = track.covariance[:, :2] @ np.linalg.inv(track.covariance[:2, :2] + noise)
        track.state = track.state + gain @ (np.array([detection.x, detection.y]) - track.state[:2])
        keep = np.eye(4)
        keep[:, :2] -= gain
        track.covariance = keep @ track.covariance @ keep.T + gain @ noise @ gain.T
        track.confidence = detection.confidence
        track.unseen = 0.0
        track.hits += 1
        track.confirmed = track.confirmed or track.hits >= self._settings.confirm_hits

    def _alive(self, track: Track) -> bool:
        s = self._settings
        return track.unseen <= (s.max_unseen if track.confirmed else s.confirm_gap)

    def _beside_a_seen_person(self, detection: Detection) -> bool:
        return any(
            track.unseen == 0.0
            and np.hypot(*(track.state[:2] - (detection.x, detection.y)))
            < self._settings.separation
            for track in self._tracks
        )

    def _begin(self, detection: Detection) -> None:
        spread = [detection.sigma**2] * 2 + [self._settings.start_speed**2] * 2
        self._tracks.append(
            Track(
                self._next_id,
                np.array([detection.x, detection.y, 0.0, 0.0]),
                np.diag(spread),
                detection.confidence,
                confirmed=self._settings.confirm_hits <= 1,
            )
        )
        self._next_id += 1
