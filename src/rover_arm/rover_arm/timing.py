"""Gentle motion: the planner's path, unchanged, with a speed that swells and fades. No ROS here.

MoveIt times a path as fast as the limits allow: full acceleration at once, full braking at the end.
That looks and is jerky. Here the distance travelled along the path is averaged over a short window,
twice, which rounds off every corner of the speed curve. The arm passes through the same points.
A longer window costs time itself, a shorter one asks for more acceleration: the quickest is taken.
"""

from __future__ import annotations

import numpy as np

WINDOW = 0.4  # s, of the first average; the second is half as long
WINDOWS = (0.1, 0.16, 0.24, 0.32, WINDOW, 0.6)  # s, to choose from
STEP = 0.02  # s between the points of the result


def average(values: np.ndarray, count: int) -> np.ndarray:
    """Moving average, longer than the input by count - 1, resting at both ends."""
    padded = np.concatenate([np.full(count - 1, values[0]), values, np.full(count - 1, values[-1])])
    return np.convolve(padded, np.full(count, 1 / count), mode="valid")


def sample(times, positions, velocities, clock) -> np.ndarray:
    """The planner's trajectory at any time: cubic between its points."""
    i = np.clip(np.searchsorted(times, clock, side="right") - 1, 0, len(times) - 2)
    span = (times[i + 1] - times[i])[:, None]
    s = (clock - times[i])[:, None] / span
    return (
        (2 * s**3 - 3 * s**2 + 1) * positions[i]
        + (s**3 - 2 * s**2 + s) * span * velocities[i]
        + (3 * s**2 - 2 * s**3) * positions[i + 1]
        + (s**3 - s**2) * span * velocities[i + 1]
    )


def gentle(times, positions, velocities, max_velocity, max_acceleration):
    """The same path, more softly: times, positions, velocities and accelerations.

    The arrays have a row for every point. Where the new timing would be too much for a joint, the
    whole motion is slowed down evenly.
    """
    times, positions, velocities = (np.asarray(v, float) for v in (times, positions, velocities))
    clock = np.arange(times[0], times[-1] + STEP, STEP)
    fine = np.linspace(times[0], times[-1], 10 * len(clock))
    path = sample(times, positions, velocities, fine)
    travelled = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))])
    progress = np.interp(clock, fine, travelled)
    for window in (WINDOW, WINDOW / 2):
        progress = average(progress, round(window / STEP))
    new = np.column_stack([np.interp(progress, travelled, column) for column in path.T])
    return within(new, max_velocity, max_acceleration)


def through(postures, max_velocity, max_acceleration, least=0.0, windows=WINDOWS, load=None):
    """From posture to posture in straight lines through the joint angles, the corners rounded.

    `least`: seconds from one posture to the next at least, one number or one for each.
    `load`: how many times slower a motion has to be for what is in the hand, from its points and
    the seconds between them.
    """
    postures = np.asarray(postures, float)
    spans = (np.abs(np.diff(postures, axis=0)) / max_velocity).max(axis=1)
    spans = np.maximum(spans, np.maximum(least, 1e-6))
    times = np.concatenate([[0], np.cumsum(spans)])
    clock = np.arange(0, times[-1] + STEP, STEP)
    path = np.column_stack([np.interp(clock, times, column) for column in postures.T])

    def rounded(window):
        smooth = path
        for count in (round(window / STEP), round(window / 2 / STEP)):
            smooth = np.column_stack([average(column, count) for column in smooth.T])
        return within(smooth, max_velocity, max_acceleration, load)

    return min((rounded(window) for window in windows), key=lambda timed: timed[0][-1])


def along(postures, max_velocity, max_acceleration, least=0.0, windows=WINDOWS, load=None):
    """Like `through`, for postures close together on a line that has to stay straight.

    Averaging joint angles bends it: the hand went down up to 9 mm nearer to the pile than planned,
    where the gap is 8 mm, and was right again at the end. So only the distance travelled along the
    line is averaged here, and the hand passes through the same points."""
    postures = np.asarray(postures, float)
    spans = (np.abs(np.diff(postures, axis=0)) / max_velocity).max(axis=1)
    times = np.concatenate([[0], np.cumsum(np.maximum(spans, np.maximum(least, 1e-6)))])
    slopes = np.gradient(postures, times, axis=0)
    clock = np.minimum(np.arange(0, times[-1] + STEP, STEP), times[-1])

    def rounded(window):
        travelled = clock
        for count in (round(window / STEP), round(window / 2 / STEP)):
            travelled = average(travelled, count)
        new = sample(times, postures, slopes, travelled)
        return within(new, max_velocity, max_acceleration, load)

    return min((rounded(window) for window in windows), key=lambda timed: timed[0][-1])


def out_of(line, way, free, max_velocity, max_acceleration, windows=WINDOWS, load=None):
    """Along a line that has to stay straight, like `along`, and then on from posture to posture,
    like `through`. The second begins while the first still ends, but not before `free` says of a
    posture that there is room."""
    parts = []
    for timed, postures in ((along, line), (through, way)):
        times, points, *_ = timed(
            postures, max_velocity, max_acceleration, windows=windows, load=load
        )
        clock = np.arange(0, times[-1] + STEP, STEP)
        parts.append(np.column_stack([np.interp(clock, times, column) for column in points.T]))
    first, second = parts
    begin = next((i for i, posture in enumerate(first) if free(posture)), len(first) - 1)
    count = max(len(first), begin + len(second))
    first = np.pad(first, ((0, count - len(first)), (0, 0)), mode="edge")
    second = np.pad(second, ((begin, count - begin - len(second)), (0, 0)), mode="edge")
    return within(first + second - second[0], max_velocity, max_acceleration, load)


def within(new, max_velocity, max_acceleration, load=None):
    """Points STEP apart, slowed down evenly to what the joints can do."""
    velocity = np.gradient(new, STEP, axis=0)
    velocity[0] = velocity[-1] = 0.0
    acceleration = np.gradient(velocity, STEP, axis=0)
    slower = max(
        1.0,
        float(np.max(np.abs(velocity) / max_velocity)),
        float(np.sqrt(np.max(np.abs(acceleration) / max_acceleration))),
        load(new, STEP) if load else 1.0,
    )
    return np.arange(len(new)) * STEP * slower, new, velocity / slower, acceleration / slower**2
