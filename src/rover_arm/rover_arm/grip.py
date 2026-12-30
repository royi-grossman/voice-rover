"""What a move asks of the suction cups. The numbers of the hand are those of rover_suction.

A box hangs from its lid, so every acceleration of the hand pulls sideways at its middle, half a box
below the lips: an edge of the lid peels off first. Friction takes what is sideways and the twist.
"""

import math

import numpy as np

from rover_arm import kinematics

VACUUM = 40e3  # Pa below the air around, on cardboard
PULL = VACUUM * math.pi * 0.026**2 / 4  # N of one cup
SPACING = 0.036  # m between the middles of two cups
FRICTION = 0.5  # rubber on cardboard
# Of what the cups hold, asked for at most by a planned motion. The arm shakes: with 0.9 kg the real
# peaks were three times the planned ones, and a move planned for 0.4 tore the box off.
SHARE = 0.25
GRAVITY = 9.81


def slower(postures: np.ndarray, step: float, mass: float, size) -> float:
    """How many times slower a motion has to be so that the cups hold a box easily, 1 if it is slow
    enough. A row for every point, `step` s apart, the hand pointing down."""
    lips = np.array([kinematics.position(row) for row in postures])
    yaw = postures[:, 0] - postures[:, 5]
    motion = np.column_stack([lips, yaw])
    for _ in range(2):
        motion = np.gradient(motion, step, axis=0)
    aside, up, twist = np.hypot(motion[:, 0], motion[:, 1]), motion[:, 2], motion[:, 3]
    length, width, height = size
    # Along a diagonal of the cups, where one of them takes the most.
    peel = mass * (up / 4 + aside * height / 2 * math.sqrt(2) / (2 * SPACING)) / PULL
    hanging = mass * GRAVITY / 4 / PULL
    spin = mass * (length**2 + width**2) / 12 * np.abs(twist) / (SPACING / math.sqrt(2))
    slide = (mass * aside + spin) / (FRICTION * (4 * PULL - mass * GRAVITY))
    worst = max(float(peel.max()) / (SHARE - hanging), float(slide.max()) / SHARE)
    return math.sqrt(max(1.0, worst))
