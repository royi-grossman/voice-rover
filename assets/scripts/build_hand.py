"""Generate the suction hand, its plate and its four cups: python3 build_hand.py

The frame is that of arm_tool_link in rover_description/urdf/arm.xacro, z points out of the hand.
Visual only: the collision shapes stay the plain boxes of the xacro, and where a cup holds is
decided by rover_suction with the numbers from there.
"""

import itertools
import math
from pathlib import Path

OUT = Path(__file__).resolve().parents[2] / "src/rover_description/meshes"


def sub(a, b):
    return tuple(p - q for p, q in zip(a, b, strict=True))


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def dot(a, b):
    return sum(p * q for p, q in zip(a, b, strict=True))


def convex(faces):
    """The polygons of a convex body, all turned outwards."""
    points = [p for face in faces for p in face]
    middle = tuple(sum(v) / len(points) for v in zip(*points, strict=True))
    result = []
    for face in faces:
        normal = cross(sub(face[1], face[0]), sub(face[2], face[0]))
        result.append(face if dot(normal, sub(face[0], middle)) > 0 else face[::-1])
    return result


def block(x, y, z, bevel=0.0015, narrow=(1.0, 1.0)):
    """A box between pairs of coordinates with broken edges. `narrow` scales x and y at low z."""
    low, high = zip(x, y, z, strict=True)
    middle = tuple((a + b) / 2 for a, b in zip(low, high, strict=True))

    def corner(signs, axis):
        """The corner point on the face of this axis: moved in along the two others."""
        p = [
            (high[i] if signs[i] > 0 else low[i]) - (0 if i == axis else signs[i] * bevel)
            for i in range(3)
        ]
        share = (high[2] - p[2]) / (high[2] - low[2])
        for i in (0, 1):
            p[i] = middle[i] + (p[i] - middle[i]) * (1 + (narrow[i] - 1) * share)
        return tuple(p)

    corners = list(itertools.product((-1, 1), repeat=3))
    faces = [[corner(s, axis) for axis in range(3)] for s in corners]
    for axis in range(3):
        a, b = (i for i in range(3) if i != axis)
        for side in (-1, 1):
            ring = []
            for u, v in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
                signs = [0, 0, 0]
                signs[axis], signs[a], signs[b] = side, u, v
                ring.append(corner(signs, axis))
            faces.append(ring)
        for u, v in itertools.product((-1, 1), repeat=2):  # the edges along this axis
            ends = []
            for side in (-1, 1):
                signs = [0, 0, 0]
                signs[axis], signs[a], signs[b] = side, u, v
                ends.append(signs)
            faces.append([corner(ends[0], a), corner(ends[0], b), corner(ends[1], b),
                          corner(ends[1], a)])  # fmt: skip
    return convex(faces)


def ring(x, y, low, high, wide, narrow, sides=20):
    """A slice of a cone around an upright axis: `wide` is its radius at low z, `narrow` at high."""
    ends = [
        [(x + r * math.cos(a), y + r * math.sin(a), z)
         for a in (math.tau * i / sides for i in range(sides))]
        for r, z in ((wide, low), (narrow, high))
    ]  # fmt: skip
    around = [
        [ends[0][i], ends[0][(i + 1) % sides], ends[1][(i + 1) % sides], ends[1][i]]
        for i in range(sides)
    ]
    return convex([*ends, *around])


LIPS = 0.055  # arm_tcp in the xacro; a test compares them
SPACING, LIP = 0.036, 0.015  # m between the cups, and the radius of a lip
MIDDLES = list(itertools.product((-SPACING / 2, SPACING / 2), repeat=2))


def cup(x, y):
    """A stem, a bellows with one fold and the lip."""
    return [
        *ring(x, y, 0.032, 0.041, 0.006, 0.006),
        *ring(x, y, 0.039, 0.043, 0.007, 0.0125),
        *ring(x, y, 0.043, 0.047, 0.0125, 0.008),
        *ring(x, y, 0.047, LIPS, 0.008, LIP),
    ]


PARTS = {
    "cover": block((-0.036, 0.036), (-0.036, 0.036), (0.005, 0.024), 0.004, (0.72, 0.72)),
    "plate": [
        *block((-0.040, 0.040), (-0.040, 0.040), (0.023, 0.033), 0.002),
        *(face for x, y in MIDDLES for face in ring(x, y, 0.032, 0.036, 0.0095, 0.0095)),
    ],
    "cups": [face for x, y in MIDDLES for face in cup(x, y)],
}


def write(name: str, faces) -> None:
    lines, count = [f"# {name}, made by assets/scripts/build_hand.py"], 0
    for number, face in enumerate(faces, start=1):
        normal = cross(sub(face[1], face[0]), sub(face[2], face[0]))
        length = dot(normal, normal) ** 0.5
        lines += ["v {:.5f} {:.5f} {:.5f}".format(*p) for p in face]
        lines.append("vn {:.4f} {:.4f} {:.4f}".format(*(v / length for v in normal)))
        for i in range(1, len(face) - 1):
            corners = (count + 1, count + 1 + i, count + 2 + i)
            lines.append("f " + " ".join(f"{c}//{number}" for c in corners))
        count += len(face)
    (OUT / f"{name}.obj").write_text("\n".join(lines) + "\n")


def main() -> None:
    for name, faces in PARTS.items():
        write(f"hand_{name}", faces)


if __name__ == "__main__":
    main()
