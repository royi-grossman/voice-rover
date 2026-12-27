"""Generate the housing, jaws and rubber pads of the gripper: python3 build_gripper.py

Frames are those of the links in rover_description/urdf/arm.xacro: the housing and the rail belong
to arm_tool_link, the jaw and the pad to the left finger; `right` files are mirrored. z points
out of the hand. Visual only: the collision shapes stay the plain boxes of the xacro.
"""

import itertools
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


def wedge(x, foot, tip):
    """A triangular rib: the corners (y, z) of the triangle, between two values of x."""
    near, far = ([(v, *p) for p in (*foot, tip)] for v in x)
    sides = [[near[i], near[(i + 1) % 3], far[(i + 1) % 3], far[i]] for i in range(3)]
    return convex([near, far, *sides])


LENGTH = 0.087  # of the fingers, as their collision shape; a test compares them

PARTS = {
    # A slim cover over the motor, wider towards the rail.
    "housing": block((-0.040, 0.040), (-0.066, 0.066), (0.005, 0.0235), 0.004, (0.62, 0.66)),
    # The rail the jaws slide on, as wide as the box and flush with its lid.
    "rail": [
        *block((-0.0405, 0.0405), (-0.0775, 0.0775), (0.0225, 0.035), 0.002),
        *block((-0.043, 0.043), (-0.0775, -0.0715), (0.0215, 0.035), 0.0015),
        *block((-0.043, 0.043), (0.0715, 0.0775), (0.0215, 0.035), 0.0015),
    ],
    "jaw": [
        *block((-0.0445, 0.0445), (0.0040, 0.0165), (-0.0115, -0.0005), 0.0015),  # the slide
        *block((-0.021, 0.021), (0.0060, 0.0120), (-0.0010, LENGTH), 0.0015),
        *wedge((-0.0165, -0.0115), ((0.0115, -0.001), (0.0215, -0.001)), (0.0115, 0.056)),
        *wedge((0.0115, 0.0165), ((0.0115, -0.001), (0.0215, -0.001)), (0.0115, 0.056)),
    ],
    "pad": [
        *block((-0.025, 0.025), (0.0018, 0.0068), (0.012, LENGTH), 0.0012),
        *(face for i in range(10)
          for face in block((-0.025, 0.025), (0.0, 0.0030),
                            (0.0135 + 0.0074 * i, 0.0185 + 0.0074 * i), 0.0008)),
    ],
}  # fmt: skip


def write(name: str, faces) -> None:
    lines, count = [f"# {name}, made by assets/scripts/build_gripper.py"], 0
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
    for name in ("housing", "rail"):
        write(f"gripper_{name}", PARTS[name])
    for name in ("jaw", "pad"):
        write(f"gripper_{name}_left", PARTS[name])
        mirrored = [[(x, -y, z) for x, y, z in reversed(face)] for face in PARTS[name]]
        write(f"gripper_{name}_right", mirrored)


if __name__ == "__main__":
    main()
