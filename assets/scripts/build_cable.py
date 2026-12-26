"""Generate the cable along the arm: python3 build_cable.py

One piece per link, in the frame of that link (see rover_description/urdf/arm.xacro), all in the
plane y = 0 on the back of the arm, where the joints do not fold. A piece ends inside the housing of
the next joint, so that nothing has to stretch when the joint turns. Visual only.
"""

import math
from pathlib import Path

OUT = Path(__file__).resolve().parents[2] / "src/rover_description/meshes"
RADIUS = 0.0052
ROUND, FINE = 10, 6  # corners of the cross section, sections between two points

# (x, z) in metres; x is negative, behind the arm.
PIECES = {
    "column": [(-0.052, -0.155), (-0.040, -0.128), (-0.0305, -0.095), (-0.0305, -0.045),
               (-0.034, -0.006)],
    "upper": [(-0.028, 0.004), (-0.056, 0.026), (-0.040, 0.078), (-0.0365, 0.13),
              (-0.0365, 0.25), (-0.040, 0.305), (-0.054, 0.348), (-0.024, 0.374)],
    "forearm": [(-0.022, 0.004), (-0.049, 0.026), (-0.036, 0.062), (-0.0335, 0.10),
                (-0.0335, 0.15), (-0.024, 0.186)],
    "roll": [(-0.022, 0.002), (-0.0295, 0.022), (-0.0295, 0.095), (-0.043, 0.138),
             (-0.016, 0.166)],
    "wrist": [(-0.016, 0.002), (-0.042, 0.020), (-0.041, 0.044), (-0.032, 0.068)],
}  # fmt: skip


def curve(points):
    """Catmull-Rom through all the points."""
    ends = [points[0], *points, points[-1]]
    result = []
    for a, b, c, d in zip(ends, ends[1:], ends[2:], ends[3:], strict=False):
        for k in range(FINE):
            t = k / FINE
            result.append(tuple(
                0.5 * (2 * q + (r - p) * t + (2 * p - 5 * q + 4 * r - s) * t**2
                       + (3 * q - p - 3 * r + s) * t**3)
                for p, q, r, s in zip(a, b, c, d, strict=True)
            ))  # fmt: skip
    return [*result, points[-1]]


def write(path: Path, points) -> None:
    line = curve(points)
    vertices, normals, faces = [], [], []
    for i, (x, z) in enumerate(line):
        (x0, z0), (x1, z1) = line[max(i - 1, 0)], line[min(i + 1, len(line) - 1)]
        length = math.hypot(x1 - x0, z1 - z0)
        across = ((z1 - z0) / length, -(x1 - x0) / length)
        for k in range(ROUND):
            a = math.tau * k / ROUND
            n = (across[0] * math.cos(a), math.sin(a), across[1] * math.cos(a))
            normals.append(n)
            vertices.append((x + RADIUS * n[0], RADIUS * n[1], z + RADIUS * n[2]))
    for i in range(len(line) - 1):
        for k in range(ROUND):
            a, b = i * ROUND + k + 1, i * ROUND + (k + 1) % ROUND + 1
            faces += [(a, b, b + ROUND), (a, b + ROUND, a + ROUND)]
    text = [f"# {path.name}, made by assets/scripts/build_cable.py"]
    text += ["v {:.5f} {:.5f} {:.5f}".format(*v) for v in vertices]
    text += ["vn {:.4f} {:.4f} {:.4f}".format(*n) for n in normals]
    text += ["f " + " ".join(f"{i}//{i}" for i in face) for face in faces]
    path.write_text("\n".join(text) + "\n")


def main() -> None:
    for name, points in PIECES.items():
        write(OUT / f"arm_cable_{name}.obj", points)


if __name__ == "__main__":
    main()
