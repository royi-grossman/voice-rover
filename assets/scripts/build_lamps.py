"""Generate the lamps of the detailed robot as bands that follow its body: python3 build_lamps.py

In the frame of base_link. The body (build_robot.py) has a recessed light strip all round between
shell and deck: the status lights lie in it, a hair in front, the headlamps on the front corners.
"""

import math
from pathlib import Path

OUT = Path(__file__).resolve().parents[2] / "src/rover_description/meshes"
AXLE = 0.075


def outline(length, width, radius, steps=12):
    """Counter-clockwise from the middle of the front, as (x, y, outward normal), closed."""
    result = [(length / 2, 0.0, (1.0, 0.0))]
    for quadrant, (sx, sy) in enumerate(((1, 1), (-1, 1), (-1, -1), (1, -1))):
        ox, oy = sx * (length / 2 - radius), sy * (width / 2 - radius)
        for i in range(steps + 1):
            a = math.pi / 2 * (quadrant + i / steps)
            n = (math.cos(a), math.sin(a))
            result.append((ox + radius * n[0], oy + radius * n[1], n))
    return [*result, result[0]]


def band(shape, z, wanted):
    """The outer surface of the outline between two heights above the floor, where `wanted`."""
    pieces = []
    for a, b in zip(shape, shape[1:], strict=False):
        parts = max(1, round(math.dist(a[:2], b[:2]) / 0.01))
        cut = [
            tuple(p + (q - p) * i / parts for p, q in zip(a[:2], b[:2], strict=True))
            for i in range(parts + 1)
        ]
        normal = [
            tuple(p + (q - p) * i / parts for p, q in zip(a[2], b[2], strict=True))
            for i in range(parts + 1)
        ]
        for i in range(parts):
            (x0, y0), (x1, y1) = cut[i], cut[i + 1]
            if wanted((x0 + x1) / 2, (y0 + y1) / 2):
                pieces.append(((x0, y0, normal[i]), (x1, y1, normal[i + 1])))
    low, high = (v - AXLE for v in z)
    return [
        [(x0, y0, low, n0), (x1, y1, low, n1), (x1, y1, high, n1), (x0, y0, high, n0)]
        for (x0, y0, n0), (x1, y1, n1) in pieces
    ]


# The light strip of the body is 0.474 x 0.334 with a radius of 0.082, 0.155 to 0.164 is in view.
STRIP, STRIP_Z = outline(0.4775, 0.3375, 0.0837), (0.1552, 0.1638)
SHELL, HEAD_Z = outline(0.5020, 0.3620, 0.0960), (0.112, 0.126)
REAR, FRONT = -0.195, 0.205
LAMPS = {
    "status_left": band(STRIP, STRIP_Z, lambda x, y: y > 0 and REAR < x < FRONT),
    "status_right": band(STRIP, STRIP_Z, lambda x, y: y < 0 and REAR < x < FRONT),
    "status_rear": band(STRIP, STRIP_Z, lambda x, y: x < REAR),
    "headlamp_left": band(SHELL, HEAD_Z, lambda x, y: x > 0.2 and 0.095 < y < 0.150),
    "headlamp_right": band(SHELL, HEAD_Z, lambda x, y: x > 0.2 and -0.150 < y < -0.095),
}


def main() -> None:
    for name, faces in LAMPS.items():
        lines = [f"# {name}, made by assets/scripts/build_lamps.py"]
        for face in faces:
            for x, y, z, (nx, ny) in face:
                lines += [f"v {x:.5f} {y:.5f} {z:.5f}", f"vn {nx:.4f} {ny:.4f} 0"]
        for i in range(len(faces)):
            a, b, c, d = (4 * i + k for k in (1, 2, 3, 4))
            lines += [f"f {a}//{a} {b}//{b} {c}//{c}", f"f {a}//{a} {c}//{c} {d}//{d}"]
        (OUT / f"lamp_{name}.obj").write_text("\n".join(lines) + "\n")


if __name__ == "__main__":
    main()
