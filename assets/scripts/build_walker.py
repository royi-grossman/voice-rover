"""Cut the standing person into eleven parts that rover_gazebo/gait.py moves, and dress them again.

usage: blender -b -P build_walker.py      (or: python build_walker.py, with the bpy package)

Reads person_standing.gltf (build_people.py). Every part has its origin in its upper joint and the
axes of the standing figure. At the joints the cut ends in a dome, so a bent knee stays closed.
"""

import math
import sys
from pathlib import Path

import bpy  # isort: skip
import bmesh
from mathutils import Matrix, Vector

sys.path.insert(0, str(Path(__file__).parent))
import lib  # noqa: E402

sys.path.insert(0, str(lib.REPO / "src/rover_gazebo"))
from rover_gazebo import gait  # noqa: E402

VESTS = {"yellow": (0.80, 0.90, 0.10), "orange": (0.95, 0.38, 0.06)}
WAIST, SLEEVE = 0.84, 0.155


def everything(bm):
    return list(bm.verts) + list(bm.edges) + list(bm.faces)


def cut(bm, point, normal):
    """Remove what lies on the side the normal points to."""
    bmesh.ops.bisect_plane(
        bm, geom=everything(bm), plane_co=point, plane_no=normal, clear_outer=True, dist=1e-5
    )


def dome(bm, point, normal, depth, rings=4):
    """Close the cut with a dome that carries the texture on."""
    point, normal = Vector(point), Vector(normal).normalized()
    uv = bm.loops.layers.uv.verify()
    edges = [
        e
        for e in bm.edges
        if e.is_boundary and all(abs((v.co - point).dot(normal)) < 1e-4 for v in e.verts)
    ]
    if not edges:
        return
    origin = {v: v.co.copy() for e in edges for v in e.verts}
    centre = sum(origin.values(), Vector()) / len(origin)
    material = edges[0].link_faces[0].material_index
    # Texture coordinates belong to an edge, not to a point: a seam may run through the point.
    strip = []
    for e in edges:
        known = {loop.vert: loop[uv].uv.copy() for loop in e.link_faces[0].loops}
        strip.append([(v, known[v]) for v in e.verts])
    for n in range(1, rings + 1):
        angle = math.pi / 2 * n / rings
        new = {}
        for v, start in origin.items():
            co = centre + (start - centre) * max(0.02, math.cos(angle))
            new[v] = bm.verts.new(co + normal * depth * math.sin(angle))
        onward = Vector((0.0, 0.002))  # or the normal map would have no direction here
        for pair in strip:
            (a, at), (b, bt) = pair
            face = bm.faces.new((a, b, new[b], new[a]))
            face.material_index, face.smooth = material, True
            for corner, where in zip(face.loops, (at, bt, bt + onward, at + onward), strict=True):
                corner[uv].uv = where
            pair[:] = [(new[a], at + onward), (new[b], bt + onward)]
        origin = {new[v]: c for v, c in origin.items()}


class Source:
    def __init__(self):
        lib.reset()
        bpy.ops.import_scene.gltf(filepath=str(lib.MESHES / "person_standing.gltf"))
        obj = next(o for o in bpy.context.scene.objects if o.type == "MESH")
        # The file is z-up, the importer expects y-up and turned it.
        obj.data.transform(Matrix.Rotation(-math.pi / 2, 4, "X") @ obj.matrix_world)
        self.mesh = obj.data
        self.names = [m.name for m in obj.data.materials]
        bpy.data.objects.remove(obj)
        self.materials = {
            "skin": lib.material("person_skin", "person_skin", rough=0.55),
            "jeans": lib.material(
                "person_jeans", "person_jeans", "person_jeans_normal", rough=0.85
            ),
            "shirt": lib.material(
                "person_shirt", "person_shirt", "person_shirt_normal", rough=0.85
            ),
            "hair": lib.material("person_hair", "person_hair", rough=0.6),
            "eye": lib.material("person_eye", "person_eye", rough=0.15),
        }

    def take(self, name, keep=lambda c: True):
        """The faces of one material whose centre passes `keep`."""
        bm = bmesh.new()
        bm.from_mesh(self.mesh)
        index = self.names.index(f"person_{name}")
        gone = [
            f for f in bm.faces if f.material_index != index or not keep(f.calc_center_median())
        ]
        bmesh.ops.delete(bm, geom=gone, context="FACES")
        bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-4)
        for face in bm.faces:
            face.material_index = 0
        return bm


def helmet():
    """A safety helmet: shell with a ridge, a rim and a peak."""
    shell = lib.flat("helmet", (0.93, 0.93, 0.90), 0.3)
    bm = bmesh.new()
    centre, segments, rings = Vector((0.014, 0.0, 1.748)), 28, 8
    rows = []
    for j in range(rings + 1):
        angle = math.pi / 2 * j / rings
        row = []
        for i in range(segments):
            a = math.tau * i / segments
            c = max(0.02, math.cos(angle))
            p = Vector((0.127 * math.cos(a) * c, 0.105 * math.sin(a) * c, 0.105 * math.sin(angle)))
            if abs(p.y) < 0.02 and j > 1:
                p.z += 0.006
            row.append(bm.verts.new(centre + p))
        rows.append(row)
    rim = []
    for i in range(segments):
        a = math.tau * i / segments
        peak = 0.045 * max(0.0, math.cos(a)) ** 2
        p = Vector(((0.139 + peak) * math.cos(a), (0.116) * math.sin(a), -0.012 - peak * 0.35))
        rim.append(bm.verts.new(centre + p))
    rows.insert(0, rim)
    for low, high in zip(rows, rows[1:], strict=False):
        for i in range(segments):
            k = (i + 1) % segments
            bm.faces.new((low[i], low[k], high[k], high[i]))
    bm.normal_update()
    lib.box_uv(bm, bm.faces, 1.0)
    lib.finish(bm, shell, "helmet")


def vest(source, colour):
    """A hi-vis vest with reflective bands: the torso of the shirt, smoothed and grown."""
    cloth = lib.flat(f"vest_{colour}", VESTS[colour], 0.7)
    silver = lib.flat("reflective", (0.86, 0.87, 0.88), 0.35, 0.1)
    bm = source.take("shirt")
    bmesh.ops.subdivide_edges(bm, edges=bm.edges, cuts=1, use_grid_fill=True)
    for _ in range(12):
        bmesh.ops.smooth_vert(
            bm, verts=bm.verts, factor=0.5, use_axis_x=True, use_axis_y=True, use_axis_z=True
        )
    bm.normal_update()
    for v in bm.verts:
        v.co += v.normal * 0.02
    bands = (0.99, 1.045, 1.10, 1.155)
    for z in (0.925, *bands):
        bmesh.ops.bisect_plane(bm, geom=everything(bm), plane_co=(0, 0, z), plane_no=(0, 0, 1))
    for side in (-1, 1):
        for y in (0.055, 0.105, 0.158):
            bmesh.ops.bisect_plane(
                bm, geom=everything(bm), plane_co=(0, side * y, 0), plane_no=(0, 1, 0)
            )
        bmesh.ops.bisect_plane(
            bm, geom=everything(bm), plane_co=(0, 0, 1.30), plane_no=(0, side, -0.42)
        )

    def outside(c):
        neck = c.x > -0.02 and c.z > 1.30 and abs(c.y) < (c.z - 1.30) * 0.42
        return c.z < 0.925 or (abs(c.y) > 0.158 and c.z > 1.24) or neck or c.z > 1.525

    gone = [f for f in bm.faces if outside(f.calc_center_median())]
    bmesh.ops.delete(bm, geom=gone, context="FACES")
    for face in bm.faces:
        c = face.calc_center_median()
        braces = 0.055 < abs(c.y) < 0.105 and c.z > bands[3]
        around = bands[0] < c.z < bands[1] or bands[2] < c.z < bands[3]
        face.material_index = int(braces or around)
    obj = lib.finish(bm, cloth, "vest")
    obj.data.materials.append(silver)


def boot(sign):
    """A safety shoe around the ankle, sole on the floor."""
    leather = lib.flat("boot", (0.16, 0.11, 0.07), 0.55)
    rubber = lib.flat("boot_sole", (0.035, 0.035, 0.035), 0.85)
    floor = -float(gait.ANKLE[2])
    # x from the ankle, half width, height of the upper, shift of the middle outwards
    rows = (
        (-0.082, 0.012, 0.075, 0.0),
        (-0.076, 0.028, 0.105, 0.0),
        (-0.055, 0.037, 0.125, 0.0),
        (-0.02, 0.040, 0.135, 0.0),
        (0.03, 0.041, 0.125, 0.002),
        (0.07, 0.044, 0.098, 0.004),
        (0.11, 0.049, 0.078, 0.006),
        (0.15, 0.050, 0.068, 0.006),
        (0.18, 0.044, 0.062, 0.002),
        (0.20, 0.032, 0.052, -0.004),
        (0.21, 0.014, 0.040, -0.008),
    )
    for mat, low, high, wide in ((rubber, 0.0, 0.028, 0.004), (leather, 0.024, None, 0.0)):
        bm = bmesh.new()
        loops = []
        for x, half, top, shift in rows:
            top = high or top
            ring = []
            for k in range(13):
                a = math.pi * k / 12
                y = (half + wide) * math.copysign(abs(math.cos(a)) ** 0.6, math.cos(a))
                z = low + (top - low) * (math.sin(a) ** (0.25 if high else 0.75))
                z += 0.3 * max(0.0, x - gait.BALL)  # the toe is off the floor
                x_out = x + math.copysign(wide, x) * 0.5
                ring.append(bm.verts.new((x_out, sign * (shift + y), floor + z)))
            loops.append(ring)
        for a, b in zip(loops, loops[1:], strict=False):
            for k in range(12):
                bm.faces.new((a[k], a[k + 1], b[k + 1], b[k]))
            bm.faces.new((a[12], a[0], b[0], b[12]))
        bm.faces.new(loops[0])
        bm.faces.new(loops[-1])
        bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
        lib.box_uv(bm, bm.faces, 1.0)
        lib.finish(bm, mat, "boot")


def clear():
    for obj in list(bpy.context.scene.objects):
        bpy.data.objects.remove(obj)


def save(name, joint):
    for obj in bpy.context.scene.objects:
        obj.data.transform(Matrix.Translation(-Vector([float(v) for v in joint])))
    lib.export(f"walker_{name}")
    clear()


def finish(bm, mat):
    bm.normal_update()
    return lib.finish(bm, mat)


def torso(source, colour):
    m = source.materials
    jeans = source.take("jeans")
    cut(jeans, (0, 0, WAIST), (0, 0, -1))
    dome(jeans, (0, 0, WAIST), (0, 0, -1), 0.05)
    finish(jeans, m["jeans"])
    shirt = source.take("shirt")
    for side in (-1, 1):
        plane = dict(plane_co=(0, side * SLEEVE, 0), plane_no=(0, 1, 0))
        bmesh.ops.bisect_plane(shirt, geom=everything(shirt), **plane)

    def hidden(c):
        sleeve = abs(c.y) > SLEEVE and c.z > 1.2
        under = 0.97 < c.z < 1.2 and abs(c.y) < 0.12
        return sleeve or under

    gone = [f for f in shirt.faces if hidden(f.calc_center_median())]
    bmesh.ops.delete(shirt, geom=gone, context="FACES")
    for side in (-1, 1):  # nobody looks into the armholes
        dome(shirt, (0, side * SLEEVE, 0), (0, side, 0), 0.004, rings=2)
    finish(shirt, m["shirt"])
    finish(source.take("skin", lambda c: c.z > 1.46 and abs(c.y) < 0.13), m["skin"])
    finish(source.take("hair"), m["hair"])
    finish(source.take("eye"), m["eye"])
    helmet()
    vest(source, colour)
    save(f"torso_{colour}", (0, 0, gait.HIP[2]))


def limbs(source, side, sign):
    m = source.materials
    hip, knee = gait.side_of(gait.HIP, sign), gait.side_of(gait.KNEE, sign)
    elbow = gait.side_of(gait.ELBOW, sign)

    def leg():
        bm = source.take("jeans")
        cut(bm, (0, 0, 0), (0, -sign, 0))
        return bm

    thigh = leg()
    cut(thigh, (0, 0, hip[2]), (0, 0, 1))
    cut(thigh, (0, 0, knee[2]), (0, 0, -1))
    dome(thigh, (0, 0, hip[2]), (0, 0, 1), 0.07)
    dome(thigh, (0, 0, knee[2]), (0, 0, -1), 0.068)
    finish(thigh, m["jeans"])
    save(f"{side}_thigh", hip)

    shin = leg()
    cut(shin, (0, 0, knee[2]), (0, 0, 1))
    dome(shin, (0, 0, knee[2]), (0, 0, 1), 0.068)
    finish(shin, m["jeans"])
    save(f"{side}_shin", knee)

    boot(sign)
    save(f"{side}_foot", (0, 0, 0))

    sleeve = source.take("shirt")
    cut(sleeve, (0, sign * SLEEVE, 0), (0, -sign, 0))
    low = [f for f in sleeve.faces if f.calc_center_median().z < 1.2]
    bmesh.ops.delete(sleeve, geom=low, context="FACES")
    dome(sleeve, (0, sign * SLEEVE, 0), (0, -sign, 0), 0.05)
    finish(sleeve, m["shirt"])
    arm = source.take("skin", lambda c: c.y * sign > 0.14 and 1.0 < c.z < 1.36)
    cut(arm, (0, 0, elbow[2]), (0, 0, -1))
    dome(arm, (0, 0, elbow[2]), (0, 0, -1), 0.036)
    finish(arm, m["skin"])
    save(f"{side}_upper_arm", gait.side_of(gait.SHOULDER, sign))

    arm = source.take("skin", lambda c: c.y * sign > 0.14 and 0.5 < c.z < 1.25)
    cut(arm, (0, 0, elbow[2]), (0, 0, 1))
    dome(arm, (0, 0, elbow[2]), (0, 0, 1), 0.036)
    finish(arm, m["skin"])
    save(f"{side}_forearm", elbow)


def main():
    source = Source()
    for colour in VESTS:
        torso(source, colour)
    for side, sign in gait.SIDES.items():
        limbs(source, side, sign)


main()
