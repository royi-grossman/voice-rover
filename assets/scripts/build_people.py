"""Convert the standing person of Gazebo Fuel (CC0, MakeHuman) and dress it for work.

usage: blender -b -P build_people.py -- <download dir>

Result: 1.78 m tall, feet on z = 0, facing +x, with a hi-vis vest and a hard hat.
build_walker.py cuts it into the parts that walk and dresses them again.
"""

import math
import sys
from pathlib import Path

import bmesh
import bpy
from mathutils import Matrix, Vector

sys.path.insert(0, str(Path(__file__).parent))
import lib  # noqa: E402

SOURCES = Path(sys.argv[sys.argv.index("--") + 1])


def materials():
    return {
        "Body": lib.material("person_skin", "person_skin", rough=0.55),
        "jeans01": lib.material("person_jeans", "person_jeans", "person_jeans_normal", rough=0.85),
        "tshirt02": lib.material("person_shirt", "person_shirt", "person_shirt_normal", rough=0.85),
        "mhair02": lib.material("person_hair", "person_hair", rough=0.6),
        "Low-Poly": lib.material("person_eye", "person_eye", rough=0.15),
    }


def vest(shirt):
    """A hi-vis vest with two reflective bands, grown out of the T-shirt's torso faces."""
    orange = lib.flat(
        "hivis", (0.93, 0.95, 0.08), 0.65, emit=(0.35, 0.38, 0.02), emit_strength=0.35
    )
    silver = lib.flat(
        "reflective", (0.82, 0.84, 0.86), 0.2, 0.7, emit=(0.3, 0.3, 0.3), emit_strength=0.4
    )
    bm = bmesh.new()
    bm.from_mesh(shirt.data)
    bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-4)
    geom = lambda: list(bm.verts) + list(bm.edges) + list(bm.faces)  # noqa: E731
    bands = (1.07, 1.12, 1.17, 1.23, 1.28, 1.47)
    for z in bands:
        bmesh.ops.bisect_plane(bm, geom=geom(), plane_co=(0, 0, z), plane_no=(0, 0, 1))
    for y in (-0.165, 0.165):
        bmesh.ops.bisect_plane(bm, geom=geom(), plane_co=(0, y, 0), plane_no=(0, 1, 0))
    for side in (-1, 1):  # clean edges for the V neck
        bmesh.ops.bisect_plane(bm, geom=geom(), plane_co=(0, 0, 1.36), plane_no=(0, side, -0.65))
    bm.normal_update()

    def outside(face):
        c = face.calc_center_median()
        neck = c.z > 1.36 and c.x > 0 and abs(c.y) < (c.z - 1.36) * 0.65
        return c.z < bands[0] or c.z > bands[-1] or abs(c.y) > 0.165 or neck

    bmesh.ops.delete(bm, geom=[f for f in bm.faces if outside(f)], context="FACES")
    bm.normal_update()
    for v in bm.verts:
        v.co += v.normal * 0.027
    shirt_copy = bpy.data.meshes.new("vest")
    for face in bm.faces:
        z = face.calc_center_median().z
        face.material_index = int(bands[1] < z < bands[2] or bands[3] < z < bands[4])
        face.smooth = True
    bm.to_mesh(shirt_copy)
    bm.free()
    shirt_copy.materials.clear()
    shirt_copy.materials.append(orange)
    shirt_copy.materials.append(silver)
    obj = bpy.data.objects.new("vest", shirt_copy)
    bpy.context.scene.collection.objects.link(obj)


def hard_hat(head_top, center_x, center_y):
    shell = lib.flat("helmet", (0.95, 0.95, 0.93), 0.25)
    bm = bmesh.new()
    bmesh.ops.create_uvsphere(bm, u_segments=20, v_segments=12, radius=1.0)
    bmesh.ops.bisect_plane(
        bm,
        geom=list(bm.verts) + list(bm.edges) + list(bm.faces),
        plane_co=(0, 0, -0.05),
        plane_no=(0, 0, 1),
        clear_inner=True,
    )
    bm.transform(Matrix.Diagonal((0.122, 0.104, 0.092, 1)))
    bm.normal_update()
    lib.box_uv(bm, bm.faces, 1.0)
    z = head_top - 0.072
    lib.place(lib.finish(bm, shell), (center_x, center_y, z))
    lib.cylinder(0.127, 0.007, (center_x + 0.012, center_y, z), shell, segments=24)


def boots(meshes):
    """The source people are barefoot: a safety boot is the inflated convex hull of each foot."""
    leather = lib.flat("boot", (0.16, 0.11, 0.07), 0.6)
    sole = lib.flat("boot_sole", (0.035, 0.035, 0.035), 0.85)
    body = next(o for o in meshes if "Body" in o.name)
    feet = [v.co.copy() for v in body.data.vertices if v.co.z < 0.125]
    middle = sum(p.y for p in feet) / len(feet)
    for side in (-1, 1):
        points = [p for p in feet if (p.y - middle) * side > 0]
        centre = sum(points, Vector()) / len(points)
        bm = bmesh.new()
        for p in points:
            out = p - centre
            out.z = 0
            bm.verts.new(p + out.normalized() * 0.012 + Vector((0, 0, 0.006)))
        hull = bmesh.ops.convex_hull(bm, input=bm.verts)
        bmesh.ops.delete(
            bm,
            geom=[v for v in hull["geom_interior"] if isinstance(v, bmesh.types.BMVert)],
            context="VERTS",
        )
        bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
        low = min(v.co.z for v in bm.verts)
        bm.normal_update()
        lib.box_uv(bm, bm.faces, 1.0)
        boot = lib.finish(bm, leather, "boot")
        boot.data.materials.append(sole)
        for poly in boot.data.polygons:
            poly.material_index = int(poly.center.z < low + 0.028)
    # Bare toes must not poke through: pull the foot skin inwards.
    for v in body.data.vertices:
        if v.co.z < 0.11:
            side = 1 if v.co.y > middle else -1
            points = [p for p in feet if (p.y - middle) * side > 0]
            centre = sum(points, Vector()) / len(points)
            v.co.xy = v.co.xy.lerp(centre.xy, 0.15)


def person(folder, name):
    lib.reset()
    mats = materials()
    dae = next((SOURCES / folder / "meshes").glob("*.dae"))
    bpy.ops.wm.collada_import(filepath=str(dae))
    meshes = []
    for obj in list(bpy.context.scene.objects):
        key = next((k for k in mats if obj.type == "MESH" and k in obj.name), None)
        if key is None:
            bpy.data.objects.remove(obj)
            continue
        world = obj.matrix_world.copy()
        obj.parent = None
        obj.modifiers.clear()
        obj.data.transform(Matrix.Rotation(math.pi / 2, 4, "Z") @ world)
        obj.matrix_world = Matrix.Identity(4)
        obj.data.materials.clear()
        obj.data.materials.append(mats[key])
        for poly in obj.data.polygons:
            poly.material_index = 0
        obj.data.uv_layers[0].name = "UVMap"
        meshes.append(obj)
    points = [v.co for o in meshes for v in o.data.vertices]
    low = min(p.z for p in points)
    height = max(p.z for p in points) - low
    scale = 1.82 / height
    head = [p for p in points if p.z > low + height - 0.18]
    middle = sum(head, Vector()) / len(head)
    move = Matrix.Scale(scale, 4) @ Matrix.Translation((-middle.x * 0.5, -middle.y, -low))
    for obj in meshes:
        obj.data.transform(move)
    shirt = next(o for o in meshes if "tshirt" in o.name)
    vest(shirt)
    boots(meshes)
    top = max(v.co.z for o in meshes for v in o.data.vertices)
    head = [v.co for o in meshes for v in o.data.vertices if v.co.z > top - 0.12]
    xs, ys = [p.x for p in head], [p.y for p in head]
    hard_hat(top, (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2)
    lib.export(name)


person("Standing", "person_standing")
