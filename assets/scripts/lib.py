"""Small bmesh toolkit shared by the asset generators (Blender 4.2). Units are metres, z is up."""

import math
from pathlib import Path

import bpy  # isort: skip  (first, or the bpy package has no bmesh yet)
import bmesh
from mathutils import Matrix, Vector

REPO = Path(__file__).resolve().parents[2]
TEXTURES = REPO / "src/rover_gazebo/models/textures"
MESHES = REPO / "src/rover_gazebo/models/meshes"
ROBOT_MESHES = REPO / "src/rover_description/meshes"

# Metres covered by one repeat of each textured material.
TILE = {
    "floor": 4.0,
    "wall": 2.0,
    "cladding": 1.6,
    "brushed": 0.6,
    "wood": 1.1,
    "rubber": 0.3,
    "paint": 0.8,
    "marking": 0.8,
}

_materials = {}


def reset():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    _materials.clear()


def _texture(tree, path, data=False):
    node = tree.nodes.new("ShaderNodeTexImage")
    node.image = bpy.data.images.load(str(path), check_existing=True)
    if data:
        node.image.colorspace_settings.name = "Non-Color"
    return node


def material(
    name,
    albedo=None,
    normal=None,
    orm=None,
    color=(1, 1, 1),
    rough=0.6,
    metal=0.0,
    emit=None,
    emit_strength=1.0,
    alpha=1.0,
    tile=1.0,
    directory=TEXTURES,
):
    """A metallic-roughness material that survives the glTF export. Cached by name."""
    if name in _materials:
        return _materials[name]
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    mat["tile"] = tile
    tree = mat.node_tree
    bsdf = tree.nodes["Principled BSDF"]
    bsdf.inputs["Base Color"].default_value = (*(srgb(c) for c in color), 1)
    bsdf.inputs["Roughness"].default_value = rough
    bsdf.inputs["Metallic"].default_value = metal
    if albedo:
        node = _texture(tree, directory / f"{albedo}.jpg")
        tree.links.new(node.outputs["Color"], bsdf.inputs["Base Color"])
    if normal:
        node = _texture(tree, directory / f"{normal}.jpg", data=True)
        bump = tree.nodes.new("ShaderNodeNormalMap")
        tree.links.new(node.outputs["Color"], bump.inputs["Color"])
        tree.links.new(bump.outputs["Normal"], bsdf.inputs["Normal"])
    if orm:
        node = _texture(tree, directory / f"{orm}.jpg", data=True)
        split = tree.nodes.new("ShaderNodeSeparateColor")
        tree.links.new(node.outputs["Color"], split.inputs["Color"])
        tree.links.new(split.outputs["Green"], bsdf.inputs["Roughness"])
        tree.links.new(split.outputs["Blue"], bsdf.inputs["Metallic"])
    if emit:
        bsdf.inputs["Emission Color"].default_value = (*(srgb(c) for c in emit), 1)
        bsdf.inputs["Emission Strength"].default_value = emit_strength
    if alpha < 1.0:
        bsdf.inputs["Alpha"].default_value = alpha
        mat.surface_render_method = "BLENDED"
    mat.use_backface_culling = alpha < 1.0
    _materials[name] = mat
    return mat


def srgb(c):
    """Colours in the scripts are written as sRGB; Blender wants linear."""
    return c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4


def surface(name, **extra):
    """A material from the <name>_albedo/normal/orm texture triple."""
    return material(
        name, f"{name}_albedo", f"{name}_normal", f"{name}_orm", tile=TILE.get(name, 1.0), **extra
    )


def paint(colour):
    return material(
        f"paint_{colour}", f"paint_{colour}", "paint_normal", "paint_orm", tile=TILE["paint"]
    )


def flat(name, color, rough=0.5, metal=0.0, **extra):
    return material(name, color=color, rough=rough, metal=metal, **extra)


def box_uv(bm, faces, tile):
    """Project each face along its dominant axis, one texture repeat per `tile` metres."""
    uv = bm.loops.layers.uv.verify()
    for face in faces:
        n = face.normal
        axis = max(range(3), key=lambda i: abs(n[i]))
        u_axis, v_axis = ((1, 2), (0, 2), (0, 1))[axis]
        for loop in face.loops:
            co = loop.vert.co
            loop[uv].uv = (co[u_axis] / tile, co[v_axis] / tile)


def atlas_uv(bm, size):
    """Carton atlas: 3 x 2 cells holding +X, -X, +Y, -Y, top, bottom."""
    uv = bm.loops.layers.uv.verify()
    for face in bm.faces:
        n = face.normal
        axis = max(range(3), key=lambda i: abs(n[i]))
        cell = axis * 2 + (0 if n[axis] > 0 else 1)
        for loop in face.loops:
            co = loop.vert.co
            p = [co[i] / size[i] + 0.5 for i in range(3)]
            u, v = (
                (p[1], p[2]),
                (1 - p[1], p[2]),
                (1 - p[0], p[2]),
                (p[0], p[2]),
                (p[0], p[1]),
                (p[0], 1 - p[1]),
            )[cell]
            u, v = min(max(u, 0.005), 0.995), min(max(v, 0.005), 0.995)
            loop[uv].uv = ((cell % 3 + u) / 3, 1 - (cell // 3 + 1 - v) / 2)


def finish(bm, mat, name="part", smooth=True):
    mesh = bpy.data.meshes.new(name)
    if smooth:
        for face in bm.faces:
            face.smooth = True
        for edge in bm.edges:
            if len(edge.link_faces) != 2 or edge.calc_face_angle(3.14) > math.radians(50):
                edge.smooth = False
    bm.to_mesh(mesh)
    bm.free()
    mesh.materials.append(mat)
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.scene.collection.objects.link(obj)
    return obj


def place(obj, center=(0, 0, 0), rot=(0, 0, 0)):
    obj.location = center
    obj.rotation_euler = rot
    return obj


def box(size, center, mat, bevel=0.004, rot=(0, 0, 0), atlas=False, segments=1):
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1.0, matrix=Matrix.Diagonal((*size, 1.0)))
    if bevel:
        bevel = min(bevel, min(size) * 0.3)
        bmesh.ops.bevel(
            bm, geom=list(bm.edges), offset=bevel, segments=segments, profile=0.5, affect="EDGES"
        )
    bm.normal_update()
    if atlas:
        atlas_uv(bm, size)
    else:
        box_uv(bm, bm.faces, mat.get("tile", 1.0))
    return place(finish(bm, mat), center, rot)


def cylinder(radius, length, center, mat, axis="z", segments=20, bevel=0.0, radius2=None):
    bm = bmesh.new()
    bmesh.ops.create_cone(
        bm,
        cap_ends=True,
        segments=segments,
        radius1=radius,
        radius2=radius if radius2 is None else radius2,
        depth=length,
    )
    if bevel:
        rims = [e for e in bm.edges if len(e.link_faces) == 2 and e.calc_face_angle(0) > 1.0]
        bmesh.ops.bevel(bm, geom=rims, offset=bevel, segments=1, profile=0.5, affect="EDGES")
    rot = {"z": (0, 0, 0), "x": (0, math.pi / 2, 0), "y": (-math.pi / 2, 0, 0)}[axis]
    bm.transform(Matrix.Rotation(rot[0], 4, "X") @ Matrix.Rotation(rot[1], 4, "Y"))
    bm.normal_update()
    box_uv(bm, bm.faces, mat.get("tile", 1.0))
    return place(finish(bm, mat), center)


def beam(a, b, width, mat, height=None):
    """A square bar from point a to point b."""
    a, b = Vector(a), Vector(b)
    d = b - a
    obj = box((d.length, width, height or width), (a + b) / 2, mat, bevel=0)
    obj.rotation_euler = d.to_track_quat("X", "Z").to_euler()
    return obj


def polygon(points, mat, uvs=None, smooth=False):
    """One flat face from 3D points (counter-clockwise seen from the front)."""
    bm = bmesh.new()
    face = bm.faces.new([bm.verts.new(p) for p in points])
    bm.normal_update()
    if uvs:
        layer = bm.loops.layers.uv.verify()
        for loop, uv in zip(face.loops, uvs, strict=True):
            loop[layer].uv = uv
    else:
        box_uv(bm, bm.faces, mat.get("tile", 1.0))
    return finish(bm, mat, smooth=smooth)


def decal(width, height, center, mat, facing="+x"):
    """An upright rectangle showing a whole texture, readable from the `facing` side."""
    w, h = width / 2, height / 2
    right = {"+x": (0, 1, 0), "-x": (0, -1, 0), "+y": (-1, 0, 0), "-y": (1, 0, 0), "+z": (1, 0, 0)}[
        facing
    ]
    up = (0, 1, 0) if facing == "+z" else (0, 0, 1)
    c, r, u = Vector(center), Vector(right), Vector(up)
    points = [c - r * w - u * h, c + r * w - u * h, c + r * w + u * h, c - r * w + u * h]
    return polygon(points, mat, uvs=[(0, 0), (1, 0), (1, 1), (0, 1)])


def prism(outline, z0, z1, mat, bevel=0.0, segments=2, taper=0.0):
    """Extrude a counter-clockwise (x, y) outline; `taper` pulls the top ring inwards."""
    bm = bmesh.new()
    low = [bm.verts.new((x, y, z0)) for x, y in outline]
    cx = sum(x for x, _ in outline) / len(outline)
    cy = sum(y for _, y in outline) / len(outline)
    high = []
    for x, y in outline:
        d = math.hypot(x - cx, y - cy)
        k = 1 - taper / d if d else 1
        high.append(bm.verts.new((cx + (x - cx) * k, cy + (y - cy) * k, z1)))
    n = len(outline)
    bm.faces.new(list(reversed(low)))
    top = bm.faces.new(high)
    for i in range(n):
        bm.faces.new((low[i], low[(i + 1) % n], high[(i + 1) % n], high[i]))
    if bevel:
        edges = list(top.edges)
        bmesh.ops.bevel(
            bm, geom=edges, offset=bevel, segments=segments, profile=0.5, affect="EDGES"
        )
    bm.normal_update()
    box_uv(bm, bm.faces, mat.get("tile", 1.0))
    return finish(bm, mat)


def rounded_rect(length, width, radius, steps=6, cx=0.0, cy=0.0):
    points = []
    for quadrant, (sx, sy) in enumerate(((1, 1), (-1, 1), (-1, -1), (1, -1))):
        ox, oy = cx + sx * (length / 2 - radius), cy + sy * (width / 2 - radius)
        for i in range(steps + 1):
            a = math.pi / 2 * (quadrant + i / steps)
            points.append((ox + radius * math.cos(a), oy + radius * math.sin(a)))
    return points


def join(objects, name):
    bpy.ops.object.select_all(action="DESELECT")
    for obj in objects:
        obj.select_set(True)
    bpy.context.view_layer.objects.active = objects[0]
    bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)
    if len(objects) > 1:
        bpy.ops.object.join()
    obj = bpy.context.view_layer.objects.active
    obj.name = obj.data.name = name
    return obj


def triangles(obj):
    obj.data.calc_loop_triangles()
    return len(obj.data.loop_triangles)


def export(name, directory=MESHES, embed=False):
    """Join everything in the scene into one mesh with its origin kept, and write it.

    The data stays z-up (export_yup=False): Gazebo applies no axis conversion to glTF.
    """
    obj = join([o for o in bpy.context.scene.collection.objects if o.type == "MESH"], name)
    directory.mkdir(parents=True, exist_ok=True)
    options = dict(
        export_yup=False,
        use_selection=True,
        export_animations=False,
        export_skins=False,
        export_morph=False,
    )
    if embed:
        bpy.ops.export_scene.gltf(
            filepath=str(directory / f"{name}.glb"),
            export_format="GLB",
            export_image_format="AUTO",
            **options,
        )
    else:
        bpy.ops.export_scene.gltf(
            filepath=str(directory / f"{name}.gltf"),
            export_format="GLTF_SEPARATE",
            export_keep_originals=True,
            **options,
        )
    count = triangles(obj)
    print(f"ASSET {name} {count}")
    return count
