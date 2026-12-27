"""Preview the exported meshes (this also proves the glTF files load on their own).

usage: blender -b -P render.py -- <out dir> <what> [what ...]
  what: sheet | beauty | aisle | robot
The sheet needs <out dir>/thumbs; compose it with sheet.py afterwards. Sign textures are read
from <out dir>/signs (written by sheet.py signs) when present.
"""

import json
import math
import sys
from pathlib import Path

import bpy
from mathutils import Matrix, Vector

sys.path.insert(0, str(Path(__file__).parent))
import lib  # noqa: E402

ARGS = sys.argv[sys.argv.index("--") + 1 :]
OUT = Path(ARGS[0]).resolve()
CACHE = {}


def load(name):
    """Import one asset and return its mesh data, back in the z-up axes it was exported with."""
    if name not in CACHE:
        robot = lib.ROBOT_MESHES / f"{name}.glb"
        path = robot if robot.exists() else lib.MESHES / f"{name}.gltf"
        before = set(bpy.data.objects)
        bpy.ops.import_scene.gltf(filepath=str(path))
        new = [o for o in set(bpy.data.objects) - before]
        mesh = next(o for o in new if o.type == "MESH")
        mesh.data.transform(Matrix.Rotation(-math.pi / 2, 4, "X") @ mesh.matrix_world)
        CACHE[name] = mesh.data
        for obj in new:
            bpy.data.objects.remove(obj)
    return CACHE[name]


def add(name, xyz=(0, 0, 0), yaw=0.0, pitch=0.0):
    obj = bpy.data.objects.new(name, load(name))
    bpy.context.scene.collection.objects.link(obj)
    obj.location = xyz
    obj.rotation_euler = (0, pitch, yaw)
    return obj


def rover(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    for name, (dx, dy, z), pitch in (
        ("body", (0, 0, 0.075), 0),
        ("wheel", (0, 0.205, 0.075), 0),
        ("wheel", (0, -0.205, 0.075), 0),
        *(("caster", (cx, cy, 0.03), 0) for cx in (-0.22, 0.22) for cy in (-0.14, 0.14)),
        ("lidar", (0.235, 0.18, 0.26), 0),
        ("lidar", (-0.235, -0.18, 0.26), 0),
        ("mast", (0.025, -0.18, 0.335), 0),
        ("camera", (0.085, -0.18, 1.15), math.radians(20)),
    ):
        add(name, (x + c * dx - s * dy, y + s * dx + c * dy, z), yaw, pitch)


def sign_plates():
    """The tag plates exactly as world_gen.py builds them, for the preview only."""
    import yaml_lite

    for sign in yaml_lite.signs():
        x, y, yaw = sign["pose"]
        texture = OUT / "signs" / f"sign_{sign['id']}.png"
        if not texture.exists():
            continue
        white = lib.flat("plate", (0.9, 0.9, 0.9), 0.9)
        lib.place(lib.box((0.02, 0.40, 0.52), (0, 0, 0), white, bevel=0), (x, y, 0.5), (0, 0, yaw))
        face = (
            lib.material(f"sign_{sign['id']}", f"signs/sign_{sign['id']}", rough=1.0, directory=OUT)
            if (OUT / "signs" / f"sign_{sign['id']}.jpg").exists()
            else None
        )
        if face:
            for a in (yaw, yaw + math.pi):
                quad = lib.decal(0.40, 0.52, (0, 0, 0), face, "+x")
                lib.place(quad, (x + 0.011 * math.cos(a), y + 0.011 * math.sin(a), 0.5), (0, 0, a))


def camera(location, target, lens=35):
    data = bpy.data.cameras.new("camera")
    data.lens = lens
    obj = bpy.data.objects.new("camera", data)
    bpy.context.scene.collection.objects.link(obj)
    obj.location = location
    obj.rotation_euler = (Vector(target) - Vector(location)).to_track_quat("-Z", "Y").to_euler()
    bpy.context.scene.camera = obj
    return obj


def light(kind, location, energy, size=1.0, color=(1, 1, 1), rotation=(0, 0, 0), shadow=True):
    data = bpy.data.lights.new("light", kind)
    data.energy, data.color = energy, color
    data.use_shadow = shadow
    if kind == "AREA":
        data.size = size
    if kind == "SUN":
        data.angle = math.radians(25)
    obj = bpy.data.objects.new("light", data)
    bpy.context.scene.collection.objects.link(obj)
    obj.location, obj.rotation_euler = location, rotation
    return obj


def engine(width, height, samples, world, strength):
    scene = bpy.context.scene
    scene.render.engine = "BLENDER_EEVEE_NEXT"
    scene.eevee.taa_render_samples = samples
    scene.eevee.use_raytracing = True
    scene.eevee.use_shadows = True
    scene.render.resolution_x, scene.render.resolution_y = width, height
    scene.view_settings.view_transform = "AgX"
    scene.view_settings.look = "AgX - Medium High Contrast"
    scene.world = bpy.data.worlds.new("world")
    scene.world.use_nodes = True
    background = scene.world.node_tree.nodes["Background"]
    background.inputs["Color"].default_value = (*world, 1)
    background.inputs["Strength"].default_value = strength


def render(path):
    bpy.context.scene.render.filepath = str(path)
    bpy.ops.render.render(write_still=True)


def warehouse(robot_pose):
    lib.reset()
    CACHE.clear()
    data = json.loads((lib.REPO / "src/rover_gazebo/config/placements.json").read_text())
    add("floor")
    add("floor_marking_white")
    add("floor_marking_yellow")
    total = 0
    for item in data["instances"]:
        add(item["model"], item["xyz"], item["yaw"])
    rover(*robot_pose)
    sign_plates()
    for obj in bpy.context.scene.collection.objects:
        if obj.type == "MESH":
            total += lib.triangles(obj)
    print(f"SCENE_TRIANGLES {total}")
    engine(1600, 900, 40, (0.32, 0.36, 0.42), 0.7)
    for x in (-9.0, -3.0, 3.0, 9.0):
        for y in (-4.6, 0.0, 4.6):
            light("AREA", (x, y, 4.05), 85, 0.5, (1.0, 0.95, 0.88))
    light(
        "SUN",
        (0, 0, 8),
        0.7,
        color=(0.9, 0.94, 1.0),
        rotation=(math.radians(35), math.radians(-25), 0),
        shadow=False,
    )


def sheet():
    names = sorted(p.stem for p in lib.MESHES.glob("*.gltf") if not p.stem.startswith("floor"))
    for name in names + ["rover"]:
        lib.reset()
        CACHE.clear()
        if name == "rover":
            rover(0, 0, 0)
        else:
            add(name)
        bpy.context.view_layer.update()
        corners = [
            o.matrix_world @ Vector(c)
            for o in bpy.context.scene.collection.objects
            for c in o.bound_box
        ]
        low = Vector([min(c[i] for c in corners) for i in range(3)])
        high = Vector([max(c[i] for c in corners) for i in range(3)])
        centre, radius = (low + high) / 2, (high - low).length / 2
        engine(400, 400, 12, (0.55, 0.57, 0.6), 0.9)
        view = Vector((1.0, -0.85, 0.6)).normalized()
        camera(centre + view * radius * 3.4, centre, 60)
        light("SUN", (0, 0, 5), 3.0, rotation=(math.radians(40), 0, math.radians(35)))
        render(OUT / "thumbs" / f"{name}.png")


for what in ARGS[1:]:
    if what == "sheet":
        sheet()
    elif what == "beauty":
        warehouse((0.55, -3.0, math.radians(75)))
        add("person_standing", (0.45, -0.4, 0), math.radians(-90))
        camera((2.35, -5.4, 1.35), (-0.9, -0.3, 0.45), 28)
        render(OUT / "beauty.png")
    elif what == "aisle":
        warehouse((0.5, -0.5, math.radians(-90)))
        camera((1.15, -3.0, 0.75), (0.35, 0.4, 0.45), 28)
        render(OUT / "aisle.png")
    elif what == "robot":
        warehouse((0.5, -3.3, math.radians(-4)))
        camera((1.55, -4.35, 0.62), (0.5, -3.3, 0.13), 55)
        render(OUT / "robot.png")
