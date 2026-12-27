"""Bake the light of the lamps and skylights on the floor.

usage: blender -b -P bake_floor.py -- <out.npy> [samples]   (Blender 4.2 or bpy, CPU is enough)

Gazebo draws hard shadows of one light and has no ambient occlusion, so racks and pallets look as
if they float. The hall does not move, so its soft shadows are computed here once with ray tracing
and cost nothing at run time. The key light with the moving shadows is not in the picture:
scenery.py adds it live. floor_light.py turns the result into the texture. Run both again after
build_world.py or placements.py changed something on the floor.
"""

import json
import math
import sys
from pathlib import Path

import bpy
import numpy as np
from mathutils import Matrix

sys.path.insert(0, str(Path(__file__).parent))
import lib  # noqa: E402

PIXELS_PER_METRE = 40  # the shadows are soft; floor_light.py adds the fine detail
UNLIT = {"roof", "roof_purlin", "ceiling_truss"}


def load(name, cache):
    """The mesh of an asset without its textures: only its shape and rough colour matter."""
    if name not in cache:
        before = set(bpy.data.objects)
        bpy.ops.import_scene.gltf(filepath=str(lib.MESHES / f"{name}.gltf"))
        new = [o for o in set(bpy.data.objects) - before]
        mesh = next(o for o in new if o.type == "MESH")
        mesh.data.transform(Matrix.Rotation(-math.pi / 2, 4, "X") @ mesh.matrix_world)
        cache[name] = mesh.data
        for obj in new:
            bpy.data.objects.remove(obj)
    return cache[name]


def area(x, y, z, sx, sy, watts, colour, spread=180):
    data = bpy.data.lights.new("area", "AREA")
    data.shape = "RECTANGLE"
    data.size, data.size_y, data.energy, data.color = sx, sy, watts, colour
    data.spread = math.radians(spread)
    obj = bpy.data.objects.new("area", data)
    obj.location = (x, y, z)
    bpy.context.scene.collection.objects.link(obj)


def build(data, props):
    cache = {}
    items = [(i["model"], i["xyz"], i["yaw"]) for i in data["instances"]]
    items += [(p["model"], (*p["pose"][:2], 0.0), p["pose"][2]) for p in props]
    for model, xyz, yaw in items:
        if model in UNLIT:
            continue
        obj = bpy.data.objects.new(model, load(model, cache))
        bpy.context.scene.collection.objects.link(obj)
        obj.location, obj.rotation_euler = xyz, (0, 0, yaw)
    width, depth = data["floor"]
    # A pale ceiling bounces the light back, as in the real hall.
    lib.box((width, depth, 0.02), (0, 0, 5.4), lib.flat("ceiling", (0.6, 0.6, 0.6), 0.9), bevel=0)
    for x in np.arange(-width / 2 + 3, width / 2, 6.0):
        for y in (-4.6, 0.0, 4.6):
            area(x, y, 4.0, 0.5, 0.5, 200, (1.0, 0.84, 0.64), spread=105)
    for x in np.arange(-width / 2 + 6, width / 2, 6.0):
        area(x, 0, 5.3, 1.1, depth - 2.4, 330, (0.72, 0.86, 1.0))


def bake(data, samples):
    width, depth = data["floor"]
    x, y = width / 2 + 0.2, depth / 2 + 0.2
    size = (round(2 * x * PIXELS_PER_METRE), round(2 * y * PIXELS_PER_METRE))
    white = lib.flat("floor_white", (0.62, 0.61, 0.58), 1.0)
    corners = [(-x, -y, 0), (x, -y, 0), (x, y, 0), (-x, y, 0)]
    floor = lib.polygon(corners, white, uvs=[(0, 0), (1, 0), (1, 1), (0, 1)])
    image = bpy.data.images.new("light", *size, float_buffer=True)
    node = white.node_tree.nodes.new("ShaderNodeTexImage")
    node.image = image
    white.node_tree.nodes.active = node

    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    scene.cycles.samples = samples
    scene.cycles.max_bounces = 4
    scene.cycles.caustics_reflective = scene.cycles.caustics_refractive = False
    scene.world = bpy.data.worlds.new("dark")
    bpy.ops.object.select_all(action="DESELECT")
    floor.select_set(True)
    bpy.context.view_layer.objects.active = floor
    bpy.ops.object.bake(type="DIFFUSE", pass_filter={"DIRECT", "INDIRECT"}, margin=0)
    return np.array(image.pixels[:], np.float32).reshape(size[1], size[0], 4)[::-1, :, :3]


def main():
    import yaml

    arguments = sys.argv[sys.argv.index("--") + 1 :]
    samples = int(arguments[1]) if len(arguments) > 1 else 128
    folder = lib.REPO / "src/rover_gazebo/config"
    data = json.loads((folder / "placements.json").read_text())
    props = yaml.safe_load((folder / "warehouse.yaml").read_text())["props"]
    lib.reset()
    build(data, props)
    light = bake(data, samples)
    print("irradiance: median", np.median(light, (0, 1)), "99.9%", np.percentile(light, 99.9))
    np.save(arguments[0], light)


main()
