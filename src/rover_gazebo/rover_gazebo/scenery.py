"""The photographic look of the warehouse (world_quality:=high): meshes and lights.

The lidar must keep measuring the plain shapes that navigation was validated against, so every
visual carries a visibility flag. The plain shapes stay in the world as fully transparent
"proxies": cameras do not see them, the lidar sees them and nothing else of the scenery.
(Gazebo's depth camera ignores the masks and sees proxies and meshes together.)
"""

import json
from pathlib import Path

from rover_gazebo import gait

PROXY, MESH, CEILING, FRONT_WALL = 1, 2, 4, 8
EVERYTHING = 0xFFFFFFFF
LIDAR_MASK = EVERYTHING & ~(MESH | CEILING | FRONT_WALL)  # also written in sensors.xacro

CEILING_MODELS = {
    *("roof", "ceiling_truss", "roof_purlin"),
    *("roof_large", "ceiling_truss_large", "roof_purlin_large"),
}
SHELL_HEIGHT = 5.35

# Panes that glTF cannot show in Gazebo: model -> (size, centre, rgb, transparency).
PANES = {
    "partition_east": ((0.012, 3.44, 0.86), 1.92, (0.55, 0.75, 0.85), 0.8),
    "partition_south": ((0.012, 2.94, 0.86), 1.92, (0.55, 0.75, 0.85), 0.8),
    "load_wrapped": ((0.94, 0.98, 0.775), 0.488, (0.85, 0.9, 0.95), 0.82),
    "office_glass_7000": ((0.012, 6.94, 0.86), 1.92, (0.55, 0.75, 0.85), 0.8),
    "office_glass_3800": ((0.012, 3.74, 0.86), 1.92, (0.55, 0.75, 0.85), 0.8),
    "office_glass_1340": ((0.012, 1.28, 0.86), 1.92, (0.55, 0.75, 0.85), 0.8),
}
# High-bay lamps, under the trusses of the current hall unless the layout says otherwise.
LAMPS = {"x": (-9.0, -3.0, 3.0, 9.0), "y": (-4.6, 0.0, 4.6)}


def flags(value: int, shadow: bool = True) -> str:
    result = f"<visibility_flags>{value}</visibility_flags>"
    return result if shadow else result + "<cast_shadows>false</cast_shadows>"


def proxy() -> str:
    """Elements that turn a plain visual into a shape only the range sensors see."""
    return flags(PROXY, shadow=False) + "<transparency>1.0</transparency>"


def mesh_visual(name: str, mesh: Path, pose: str, value: int = MESH, shadow: bool = True) -> str:
    # No <material>: it would replace the PBR materials of the mesh.
    return (
        f'<visual name="{name}"><pose>{pose}</pose>{flags(value, shadow)}'
        f"<geometry><mesh><uri>file://{mesh}</uri></mesh></geometry></visual>"
    )


def walker_part(meshes: Path, part: str, vest: str, rotation, position) -> tuple[str, str]:
    """The mesh of one part of a person (gait.py) and its SDF pose."""
    mesh = Path(meshes) / f"walker_{f'torso_{vest}' if part == 'torso' else part}.gltf"
    w, x, y, z = gait.quaternion(rotation)
    numbers = " ".join(f"{v:.5f}" for v in (*position, x, y, z, w))
    return mesh, f'<pose rotation_format="quat_xyzw">{numbers}</pose>'


def standing_person(name: str, meshes: Path, x: float, y: float, yaw: float) -> str:
    visuals = ""
    for part, where in gait.standing(x, y, yaw).items():
        mesh, pose = walker_part(meshes, part, "orange", *where)
        visuals += mesh_visual(f"{name}_{part}", mesh, "").replace("<pose></pose>", pose)
    return visuals


def figure_models(person: dict, meshes: Path) -> list[str]:
    """What the cameras see of a walking person: one model per part, moved by figures.py."""
    x, y = person["route"][0]
    models = []
    for part, where in gait.standing(x, y, 0.0).items():
        mesh, pose = walker_part(meshes, part, person.get("vest", "yellow"), *where)
        models.append(
            f'<model name="{person["name"]}_{part}"><static>true</static>{pose}'
            f'<link name="link">{mesh_visual("visual", mesh, "0 0 0 0 0 0")}</link></model>'
        )
    return models


def pane_visual(name: str, model: str, x: float, y: float, z: float, yaw: float) -> str:
    size, height, rgb, transparency = PANES[model]
    colour = f"{rgb[0]} {rgb[1]} {rgb[2]} 1"
    return (
        f'<visual name="{name}"><pose>{x} {y} {z + height} 0 0 {yaw}</pose>'
        f"{flags(MESH, shadow=False)}<transparency>{transparency}</transparency>"
        f"<geometry><box><size>{size[0]} {size[1]} {size[2]}</size></box></geometry>"
        f"<material><ambient>{colour}</ambient><diffuse>{colour}</diffuse>"
        "<specular>0.8 0.8 0.8 1</specular><pbr><metal><roughness>0.08</roughness>"
        "<metalness>0.1</metalness></metal></pbr></material></visual>"
    )


def lit_floor(
    name: str, mesh: Path, textures: Path, maps: dict, roughness: float, light: str
) -> str:
    """Concrete or paint on it, with the baked light of the lamps (assets/scripts/bake_floor.py)."""
    pictures = "".join(
        f"<{kind}_map>file://{textures}/{file}.jpg</{kind}_map>" for kind, file in maps.items()
    )
    return (
        f'<visual name="{name}">{flags(MESH, shadow=False)}'
        f"<geometry><mesh><uri>file://{mesh}</uri></mesh></geometry>"
        "<material><diffuse>1 1 1 1</diffuse><specular>1 1 1 1</specular>"
        "<emissive>1 1 1 1</emissive><pbr><metal>"
        f"{pictures}<roughness>{roughness}</roughness><metalness>0.0</metalness>"
        f'<light_map uv_set="1">file://{textures}/{light}.jpg</light_map>'
        "</metal></pbr></material></visual>"
    )


COATS = ("coat_green", "coat_blue", "coat_white")  # painted concrete, level with the plain one
MARKINGS = ("marking_white", "marking_yellow")  # lines, up to 3 mm above it
FLOOR_MESHES = ("floor", *(f"floor_{paint}" for paint in (*COATS, *MARKINGS)))


def floor_visuals(models: Path, floor: str = "floor") -> list[str]:
    """`floor` starts the names of the meshes and of the baked light of one hall."""
    meshes, textures, light = models / "meshes", models / "textures", f"{floor}_light"
    concrete = {"albedo": "floor_albedo", "normal": "floor_normal", "roughness": "floor_rough"}
    visuals = [lit_floor("floor", meshes / f"{floor}.gltf", textures, concrete, 0.45, light)]
    for paint in COATS:
        maps = {**concrete, "albedo": paint}
        mesh = meshes / f"{floor}_{paint}.gltf"
        visuals.append(lit_floor(paint, mesh, textures, maps, 0.4, light))
    for paint in MARKINGS:
        mesh = meshes / f"{floor}_{paint}.gltf"
        visuals.append(lit_floor(paint, mesh, textures, {"albedo": paint}, 0.45, light))
    return visuals


def scenery_model(layout: dict, models: Path, placements: Path) -> str:
    """Every mesh that only has to be seen, as one static model."""
    meshes = Path(models) / "meshes"
    depth = layout["size"][1]
    instances = json.loads(Path(placements).read_text())["instances"]
    instances += [
        {
            "model": p["model"],
            "xyz": [p["pose"][0], p["pose"][1], 0],
            "yaw": p["pose"][2],
            "group": "props",
        }
        for p in layout["props"]
    ]

    visuals = floor_visuals(Path(models), layout.get("floor", "floor"))
    for i, item in enumerate(instances):
        model, (x, y, z), yaw = item["model"], item["xyz"], item["yaw"]
        if model == "person_standing":
            visuals.append(standing_person(f"{model}_{i}", meshes, x, y, yaw))
            continue
        value = CEILING if model in CEILING_MODELS else MESH
        # The south wall can be hidden from the overview camera, like the roof.
        if item["group"] == "shell" and y <= -depth / 2 + 0.01:
            value = FRONT_WALL
        visuals.append(
            mesh_visual(
                f"{model}_{i}",
                meshes / f"{model}.gltf",
                f"{x} {y} {z} 0 0 {yaw}",
                value,
                # The shell would shade the whole hall from the key light.
                shadow=item["group"] != "shell",
            )
        )
        if model in PANES:
            visuals.append(pane_visual(f"{model}_{i}_pane", model, x, y, z, yaw))
    return f"""
    <model name="scenery">
      <static>true</static>
      <link name="link">{"".join(visuals)}</link>
    </model>"""


def directional(name: str, direction, rgb, shadows: bool, specular: float = 0.25) -> str:
    return f"""
    <light name="{name}" type="directional">
      <cast_shadows>{str(shadows).lower()}</cast_shadows>
      <direction>{direction[0]} {direction[1]} {direction[2]}</direction>
      <diffuse>{rgb[0]} {rgb[1]} {rgb[2]} 1</diffuse>
      <specular>{specular} {specular} {specular} 1</specular>
    </light>"""


def high_bay(name: str, x: float, y: float) -> str:
    return f"""
    <light name="{name}" type="spot">
      <cast_shadows>false</cast_shadows>
      <pose>{x} {y} 3.95 0 0 0</pose>
      <direction>0 0 -1</direction>
      <diffuse>0.24 0.2 0.15 1</diffuse>
      <specular>0.9 0.82 0.7 1</specular>
      <attenuation>
        <range>11</range><constant>0.35</constant><linear>0.08</linear><quadratic>0.04</quadratic>
      </attenuation>
      <spot><inner_angle>1.3</inner_angle><outer_angle>2.6</outer_angle><falloff>1.0</falloff></spot>
    </light>"""


def lighting(lamps: dict = LAMPS) -> str:
    """A low skylight key with shadows, light bounced off the walls, and the high-bay lamps.

    The lamps' soft light on the floor is baked (floor_visual), so here they are dim and mostly add
    their reflections. The bounced light is level: it shapes racks and people and misses the floor.
    """
    lights = directional("key", (-0.5, 0.36, -0.79), (0.5, 0.425, 0.325), True)
    for name, direction, rgb in (
        ("bounce_warm", (-0.75, 0.66, 0.05), (0.6, 0.55, 0.47)),
        ("bounce_cool", (0.72, -0.69, 0.05), (0.42, 0.43, 0.47)),
    ):
        lights += directional(name, direction, rgb, False, specular=0.05)
    for i, x in enumerate(lamps["x"]):
        for j, y in enumerate(lamps["y"]):
            lights += high_bay(f"high_bay_{i}_{j}", x, y)
    return lights


SCENE = """
    <scene>
      <ambient>0.16 0.17 0.19 1</ambient>
      <background>0.09 0.1 0.11 1</background>
      <shadows>true</shadows>
      <grid>false</grid>
    </scene>"""
