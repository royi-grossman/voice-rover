"""Generate the warehouse SDF world, with its sign textures, from the layout file."""

import argparse
import math
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from rover_gazebo import cameras, cartons, scenery, vehicles
from rover_gazebo import layout as layout_lib

PLATE_THICKNESS, PLATE_WIDTH, PLATE_HEIGHT = layout_lib.PLATE
TAG_MODULES = 10  # 8 modules of a 36h11 tag plus a white quiet zone of one module each side
TAG_SIZE = PLATE_WIDTH * 8 / TAG_MODULES  # black border edge, what apriltag_ros calls size
PIXELS_PER_METRE = 1250
PERSON_MASS = 70.0
ITEM_MASS = 0.35
LABEL_PLATE = 0.2  # a stock label with its quiet zone; the black edge is 0.16 m

COLOURS = {
    "walls": (0.75, 0.75, 0.72),
    "racks": (0.20, 0.32, 0.55),
    "low_obstacles": (0.62, 0.45, 0.25),
    "props": (0.5, 0.5, 0.5),
}
QUALITIES = ("low", "high")
PACKAGE = Path(__file__).resolve().parents[1]  # the source tree, the launch file passes the share


def sign_image(tag_id: int, label: str) -> Image.Image:
    """White plate with the area letter above the AprilTag."""
    width = round(PLATE_WIDTH * PIXELS_PER_METRE)
    height = round(PLATE_HEIGHT * PIXELS_PER_METRE)
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    tag = cv2.aruco.drawMarker(dictionary, tag_id, width * 8 // TAG_MODULES)
    # OpenCV draws AprilTags rotated by half a turn relative to the AprilTag reference images.
    tag = np.ascontiguousarray(np.rot90(tag, 2))

    image = Image.new("RGB", (width, height), "white")
    image.paste(Image.fromarray(tag), (width // 10, height - width * 9 // 10))
    draw = ImageDraw.Draw(image)
    font = ImageFont.load_default(size=180)
    draw.text(
        (width / 2, (height - width * 9 // 10) / 2), label, fill="black", font=font, anchor="mm"
    )
    return image


def tag_image(tag_id: int) -> Image.Image:
    """The tag alone with its quiet zone, for tables and boxes."""
    sign = sign_image(tag_id, "")
    return sign.crop((0, sign.height - sign.width, sign.width, sign.height))


def write_quad(
    path: Path, texture: str, width: float = PLATE_WIDTH, height: float = PLATE_HEIGHT
) -> None:
    """A textured plate in the y-z plane facing +x, with explicit texture coordinates."""
    w, h = width / 2, height / 2
    path.with_suffix(".mtl").write_text(f"newmtl sign\nKd 1 1 1\nmap_Kd {texture}\n")
    path.write_text(
        f"mtllib {path.with_suffix('.mtl').name}\nusemtl sign\n"
        f"v 0 {-w} {-h}\nv 0 {w} {-h}\nv 0 {w} {h}\nv 0 {-w} {h}\n"
        "vt 0 0\nvt 1 0\nvt 1 1\nvt 0 1\nvn 1 0 0\n"
        "f 1/1/1 2/2/1 3/3/1 4/4/1\n"
    )


def material(rgb) -> str:
    colour = f"{rgb[0]} {rgb[1]} {rgb[2]} 1"
    return f"<material><ambient>{colour}</ambient><diffuse>{colour}</diffuse></material>"


def box_model(box: layout_lib.Box, rgb, high: bool = False) -> str:
    size = f"<box><size>{box.size_x} {box.size_y} {box.size_z}</size></box>"
    look = scenery.proxy() if high else ""
    return f"""
    <model name="{box.name}">
      <static>true</static>
      <pose>{box.x} {box.y} {box.size_z / 2} 0 0 {box.yaw}</pose>
      <link name="link">
        <collision name="collision"><geometry>{size}</geometry></collision>
        <visual name="visual">{look}<geometry>{size}</geometry>{material(rgb)}</visual>
      </link>
    </model>"""


def sign_model(sign: dict, mesh: Path, texture: Path) -> str:
    x, y, yaw = sign["pose"]
    offset = PLATE_THICKNESS / 2 + 0.001
    faces = "".join(
        f"""
        <visual name="face_{i}">
          <pose>{math.cos(a) * offset} {math.sin(a) * offset} 0 0 0 {a}</pose>
          <geometry><mesh><uri>file://{mesh}</uri></mesh></geometry>
          <material>
            <ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><specular>0 0 0 1</specular>
            <pbr><metal>
              <albedo_map>file://{texture}</albedo_map>
              <roughness>1.0</roughness><metalness>0.0</metalness>
            </metal></pbr>
          </material>
        </visual>"""
        for i, a in enumerate((0.0, math.pi) if sign.get("two_sided") else (0.0,))
    )
    plate = f"<box><size>{PLATE_THICKNESS} {PLATE_WIDTH} {PLATE_HEIGHT}</size></box>"
    return f"""
    <model name="sign_{sign["id"]}">
      <static>true</static>
      <pose>{x} {y} {layout_lib.plate_bottom(sign) + PLATE_HEIGHT / 2} 0 0 {yaw}</pose>
      <link name="link">
        <collision name="collision"><geometry>{plate}</geometry></collision>
        <visual name="plate"><geometry>{plate}</geometry>{material((0.9, 0.9, 0.9))}</visual>{faces}
      </link>
    </model>"""


def charger_model(charger: dict) -> str:
    """A charging plate in the floor. Only seen: the battery node does the charging."""
    x, y, yaw = charger["pose"]
    return f"""
    <model name="{charger["name"]}">
      <static>true</static>
      <pose>{x} {y} 0.002 0 0 {yaw}</pose>
      <link name="link">
        <visual name="visual">
          <geometry><box><size>0.4 0.3 0.004</size></box></geometry>{material((0.1, 0.35, 0.2))}
        </visual>
      </link>
    </model>"""


def tag_visual(name: str, pose: str, mesh: Path, texture: Path) -> str:
    return f"""
        <visual name="{name}">
          <pose>{pose}</pose>
          <geometry><mesh><uri>file://{mesh}</uri></mesh></geometry>
          <material>
            <ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><specular>0 0 0 1</specular>
            <pbr><metal>
              <albedo_map>file://{texture}</albedo_map>
              <roughness>1.0</roughness><metalness>0.0</metalness>
            </metal></pbr>
          </material>
        </visual>"""


def station_model(station: dict, out_dir: Path) -> str:
    """A cabinet with a worktop and a sign-sized tag on its front."""
    x, y, yaw = station["pose"]
    depth, width, height = station["size"]
    texture, mesh = out_dir / f"tag_{station['id']}.png", out_dir / f"station_{station['id']}.obj"
    tag_image(station["id"]).save(texture)
    write_quad(mesh, texture.name, PLATE_WIDTH, PLATE_WIDTH)
    top = height - PLATE_WIDTH  # the tag needs the whole front
    body = f"<box><size>{depth - 0.02} {width - 0.02} {height - top}</size></box>"
    slab = f"<box><size>{depth} {width} {top}</size></box>"
    size = f"<box><size>{depth} {width} {height}</size></box>"
    name = station["name"].replace(" ", "_").replace("-", "_")
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{x} {y} 0 0 0 {yaw}</pose>
      <link name="link">
        <collision name="collision">
          <pose>0 0 {height / 2} 0 0 0</pose><geometry>{size}</geometry>
        </collision>
        <visual name="body">
          <pose>0 0 {(height - top) / 2} 0 0 0</pose>
          <geometry>{body}</geometry>{material((0.30, 0.33, 0.37))}
        </visual>
        <visual name="top">
          <pose>0 0 {height - top / 2} 0 0 0</pose>
          <geometry>{slab}</geometry>{material((0.66, 0.50, 0.32))}
        </visual>
        {tag_visual("tag", f"{depth / 2 - 0.009} 0 {(height - top) / 2} 0 0 0", mesh, texture)}
      </link>
    </model>"""


def item_model(item: dict, pose: tuple, out_dir: Path, fixed: bool = False) -> str:
    """A cardboard box, free to move unless fixed, with the same label on all four sides."""
    x, y, z, yaw = pose
    dx, dy, dz = size = layout_lib.item_size(item)
    mass = item.get("mass", ITEM_MASS)
    look = {}
    for part, image, across, up in (
        ("side", cartons.side(item, size), dy, dz),
        ("lid", cartons.lid(item, size), dy, dx),
    ):
        texture, mesh = (out_dir / f"item_{item['id']}_{part}.{end}" for end in ("png", "obj"))
        image.save(texture)
        write_quad(mesh, texture.name, across, up)
        look[part] = (mesh, texture)
    shape = f"<box><size>{dx} {dy} {dz}</size></box>"
    printed = "".join(
        tag_visual(
            f"side_{i}",
            f"{math.cos(a) * dx / 2} {math.sin(a) * dy / 2} 0 0 0 {a}",
            *look["side"],
        )
        for i, a in enumerate((0.0, math.pi / 2, math.pi, -math.pi / 2))
    )
    printed += tag_visual("lid", f"0 0 {dz / 2} 0 {-math.pi / 2} 0", *look["lid"])
    # The printed sides meet at the edges. The plain box behind them, seen from below, is smaller.
    inner = f"<box><size>{dx - 0.002} {dy - 0.002} {dz - 0.002}</size></box>"
    kraft = [c / 255 for c in cartons.KRAFT]
    m = mass / 12
    return f"""
    <model name="{item["name"].replace(" ", "_")}">
      <static>{str(fixed).lower()}</static>
      <pose>{x} {y} {z + dz / 2 + 0.001} 0 0 {yaw}</pose>
      <link name="link">
        <inertial>
          <mass>{mass}</mass>
          <inertia>
            <ixx>{m * (dy**2 + dz**2)}</ixx><iyy>{m * (dx**2 + dz**2)}</iyy>
            <izz>{m * (dx**2 + dy**2)}</izz>
          </inertia>
        </inertial>
        <collision name="collision">
          <geometry>{shape}</geometry>
          <surface><friction><ode><mu>0.8</mu><mu2>0.8</mu2></ode></friction></surface>
        </collision>
        <visual name="visual"><geometry>{inner}</geometry>{material(kraft)}</visual>{printed}
      </link>
    </model>"""


def label_model(label: dict, out_dir: Path) -> str:
    """A tag flat on a surface. Only seen: no collision, so it changes nothing about driving."""
    x, y, z, yaw = label["pose"]
    texture, mesh = out_dir / f"tag_{label['id']}.png", out_dir / f"label_{label['id']}.obj"
    tag_image(label["id"]).save(texture)
    write_quad(mesh, texture.name, LABEL_PLATE, LABEL_PLATE)
    return f"""
    <model name="label_{label["id"]}">
      <static>true</static>
      <pose>{x} {y} {z} 0 0 {yaw}</pose>
      <link name="link">{tag_visual("tag", "0 0 0 0 0 0", mesh, texture)}
      </link>
    </model>"""


def person_model(person: dict, hidden: bool = False) -> str:
    """A walker: primitive shapes. Hidden, they are what the range sensors see of the figure."""
    x, y = person["route"][0]
    skin, shirt, trousers = (0.8, 0.6, 0.5), (0.9, 0.8, 0.1), (0.15, 0.15, 0.3)

    look = scenery.proxy() if hidden else ""

    def part(name, pose, geometry, rgb):
        return (
            f'<visual name="{name}">{look}<pose>{pose} 0 0 0</pose>'
            f"<geometry>{geometry}</geometry>{material(rgb)}</visual>"
        )

    leg = "<cylinder><radius>0.07</radius><length>0.85</length></cylinder>"
    visuals = (
        part("left_leg", "0 0.1 -0.425", leg, trousers)
        + part("right_leg", "0 -0.1 -0.425", leg, trousers)
        + part("torso", "0 0 0.32", "<box><size>0.24 0.4 0.65</size></box>", shirt)
        + part("head", "0 0 0.79", "<sphere><radius>0.12</radius></sphere>", skin)
    )
    height, radius = 1.7, 0.2
    side = PERSON_MASS * (3 * radius**2 + height**2) / 12
    axial = PERSON_MASS * radius**2 / 2
    return f"""
    <model name="{person["name"]}">
      <pose>{x} {y} {height / 2} 0 0 0</pose>
      <link name="link">
        <inertial>
          <mass>{PERSON_MASS}</mass>
          <inertia><ixx>{side}</ixx><iyy>{side}</iyy><izz>{axial}</izz></inertia>
        </inertial>
        <collision name="collision">
          <geometry><cylinder><radius>{radius}</radius><length>{height}</length></cylinder></geometry>
          <surface><friction><ode><mu>0</mu><mu2>0</mu2></ode></friction></surface>
        </collision>
        {visuals}
      </link>
      <plugin filename="gz-sim-velocity-control-system" name="gz::sim::systems::VelocityControl">
        <topic>/model/{person["name"]}/cmd_vel</topic>
      </plugin>
    </model>"""


def generate(
    layout: dict,
    out_dir: Path,
    people: bool = True,
    quality: str = "low",
    cameras_wanted: tuple[str, ...] = (),
    share: Path = PACKAGE,
    arm: bool = False,
    fixed_items: bool = False,
) -> Path:
    """Write warehouse.sdf and its assets into out_dir and return the world path.

    quality "low" draws plain shapes, "high" the meshes and lights of scenery.py; the range
    sensors and the physics see the same in both. cameras_wanted names film cameras of
    config/film.yaml. share is where this package's config and models are. arm adds the tables and
    boxes of the arm; with fixed_items nothing can move these, and the physics has less to do.
    """
    if quality not in QUALITIES:
        raise ValueError(f"world quality must be one of {QUALITIES}, not {quality!r}")
    high = quality == "high"
    out_dir = Path(out_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    models_dir = Path(share).resolve() / "models"

    models = []
    for group, colour in COLOURS.items():
        models += [box_model(box, colour, high) for box in layout_lib.boxes(layout, group)]
    for sign in layout["signs"]:
        texture = out_dir / f"sign_{sign['id']}.png"
        sign_image(sign["id"], sign["label"]).save(texture)
        mesh = out_dir / f"sign_{sign['id']}.obj"
        write_quad(mesh, texture.name)
        models.append(sign_model(sign, mesh, texture))
    models += [charger_model(charger) for charger in layout["chargers"]]
    models += [label_model(label, out_dir) for label in layout.get("labels", [])]
    if arm:
        models += [station_model(station, out_dir) for station in layout.get("stations", [])]
        poses = layout_lib.item_poses(layout)
        models += [
            item_model(i, poses[i["name"]], out_dir, fixed_items) for i in layout.get("items", [])
        ]
    if people:
        for person in layout["people"]:
            models.append(person_model(person, hidden=high))
            if high:
                models += scenery.figure_models(person, models_dir / "meshes")
        models += [
            vehicles.vehicle_model(vehicle, models_dir / "meshes" if high else None)
            for vehicle in layout.get("vehicles", [])
        ]
    if cameras_wanted:
        film = cameras.load(Path(share) / "config/film.yaml")
        film["cameras"].update(layout.get("film_cameras", {}))
        models += [cameras.camera_model(name, film) for name in cameras_wanted]

    width, depth = layout["size"]
    plane = f"<plane><normal>0 0 1</normal><size>{width + 2} {depth + 2}</size></plane>"
    if high:
        floor_visual = ""
        scene, lights = scenery.SCENE, scenery.lighting(layout.get("lamps", scenery.LAMPS))
        placements = Path(share) / "config" / layout.get("placements", "placements.json")
        models.append(scenery.scenery_model(layout, models_dir, placements))
    else:
        floor_visual = (
            f'<visual name="visual"><geometry>{plane}</geometry>'
            f"{material((0.45, 0.45, 0.45))}</visual>"
        )
        scene = """
    <scene>
      <ambient>0.6 0.6 0.6 1</ambient>
      <background>0.7 0.75 0.8 1</background>
      <shadows>false</shadows>
    </scene>"""
        lights = scenery.directional("sun", (-0.3, 0.2, -0.9), (0.7, 0.7, 0.7), False, specular=0.1)
    world = f"""<?xml version="1.0"?>
<sdf version="1.9">
  <world name="warehouse">
    <physics name="default" type="ignored">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>{scene}{lights}
    <model name="floor">
      <static>true</static>
      <link name="link">
        <collision name="collision"><geometry>{plane}</geometry></collision>
        {floor_visual}
      </link>
    </model>{"".join(models)}
  </world>
</sdf>
"""
    path = out_dir / "warehouse.sdf"
    path.write_text(world)
    return path


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("layout", help="Name of a layout in config/, or a file")
    parser.add_argument("out_dir", type=Path)
    parser.add_argument("--quality", choices=QUALITIES, default="low")
    parser.add_argument("--cameras", nargs="*", default=[])
    parser.add_argument("--share", type=Path, default=PACKAGE)
    args = parser.parse_args()
    layout = layout_lib.load(layout_lib.find(args.layout, args.share))
    print(
        generate(
            layout,
            args.out_dir,
            quality=args.quality,
            cameras_wanted=tuple(args.cameras),
            share=args.share,
        )
    )
