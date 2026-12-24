"""Generate the warehouse SDF world, with its sign textures, from the layout file."""

import argparse
import math
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from rover_gazebo import layout as layout_lib

PLATE_WIDTH = 0.40
PLATE_HEIGHT = 0.52
PLATE_BOTTOM = 0.24  # low enough for the lidar to see the sign and steer round it
TAG_MODULES = 10  # 8 modules of a 36h11 tag plus a white quiet zone of one module each side
TAG_SIZE = PLATE_WIDTH * 8 / TAG_MODULES  # black border edge, what apriltag_ros calls size
PIXELS_PER_METRE = 1250
PERSON_MASS = 70.0

COLOURS = {
    "walls": (0.75, 0.75, 0.72),
    "racks": (0.20, 0.32, 0.55),
    "low_obstacles": (0.62, 0.45, 0.25),
}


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


def write_quad(path: Path, texture: str) -> None:
    """A textured plate in the y-z plane facing +x, with explicit texture coordinates."""
    w, h = PLATE_WIDTH / 2, PLATE_HEIGHT / 2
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


def box_model(box: layout_lib.Box, rgb) -> str:
    size = f"<box><size>{box.size_x} {box.size_y} {box.size_z}</size></box>"
    return f"""
    <model name="{box.name}">
      <static>true</static>
      <pose>{box.x} {box.y} {box.size_z / 2} 0 0 {box.yaw}</pose>
      <link name="link">
        <collision name="collision"><geometry>{size}</geometry></collision>
        <visual name="visual"><geometry>{size}</geometry>{material(rgb)}</visual>
      </link>
    </model>"""


def sign_model(sign: dict, mesh: Path, texture: Path) -> str:
    x, y, yaw = sign["pose"]
    thickness = 0.02
    offset = thickness / 2 + 0.001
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
        for i, a in enumerate((0.0, math.pi))
    )
    plate = f"<box><size>{thickness} {PLATE_WIDTH} {PLATE_HEIGHT}</size></box>"
    return f"""
    <model name="sign_{sign["id"]}">
      <static>true</static>
      <pose>{x} {y} {PLATE_BOTTOM + PLATE_HEIGHT / 2} 0 0 {yaw}</pose>
      <link name="link">
        <collision name="collision"><geometry>{plate}</geometry></collision>
        <visual name="plate"><geometry>{plate}</geometry>{material((0.9, 0.9, 0.9))}</visual>{faces}
      </link>
    </model>"""


def person_model(person: dict) -> str:
    x, y = person["route"][0]
    skin, shirt, trousers = (0.8, 0.6, 0.5), (0.9, 0.8, 0.1), (0.15, 0.15, 0.3)

    def part(name, pose, geometry, rgb):
        return (
            f'<visual name="{name}"><pose>{pose} 0 0 0</pose>'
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


def generate(layout: dict, out_dir: Path, people: bool = True) -> Path:
    """Write warehouse.sdf and its assets into out_dir and return the world path."""
    out_dir = Path(out_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    models = []
    for group, colour in COLOURS.items():
        models += [box_model(box, colour) for box in layout_lib.boxes(layout, group)]
    for sign in layout["signs"]:
        texture = out_dir / f"sign_{sign['id']}.png"
        sign_image(sign["id"], sign["label"]).save(texture)
        mesh = out_dir / f"sign_{sign['id']}.obj"
        write_quad(mesh, texture.name)
        models.append(sign_model(sign, mesh, texture))
    if people:
        models += [person_model(person) for person in layout["people"]]

    width, depth = layout["size"]
    floor = f"<plane><normal>0 0 1</normal><size>{width + 2} {depth + 2}</size></plane>"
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
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <scene>
      <ambient>0.6 0.6 0.6 1</ambient>
      <background>0.7 0.75 0.8 1</background>
      <shadows>false</shadows>
    </scene>
    <light name="sun" type="directional">
      <direction>-0.3 0.2 -0.9</direction>
      <diffuse>0.7 0.7 0.7 1</diffuse>
      <specular>0.1 0.1 0.1 1</specular>
    </light>
    <model name="floor">
      <static>true</static>
      <link name="link">
        <collision name="collision"><geometry>{floor}</geometry></collision>
        <visual name="visual"><geometry>{floor}</geometry>{material((0.45, 0.45, 0.45))}</visual>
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
    parser.add_argument("layout", type=Path)
    parser.add_argument("out_dir", type=Path)
    args = parser.parse_args()
    print(generate(layout_lib.load(args.layout), args.out_dir))
