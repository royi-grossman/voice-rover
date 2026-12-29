"""Write a small Gazebo world showing the meshes, to check that materials survive in gz-sim.

usage (inside the sim image, repo at /ws):
  python3 gz_check.py /ws /out && timeout 90 gz sim -s -r --headless-rendering /out/check.sdf
The camera saves its frames to /out/frames, but only while something subscribes:
run `gz topic -e -t /check/image > /dev/null` next to it.
"""

import sys
from pathlib import Path

repo, out = Path(sys.argv[1]), Path(sys.argv[2])
world = repo / "src/rover_gazebo/models/meshes"
robot = repo / "src/rover_description/meshes"


def model(index, path, x, y, z=0.0, yaw=0.0):
    return (
        f'<model name="m{index}"><static>true</static><pose>{x} {y} {z} 0 0 {yaw}</pose>'
        f'<link name="l"><visual name="v"><geometry><mesh><uri>file://{path}</uri></mesh>'
        "</geometry></visual></link></model>\n"
    )


items = [
    ("floor", 0, 0, 0, 0),
    ("floor_marking_white", 0, 0, 0, 0),
    ("floor_marking_yellow", 0, 0, 0, 0),
    ("rack_frame", 3.4, 1.9, 0, 1.5708),
    ("load_cartons_a", 2.4, 1.9, 0, -1.5708),
    ("load_wrapped", 3.5, 1.9, 0, -1.5708),
    ("load_drums", 4.55, 1.9, 0, 0),
    ("carton_small", 1.0, -0.15, 0, 2.9),
    ("person_standing", 2.3, -0.2, 0, 2.6),
    ("forklift", 4.6, -1.7, 0, 2.4),
    ("partition_east", 6.0, 0.0, 0, 3.14159),
    ("wall_panel", 6.6, 2.0, 0, 3.14159),
    ("wall_panel", 6.6, -2.0, 0, 3.14159),
    ("sign_frame", 1.9, -1.0, 0.5, 3.14159),
    ("charging_station", 3.0, -0.95, 0, 3.14159),
]
body = [model(i, world / f"{n}.gltf", x, y, z, a) for i, (n, x, y, z, a) in enumerate(items)]
# The robot, at (1.3, 0.55) turned to show its side.
for i, (name, x, y, z) in enumerate(
    (
        ("body", 1.3, 0.55, 0.075),
        ("wheel", 1.3, 0.345, 0.075),
        ("lidar", 1.065, 0.37, 0.26),
        ("mast", 1.275, 0.73, 0.335),
        ("camera", 1.215, 0.73, 1.15),
    )
):
    body.append(model(100 + i, robot / f"{name}.glb", x, y, z, 3.14159))

(out / "frames").mkdir(parents=True, exist_ok=True)
(out / "check.sdf").write_text(f"""<?xml version="1.0"?>
<sdf version="1.9"><world name="check">
<physics name="p" type="ignored"><max_step_size>0.01</max_step_size></physics>
<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
<render_engine>ogre2</render_engine></plugin>
<scene><ambient>0.45 0.45 0.45 1</ambient><background>0.6 0.65 0.7 1</background></scene>
<light name="sun" type="directional"><direction>0.5 -0.25 -0.8</direction>
<diffuse>0.85 0.83 0.8 1</diffuse><specular>0.3 0.3 0.3 1</specular></light>
{"".join(body)}
<model name="camera"><static>true</static><pose>-0.9 0 1.25 0 0.3 0</pose><link name="l">
<sensor name="c" type="camera"><topic>check/image</topic><update_rate>1</update_rate>
<always_on>true</always_on><camera>
<horizontal_fov>1.25</horizontal_fov><image><width>1280</width><height>720</height></image>
<save enabled="true"><path>{out / "frames"}</path></save></camera></sensor></link></model>
</world></sdf>
""")
