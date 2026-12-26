"""Slow vehicles that share the floor with the robot, the "vehicles" of a layout."""

from pathlib import Path

from rover_gazebo import layout as layout_lib
from rover_gazebo import scenery

MASS = 300.0
GROUND_CLEARANCE = 0.02  # it glides: the wheels are only drawn
COURTESY_MARGIN = 0.8  # metres of floor it keeps between its corners and the robot


def box(vehicle: dict, x: float, y: float, yaw: float) -> layout_lib.Box:
    """The vehicle standing at a pose, as the benchmarks judge it."""
    return layout_lib.Box(vehicle["name"], x, y, yaw, *vehicle["size"])


def courtesy_distance(vehicle: dict) -> float:
    """Distance between the centres at which it stops for a robot in front of it."""
    length, width, _ = vehicle["size"]
    return (length**2 + width**2) ** 0.5 / 2 + COURTESY_MARGIN


def vehicle_model(vehicle: dict, meshes: Path | None = None) -> str:
    """A box, which stays as the lidar's proxy behind the mesh if there is one."""
    (x, y), (length, width, height) = vehicle["route"][0], vehicle["size"]
    body = height - GROUND_CLEARANCE
    size = f"<box><size>{length} {width} {body}</size></box>"
    look = scenery.proxy() if meshes else ""
    colour = "0.85 0.45 0.1 1"
    visuals = (
        f'<visual name="body">{look}<geometry>{size}</geometry>'
        f"<material><ambient>{colour}</ambient><diffuse>{colour}</diffuse></material></visual>"
    )
    if meshes:
        mesh = Path(meshes) / f"{vehicle['model']}.gltf"
        visuals += scenery.mesh_visual("mesh", mesh, f"0 0 {-height / 2} 0 0 0")
    ixx, iyy, izz = (
        MASS * (a**2 + b**2) / 12 for a, b in ((width, body), (length, body), (length, width))
    )
    return f"""
    <model name="{vehicle["name"]}">
      <pose>{x} {y} {height / 2} 0 0 0</pose>
      <link name="link">
        <gravity>false</gravity>
        <inertial>
          <mass>{MASS}</mass>
          <inertia><ixx>{ixx}</ixx><iyy>{iyy}</iyy><izz>{izz}</izz></inertia>
        </inertial>
        <collision name="collision"><geometry>{size}</geometry></collision>
        {visuals}
      </link>
      <plugin filename="gz-sim-velocity-control-system" name="gz::sim::systems::VelocityControl">
        <topic>/model/{vehicle["name"]}/cmd_vel</topic>
      </plugin>
    </model>"""
