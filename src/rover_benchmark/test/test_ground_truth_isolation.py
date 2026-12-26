"""Only the benchmark package may read simulator ground truth (docs/DESIGN.md, rule 1)."""

from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
# Names through which the true pose of anything can be read.
MARKERS = ("ground_truth/", "dynamic_pose", "/world/warehouse/pose", "gz.transport", "gz/transport")
# The files that produce ground truth; the people driver, which moves the people and needs to know
# where they and the robot are; the visible figures that follow them; the box placer, which moves
# boxes for somebody at the console; the battery, whose charger only works when the robot stands on
# it; the feed they read the poses from; the lamps, which only colour the robot and read nothing;
# the tool that lifts the robot elsewhere; and the video tools, which record and replay what
# happened. None of them tells the robot a pose.
PRODUCERS = {
    "src/rover_gazebo/config/bridge_ground_truth.yaml",
    "src/rover_gazebo/rover_gazebo/people_driver.py",
    "src/rover_gazebo/rover_gazebo/figures.py",
    "src/rover_gazebo/rover_gazebo/box_placer.py",
    "src/rover_gazebo/rover_gazebo/battery.py",
    "src/rover_gazebo/rover_gazebo/pose_feed.py",
    "src/rover_gazebo/rover_gazebo/lamps.py",
    "src/rover_description/urdf/gazebo.xacro",
    "src/rover_gazebo/rover_gazebo/film_chase.py",
    "src/rover_gazebo/rover_gazebo/kidnap.py",
    "src/rover_gazebo/rover_gazebo/film_kidnap.py",
    "src/rover_gazebo/rover_gazebo/sensor_fail.py",  # changes a sensor's rate, reads nothing
    "src/rover_gazebo/rover_gazebo/film_record.py",
    "src/rover_gazebo/rover_gazebo/film_render.py",
}
# On the simulator's side as well, but it only listens to the commands for the wheels.
COMMANDS_ONLY = {"src/rover_gazebo/rover_gazebo/motor_drive.py"}
SUFFIXES = {".py", ".cpp", ".hpp", ".yaml", ".xml", ".xacro", ".sdf", ".ts", ".tsx"}


def sources():
    for base in (ROOT / "src", ROOT / "console" / "src"):
        for path in base.rglob("*"):
            relative = path.relative_to(ROOT).as_posix()
            skip = relative.startswith("src/rover_benchmark/") or "/test/" in relative
            if path.suffix in SUFFIXES and not skip:
                yield relative, path


def test_the_repository_is_visible():
    assert (ROOT / "src" / "rover_mission").is_dir()


@pytest.mark.parametrize("relative,path", [pytest.param(r, p, id=r) for r, p in sources()])
def test_no_ground_truth_outside_the_benchmark(relative, path):
    if relative in PRODUCERS:
        return
    text = path.read_text(errors="replace")
    allowed = {"gz.transport"} if relative in COMMANDS_ONLY else set()
    used = [marker for marker in MARKERS if marker in text and marker not in allowed]
    assert not used, f"{relative} reads ground truth through {used}"


# What only the simulator may use: perfect sensors and the map of the building. These packages are
# the robot, so they would be cheating. The bringup is not listed: it launches the simulator.
ROBOT = (
    "src/rover_arm/",
    "src/rover_calibration/",
    "src/rover_confidence/",
    "src/rover_diagnostics/",
    "src/rover_explore/",
    "src/rover_fleet/rover_fleet/",
    "src/rover_geometry/",
    "src/rover_heatmap/",
    "src/rover_history/",
    "src/rover_inventory/",
    "src/rover_lights/",
    "src/rover_lookout/",
    "src/rover_maps/",
    "src/rover_places/",
    "src/rover_relocalise/",
    "src/rover_mission/",
    "src/rover_navigation/",
    "src/rover_nightwatch/",
    "src/rover_people/",
    "src/rover_replay/",
    "src/rover_rviz/",
    "src/rover_schedule/",
    "src/rover_sensorwatch/",
    "src/rover_sweep/",
    "src/rover_voice/",
    "src/rover_zones/",
    "console/src/",
)
SIMULATOR_ONLY = (
    "sim/imu",
    "sim/wheel_odometry",
    "warehouse.yaml",
    "warehouse_large",
    "rover_gazebo",
)


@pytest.mark.parametrize(
    "relative,path", [pytest.param(r, p, id=r) for r, p in sources() if r.startswith(ROBOT)]
)
def test_the_robot_knows_nothing_of_the_simulator(relative, path):
    text = path.read_text(errors="replace")
    used = [marker for marker in SIMULATOR_ONLY if marker in text]
    assert not used, f"{relative} uses {used}"


# Where somebody has put a box. The console shows it to people; the robot has to look for itself.
TOLD_TO_PEOPLE = ("sim/boxes", "sim/place_box", "BoxSpot")


@pytest.mark.parametrize(
    "relative,path",
    [
        pytest.param(r, p, id=r)
        for r, p in sources()
        if not r.startswith(("console/src/", "src/rover_interfaces/"))
        and r != "src/rover_gazebo/rover_gazebo/box_placer.py"
        and r != "src/rover_bringup/launch/rosbridge.launch.py"
    ],
)
def test_the_robot_is_not_told_where_the_boxes_are(relative, path):
    text = path.read_text(errors="replace")
    used = [marker for marker in TOLD_TO_PEOPLE if marker in text]
    assert not used, f"{relative} uses {used}"


@pytest.mark.parametrize(
    "relative,path",
    [
        pytest.param(r, p, id=r)
        for r, p in sources()
        if r.startswith(ROBOT) and not r.startswith("console/")
    ],
)
def test_the_robot_never_reads_the_film_cameras(relative, path):
    """They see more than the robot does. Only the operator console may show one."""
    text = path.read_text(errors="replace")
    assert "film/" not in text and "chase_view" not in text, relative


def test_the_film_cameras_are_off_by_default():
    for name in ("rover_bringup/launch/rover.launch.py", "rover_gazebo/launch/sim.launch.py"):
        text = (ROOT / "src" / name).read_text()
        start = text.index('"chase_view",')
        assert 'default_value="false"' in text[start : start + 80]
    for path in (ROOT / "src/rover_benchmark/rover_benchmark").glob("*.py"):
        assert "chase_view:=true" not in path.read_text(), path.name


def test_the_ground_truth_bridge_is_off_by_default():
    for name in ("rover_bringup/launch/rover.launch.py", "rover_gazebo/launch/sim.launch.py"):
        text = (ROOT / "src" / name).read_text()
        start = text.index('"ground_truth",')
        assert 'default_value="false"' in text[start : start + 120]
