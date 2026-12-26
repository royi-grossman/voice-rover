import math
from pathlib import Path

import pytest
import rclpy
import yaml
from rclpy.parameter import Parameter

from rover_gazebo import layout as layout_lib
from rover_gazebo.battery import Battery, BatteryModel, on_plate

CONFIG = Path(__file__).parents[1] / "config"
MISSION = CONFIG.parents[1] / "rover_mission" / "config" / "mission.yaml"
PARAMETERS = yaml.safe_load((CONFIG / "battery.yaml").read_text())["battery"]["ros__parameters"]


def configured(**overrides):
    fields = {k: v for k, v in PARAMETERS.items() if k in BatteryModel.__dataclass_fields__}
    return BatteryModel(**{**fields, **overrides})


def test_drains_with_time_and_faster_with_motion():
    parked, driving, turning = configured(), configured(), configured()
    for _ in range(600):
        parked.update(1.0, 0.0, 0.0, False)
        driving.update(1.0, 0.5, 0.0, False)
        turning.update(1.0, 0.0, -1.0, False)
    assert 1.0 > parked.level > turning.level > driving.level
    assert parked.level == pytest.approx(1.0 - 1.5 * 600 / 36000)
    assert parked.current < 0


def test_the_longest_scenario_does_not_reach_the_low_limit():
    """Ten minutes for each of six steps, all of it at full speed and turning."""
    battery = configured()
    battery.update(6 * 600.0, 0.6, 1.0, False)
    low = yaml.safe_load(MISSION.read_text())["mission"]["ros__parameters"].get("battery_low", 0.2)
    assert battery.level > low


def test_charges_on_the_plate_and_keeps_a_current_when_full():
    battery = configured(level=0.2)
    battery.update(360.0, 0.0, 0.0, True)
    assert battery.level == pytest.approx(0.4)
    for _ in range(60):
        battery.update(60.0, 0.0, 0.0, True)
    assert battery.level == 1.0
    # The docking server takes more than 0.5 A for "charging", also with a full battery.
    assert battery.current > 0.5


def test_stays_between_empty_and_full():
    battery = configured(level=0.001)
    battery.update(1e6, 0.0, 0.0, False)
    assert battery.level == 0.0
    assert battery.voltage < configured().voltage


@pytest.mark.parametrize(
    "robot,expected",
    [
        ((1.0, 2.0, 0.0), True),
        ((1.05, 1.95, 2 * math.pi + 0.1), True),
        ((1.1, 2.0, 0.0), False),
        ((1.0, 2.0, 0.3), False),
        ((1.0, 2.0, math.pi), False),
    ],
)
def test_contact_needs_position_and_heading(robot, expected):
    assert on_plate(robot, (1.0, 2.0, 0.0), 0.08, 0.2) == expected


@pytest.mark.parametrize("name", ["warehouse", "warehouse_large"])
def test_there_is_room_on_the_charging_plates(name):
    layout = layout_lib.load(CONFIG / f"{name}.yaml")
    assert layout["chargers"]
    for charger in layout["chargers"]:
        x, y, yaw = charger["pose"]
        for back in (0.0, 0.35, 0.7):  # the way in
            px, py = x - back * math.cos(yaw), y - back * math.sin(yaw)
            assert min(box.distance(px, py) for box in layout_lib.all_boxes(layout)) > 0.5


def test_rates_and_level_can_be_changed_while_it_runs():
    rclpy.init()
    try:
        node = Battery()
        results = node.set_parameters(
            [Parameter("level", value=0.19), Parameter("charge_current", value=2000.0)]
        )
        assert all(result.successful for result in results)
        assert node.model.level == 0.19
        node.model.update(3.6, 0.0, 0.0, True)
        assert node.model.level == pytest.approx(0.39)
        node.destroy_node()
    finally:
        rclpy.shutdown()
