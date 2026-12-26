"""The list of goods is published with their positions and the place nearest to them."""

import pytest
import rclpy
from rclpy.parameter import Parameter

from rover_interfaces.msg import Place, PlaceArray
from rover_inventory import node


@pytest.fixture
def inventory():
    rclpy.init()
    names = [Parameter("label_ids", value=[7]), Parameter("label_names", value=["drills"])]
    made = node.InventoryNode(parameter_overrides=names)
    yield made
    made.destroy_node()
    rclpy.try_shutdown()


def test_an_item_seen_often_enough_is_listed(inventory, monkeypatch):
    lists = []
    monkeypatch.setattr(inventory._list, "publish", lists.append)
    for _ in range(3):
        inventory._stock.see(7, 2.0, 1.0, 1.5, 1000.5)
    place = Place(name="gate")
    place.pose.position.x = 4.0
    place.pose.position.y = 1.0
    inventory._on_places(PlaceArray(places=[place]))
    [item] = lists[-1].items
    assert (item.name, item.where, item.sightings) == ("drills", "2 metres from gate", 3)
    assert (item.position.x, item.position.y) == pytest.approx((2.0, 1.0))
    assert (item.seen.sec, item.seen.nanosec) == (1000, 500_000_000)
