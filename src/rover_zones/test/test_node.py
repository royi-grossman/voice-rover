"""Zones asked for with a message come back in the list, and rubbish is refused aloud."""

import pytest
import rclpy
from std_msgs.msg import String

from rover_interfaces.msg import Zone, ZoneArray, ZoneRequest
from rover_zones import node


@pytest.fixture
def zones():
    rclpy.init()
    made = node.ZonesNode()
    yield made
    made.destroy_node()
    rclpy.try_shutdown()


def request(kind, a, b):
    msg = ZoneRequest(op=ZoneRequest.ADD, zone=Zone(kind=kind))
    (msg.zone.min.x, msg.zone.min.y), (msg.zone.max.x, msg.zone.max.y) = a, b
    return msg


def test_add_refuse_and_clear(zones, monkeypatch):
    lists, said = [], []
    monkeypatch.setattr(zones._list, "publish", lists.append)
    monkeypatch.setattr(zones._say, "publish", said.append)
    zones._on_request(request(Zone.SLOW, (3.0, 1.0), (1.0, 2.0)))
    assert isinstance(lists[-1], ZoneArray) and lists[-1].header.frame_id == "map"
    [zone] = lists[-1].zones
    assert zone.kind == Zone.SLOW
    assert (zone.min.x, zone.min.y, zone.max.x, zone.max.y) == (1.0, 1.0, 3.0, 2.0)

    zones._on_request(request(9, (1.0, 1.0), (2.0, 2.0)))
    zones._on_request(request(Zone.SLOW, (1.0, 1.0), (float("nan"), 2.0)))
    assert said == [String(data="I did not understand that zone.")] * 2 and len(lists) == 1

    zones._on_request(ZoneRequest(op=ZoneRequest.CLEAR))
    assert lists[-1].zones == []
