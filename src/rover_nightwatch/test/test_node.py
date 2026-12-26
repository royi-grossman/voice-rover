"""A second visit is published with what is new, where it is and a photo."""

import cv2
import numpy as np
import pytest
import rclpy
from rclpy.parameter import Parameter
from test_core import box, view, wall

from rover_nightwatch import node


@pytest.fixture
def watch(tmp_path):
    rclpy.init()
    made = node.Nightwatch(parameter_overrides=[Parameter("folder", value=str(tmp_path))])
    yield made
    made.destroy_node()
    rclpy.try_shutdown()


def test_two_visits(watch, monkeypatch):
    reports = []
    monkeypatch.setattr(watch._publisher, "publish", reports.append)
    watch._visit("gate", view(wall()))
    [first] = reports[-1].visits
    assert (first.place, first.visit, first.compared) == ("gate", 1, False)

    watch._visit("gate", view(wall(), box(1.8, 0.4)))
    [second] = reports[-1].visits
    assert (second.visit, second.compared, len(second.gone)) == (2, True, 0)
    [new] = second.appeared
    assert (new.x, new.y) == pytest.approx((1.8, 0.4), abs=0.1)
    assert second.photo.format == "jpeg"
    photo = cv2.imdecode(np.frombuffer(second.photo.data, np.uint8), cv2.IMREAD_COLOR)
    assert photo.shape[1] == 1000
