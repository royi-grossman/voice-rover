import math

import pytest

from rover_gazebo.sensor_model import WheelOdometryModel


def test_scale_errors_accumulate_into_drift():
    model = WheelOdometryModel(1.02, 1.0, 0.0, 0.0, seed=0)
    for _ in range(300):
        model.update(0.5, 0.0, 1 / 30)
    assert model.x == pytest.approx(5.1)
    assert model.y == pytest.approx(0.0)


def test_turning_on_the_spot_keeps_position():
    model = WheelOdometryModel(1.0, 0.97, 0.0, 0.0, seed=0)
    for _ in range(100):
        model.update(0.0, math.pi / 2, 0.01)
    assert model.yaw == pytest.approx(0.97 * math.pi / 2)
    assert model.x == 0.0
