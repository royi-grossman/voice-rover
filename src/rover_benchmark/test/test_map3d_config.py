"""The 3D map is off unless asked for, and built from the robot's own camera."""

from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def test_off_by_default():
    text = (ROOT / "rover_bringup/launch/rover.launch.py").read_text()
    start = text.index('"map3d",')
    assert 'default_value="false"' in text[start : start + 60]


def test_fed_by_the_depth_camera_only():
    text = (ROOT / "rover_bringup/launch/map3d.launch.py").read_text()
    assert '("cloud_in", "/camera/points")' in text
    assert "ground_truth" not in text
