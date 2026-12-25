from pathlib import Path

from rover_gazebo import lamps

URDF = Path(__file__).parents[2] / "rover_description/urdf/rover.urdf.xacro"


def test_every_lamp_is_on_the_robot():
    urdf = URDF.read_text()
    for name in (lamp for group in lamps.LAMPS.values() for lamp in group):
        assert f'name="{name}"' in urdf, name


def test_request_names_the_link_and_its_visual():
    sent = lamps.request("status_left", (0.0, 1.0, 0.0))
    assert (sent.name, sent.parent_name) == ("status_left_link_visual", "status_left_link")
    assert (sent.material.emissive.g, sent.material.emissive.a) == (1.0, 1.0)
