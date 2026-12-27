"""The mission's settings against those of the place registry."""

from pathlib import Path

import yaml

SOURCES = Path(__file__).parents[2]


def parameters(path: str) -> dict:
    (node,) = yaml.safe_load((SOURCES / path).read_text()).values()
    return node["ros__parameters"]


def test_every_sign_the_registry_can_read_is_worth_a_search() -> None:
    places = yaml.safe_load((SOURCES / "rover_places/config/places.yaml").read_text())["places"]
    signs = parameters("rover_mission/config/mission.yaml")["sign_names"]
    assert signs == places["ros__parameters"]["tags.names"]
