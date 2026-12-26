"""Nav2 must listen to the topics the zones node publishes."""

from pathlib import Path

import yaml

CONFIG = Path(__file__).parents[2] / "rover_navigation/config/nav2.yaml"


def test_costmaps_read_the_zone_filters():
    config = yaml.safe_load(CONFIG.read_text())
    local = config["local_costmap"]["local_costmap"]["ros__parameters"]
    overall = config["global_costmap"]["global_costmap"]["ros__parameters"]
    for costmap in (local, overall):
        assert "keepout_filter" in costmap["filters"]
        assert costmap["keepout_filter"]["filter_info_topic"] == "/zones/keepout_info"
    assert local["speed_filter"]["filter_info_topic"] == "/zones/slow_info"
    assert local["speed_filter"]["speed_limit_topic"] == "/speed_limit"
