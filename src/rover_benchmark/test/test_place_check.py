"""place_check judges by what the simulator says is true."""

import json
import math
from types import SimpleNamespace

from rover_benchmark import judge, place_check
from rover_gazebo import layout as layout_lib
from rover_gazebo.box_placer import Table

TABLE = Table(layout_lib.Box("table", -3.2, -7.75, math.pi / 2, 0.4, 0.7, 0.425))
WISH = SimpleNamespace(along=0.2, inset=0.08)


def test_a_box_is_where_it_was_put_or_not():
    x, y = TABLE.world(WISH.along, WISH.inset)
    assert place_check.stands_there(TABLE, (x, y, 0.425, 1.0), WISH)
    assert not place_check.stands_there(TABLE, (x + 0.05, y, 0.425, 1.0), WISH)
    assert not place_check.stands_there(TABLE, (x, y, 0.0, 1.0), WISH)  # it fell off
    assert not place_check.stands_there(TABLE, (x, y, 0.425, 0.0), WISH)  # it lies on its side


def test_a_box_that_rolled_over_and_stood_up_again_does_not_pass(capsys):
    for tilt, ok in ((judge.MAX_TILT - 1, True), (judge.MAX_TILT + 1, False)):
        check = SimpleNamespace(
            names={"red_box": "red box"},
            round=lambda item, place: {"ok": True},
            largest_tilts=lambda tilt=tilt: {"red box": tilt},
        )
        (result,) = place_check.PlaceCheck.rounds(check, 1)
        assert result["ok"] is ok and result["largest_tilt_deg"] == {"red box": tilt}
    assert json.loads(capsys.readouterr().out.splitlines()[-1])["ok"] is False
