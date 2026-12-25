from rover_lights import core


def test_colour_follows_the_state_and_headlamps_only_while_driving():
    assert core.lamps(core.NAVIGATING) == (core.GREEN, core.HEADLAMP)
    assert core.lamps(0) == (core.WHITE, core.DARK)
    assert core.lamps(core.PAUSED) == (core.AMBER, core.DARK)
    assert core.lamps(core.FAILED)[0] == core.RED
    assert core.lamps(core.HANDLING)[0] == core.ORANGE
