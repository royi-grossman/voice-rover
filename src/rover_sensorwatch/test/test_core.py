from rover_sensorwatch import core


def feed(watch, until, start=0.0, names=("lidar", "depth camera", "camera", "IMU"), step=0.1):
    now = start
    while now < until:
        for name in names:
            watch.heard(name, now)
        watch.check(now)
        now += step
    return now


def test_a_silent_sensor_is_noticed_and_has_to_be_steady_to_count_as_back():
    watch = core.Watch()
    feed(watch, 5.0)
    feed(watch, 7.0, 5.0, names=("depth camera", "camera", "IMU"))
    assert watch.missing == {"lidar"} and watch.rule() == core.STOP
    watch.heard("lidar", 7.0)
    assert watch.check(7.0) == ([], [])  # one message is not enough
    now = feed(watch, 8.5, 7.1)
    assert watch.missing == {"lidar"}
    feed(watch, 9.5, now)
    assert watch.missing == set() and watch.rule() == ""


def test_the_rule_is_the_strictest_one():
    watch = core.Watch()
    feed(watch, 3.0)
    feed(watch, 6.0, 3.0, names=("lidar", "depth camera", "camera"))
    assert watch.rule() == core.SLOW
    feed(watch, 9.0, 6.0, names=("lidar", "camera"))
    assert watch.missing == {"IMU", "depth camera"} and watch.rule() == core.STOP


def test_one_that_never_spoke_is_not_reported():
    assert core.Watch().check(100.0) == ([], [])


def test_the_words():
    assert core.report(["lidar"], [], core.STOP) == [
        "I've lost the lidar. I'm standing still until it is back."
    ]
    assert core.report([], ["IMU", "camera"], "") == ["The IMU and the camera are back."]
