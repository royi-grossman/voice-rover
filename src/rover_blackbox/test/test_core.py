from pathlib import Path

import pytest

from rover_blackbox import core

NS = 1_000_000_000


def knock(commands, at=1.0, x=-7.0):
    contact = core.Contact(4.0)
    for t, v in commands:
        contact.command(v, t)
    contact.imu(x, 0.0, at)
    return contact.felt(at + 0.3)


def test_a_knock_is_felt_while_the_command_is_steady():
    steady = [(0.5 + 0.05 * i, 0.4) for i in range(16)]
    assert knock(steady)
    assert not knock(steady, x=2.0)


def test_braking_and_reversing_are_not_knocks():
    steady = [(0.5 + 0.05 * i, 0.4) for i in range(10)]
    assert not knock([*steady, (1.05, 0.05)])  # the braking command arrives after the spike
    assert not knock([(1.01, -0.3), (1.06, -0.3)])  # starting to reverse from rest
    assert knock([])  # pushed while standing still
    assert not knock([(0.2 + 0.05 * i, -0.3) for i in range(5)])  # the commands stopped coming


def stalls(speed, moved_per_second, seconds=2.0):
    stall, found = core.Stall(), False
    for i in range(int(seconds * 20)):
        now = i * 0.05
        stall.command(speed, now)
        if i % 2 == 0:
            found |= stall.scan([3.0 - moved_per_second * now] * 360, now)
    return found


def test_pushing_is_felt_when_the_picture_does_not_change():
    assert stalls(0.5, 0.0)
    assert stalls(-0.3, 0.0)
    assert not stalls(0.5, 0.4)  # driving
    assert not stalls(0.1, 0.0)  # barely told to move
    assert not stalls(0.0, 0.0)  # standing


def test_saving_waits_for_the_aftermath_and_counts_close_reasons_once():
    trigger = core.Trigger(after=3.0, quiet=20.0)
    assert trigger.reason("stop", 10.0)
    assert not trigger.reason("contact", 11.0)  # the same file holds it
    assert not trigger.due(12.9)
    assert trigger.due(13.0) and trigger.why == "stop"
    assert not trigger.due(14.0)
    assert trigger.reason("contact", 15.0)  # something else
    assert trigger.due(18.0)
    assert not trigger.reason("stop", 20.0)
    assert trigger.reason("stop", 34.0)


def test_only_the_last_minute_is_kept_in_order():
    messages = [("/scan", b"c", 100 * NS), ("/tf", b"a", 10 * NS), ("/tf", b"b", 45 * NS)]
    assert [m[1] for m in core.last(messages, 60.0)] == [b"b", b"c"]
    assert core.last([], 60.0) == []


def test_the_recorder_runs_in_snapshot_mode_without_the_latched_topics():
    command = core.recorder_command(Path("x"), 1000, True)
    assert "--snapshot-mode" in command and "--use-sim-time" in command
    assert set(core.RING) <= set(command)
    assert not set(core.LATCHED) & set(command)


def test_trim_keeps_the_end_and_puts_the_latched_messages_first(tmp_path):
    rosbag2_py = pytest.importorskip("rosbag2_py")
    converter = rosbag2_py.ConverterOptions("", "")
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(tmp_path / "in"), storage_id="mcap"), converter)
    writer.create_topic(rosbag2_py.TopicMetadata(0, "/said", "std_msgs/msg/String", "cdr"))
    for second in range(100):
        writer.write("/said", b"data", second * NS)
    del writer

    source, target = next((tmp_path / "in").glob("*.mcap")), tmp_path / "out.mcap"
    latched = {"/map": ("nav_msgs/msg/OccupancyGrid", b"m")}
    count, seconds = core.trim([source], target, 60.0, latched)
    assert count == 62 and seconds == pytest.approx(60.0)

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(target), storage_id="mcap"), converter)
    read = []
    while reader.has_next():
        read.append(reader.read_next())
    assert sorted(m[0] for m in read).count("/map") == 1
    assert min(m[2] for m in read) == 39 * NS
    assert not list(tmp_path.glob("out.part*"))


def test_taking_the_wheel_is_told_apart_from_a_stop_by_the_same_words():
    teleop = Path(__file__).parents[2] / "rover_teleop/rover_teleop/node.py"
    assert f'TAKEOVER = "{core.TAKEOVER}"' in teleop.read_text()
