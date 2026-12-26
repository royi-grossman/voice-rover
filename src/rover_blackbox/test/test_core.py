from pathlib import Path

import pytest
from rover_blackbox import core

NS = 1_000_000_000


def test_a_knock_is_felt_and_driving_is_not():
    contact = core.Contact(6.0)
    assert not contact.felt(2.5, 1.0)
    assert contact.felt(-7.0, 0.0)
    assert contact.felt(4.5, 4.5)


def test_saving_waits_for_the_aftermath_and_counts_close_reasons_once():
    trigger = core.Trigger(after=3.0, quiet=20.0)
    assert trigger.reason("contact", 10.0)
    assert not trigger.reason("mission failed", 11.0)
    assert not trigger.due(12.9)
    assert trigger.due(13.0) and trigger.why == "contact"
    assert not trigger.due(14.0)
    assert not trigger.reason("stop", 20.0)  # still in the file just written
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
    count, seconds = core.trim(source, target, 60.0, {"/map": ("nav_msgs/msg/OccupancyGrid", b"m")})
    assert (count, seconds) == (62, 60.0)

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(target), storage_id="mcap"), converter)
    read = []
    while reader.has_next():
        read.append(reader.read_next())
    assert sorted(m[0] for m in read).count("/map") == 1
    assert min(m[2] for m in read) == 39 * NS
    assert not list(tmp_path.glob("out.part*"))
