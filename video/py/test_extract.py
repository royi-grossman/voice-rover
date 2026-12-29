import tempfile
import unittest
from pathlib import Path

import extract
import synth


class Pure(unittest.TestCase):
    def test_sim_clock_interpolates_and_clamps(self):
        clock = extract.SimClock([(100.0, 0.0), (110.0, 8.0)])
        self.assertEqual(clock(105.0), 4.0)
        self.assertEqual(clock(99.0), 0.0)
        self.assertEqual(clock(200.0), 8.0)

    def test_stop_time_needs_half_a_second_of_stillness(self):
        odometry = [(0.0, 0.5, 0), (1.0, 0.0, 0), (1.2, 0.4, 0), (2.0, 0.0, 0), (2.6, 0.0, 0)]
        self.assertEqual(extract.stop_time(odometry, 0.5), 2.0)
        self.assertIsNone(extract.stop_time(odometry[:1], 0.0))

    def test_low_obstacle_pass_uses_the_gap_to_the_box_while_moving(self):
        layout = {"low_obstacles": [{"name": "p", "pose": [2, 1, 0], "size": [1.0, 1.0, 0.1]}]}
        frames = [{"t": i / 10, "poses": {"rover": [i / 10, 0, 0, 0]}} for i in range(60)]
        found = extract.low_obstacle_pass(frames, layout)
        self.assertEqual((found["name"], found["gap_m"]), ("p", 0.5))
        standing = [{"t": i, "poses": {"rover": [2, 0, 0, 0]}} for i in range(20)]
        self.assertIsNone(extract.low_obstacle_pass(standing, layout))


LAYOUT = Path(__file__).parents[2] / "src/rover_gazebo/config/warehouse.yaml"


class Bag(unittest.TestCase):
    """A small bag with the required topics, through the real reader."""

    def test_events_and_anchors(self):
        with tempfile.TemporaryDirectory() as folder:
            run = Path(folder)
            with (run / "run.mcap").open("wb") as stream:
                write(synth.Bag(stream))
            events = extract.extract(run, LAYOUT)
            self.assertFalse(events["synthetic"])
            operator = events["speech"][0]
            self.assertEqual((operator["text"], operator["action"]), ("Stop.", 3))
            # 0.2 s of silence, then 0.5 s of sound, paced at half real time.
            self.assertAlmostEqual(operator["start"], 1.1, places=2)
            self.assertAlmostEqual(operator["end"], 1.35, places=2)
            self.assertAlmostEqual(events["anchors"]["stop.still"], 1.6, places=2)
            self.assertAlmostEqual(events["metrics"]["stop_reaction_s"], 0.25, places=2)
            self.assertTrue((run / "derived" / operator["wav"]).exists())

    def test_a_missing_topic_is_named(self):
        with tempfile.TemporaryDirectory() as folder:
            run = Path(folder)
            with (run / "run.mcap").open("wb") as stream:
                bag = synth.Bag(stream)
                bag.add(0, "/clock", "rosgraph_msgs/msg/Clock", {"clock": {"sec": 0, "nanosec": 0}})
                bag.close()
            with self.assertRaisesRegex(SystemExit, "/voice/audio_in"):
                extract.extract(run, LAYOUT)


def write(bag):
    header = synth.header
    for i in range(61):
        t = i / 20
        bag.add(t, "/clock", "rosgraph_msgs/msg/Clock", {"clock": header(t)["stamp"]})
        speed = 0.5 if t < 1.6 else 0.0
        zero = {"x": 0.0, "y": 0.0, "z": 0.0}
        bag.add(t, "/odometry/filtered", "nav_msgs/msg/Odometry", {
            "header": header(t), "child_frame_id": "base",
            "pose": {"pose": synth.pose(min(t, 1.6) * 0.5, 0), "covariance": [0.0] * 36},
            "twist": {
                "twist": {"linear": {**zero, "x": speed}, "angular": zero},
                "covariance": [0.0] * 36,
            },
        })  # fmt: skip
    rate = 1000
    pcm = [0] * 200 + [5000] * 500 + [0] * 300
    for n in range(10):
        bag.add(1.0 + n * 0.05, "/voice/audio_in", "rover_interfaces/msg/AudioChunk", {
            "header": header(1), "sample_rate": rate, "last": n == 9,
            "samples": pcm[n * 100 : n * 100 + 100],
        })  # fmt: skip
    bag.add(1.4, "/voice/command", "rover_interfaces/msg/VoiceCommand", {
        "header": header(1.4), "transcript": "Stop.", "action": 3, "place": "", "confidence": 1.0,
    })  # fmt: skip
    bag.add(1.5, "/voice/audio_out", "rover_interfaces/msg/AudioChunk", {
        "header": header(1.5), "sample_rate": rate, "last": True, "samples": [100] * 100,
    })  # fmt: skip
    bag.add(1.45, "/voice/say", "std_msgs/msg/String", {"data": "Stopping."})
    bag.add(0, "/tf", "tf2_msgs/msg/TFMessage", {"transforms": []})
    bag.add(0, "/tf_static", "tf2_msgs/msg/TFMessage", {"transforms": []})
    bag.add(0, "/map", "nav_msgs/msg/OccupancyGrid", {
        "header": header(0), "data": [0],
        "info": {
            "map_load_time": header(0)["stamp"], "resolution": 0.1, "width": 1, "height": 1,
            "origin": synth.pose(0, 0),
        },
    })  # fmt: skip
    bag.add(0, "/places", "rover_interfaces/msg/PlaceArray", {"header": header(0), "places": []})
    bag.add(0, "/mission/status", "rover_interfaces/msg/MissionStatus", {
        "header": header(0), "state": 0, "place": "", "distance_remaining": 0.0, "detail": "",
    })  # fmt: skip
    bag.add(0, "/camera/image_raw/compressed", "sensor_msgs/msg/CompressedImage", {
        "header": header(0), "format": "jpeg", "data": b"x",
    })  # fmt: skip
    bag.close()


if __name__ == "__main__":
    unittest.main()
