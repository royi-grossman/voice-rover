"""Render video from a recording of film_record, at any frame rate and without time pressure.

The recorded poses are replayed into a copy of the high quality world that has no physics, one
simulation step per video frame, so every frame is complete however slow the renderer is. One
recording can be rendered again with other cameras. Writes <out>/<camera>.mp4.
"""

import argparse
import bisect
import json
import math
import os
import signal
import subprocess
import threading
import time
import xml.etree.ElementTree as ElementTree
from pathlib import Path

import numpy as np
from ament_index_python.packages import get_package_share_directory
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.image_pb2 import Image
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.world_control_pb2 import WorldControl
from gz.transport13 import Node

from rover_gazebo import cameras, gait, world_gen
from rover_gazebo import layout as layout_lib
from rover_gazebo.figures import part_messages
from rover_gazebo.film_chase import pose_message

SHARE = Path(get_package_share_directory("rover_gazebo"))


def turn(rpy) -> np.ndarray:
    (cr, cp, cy), (sr, sp, sy) = np.cos(rpy), np.sin(rpy)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])  # fmt: skip


def about(axis, angle: float) -> np.ndarray:
    """Rotation about a unit axis."""
    x, y, z = axis
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * k @ k


def rover_model(robot: str, pose, arm: bool = False) -> str:
    """The robot as a static, sensorless model with the mesh visuals of its description.

    Its joints stand as they do when it drives: the arm folded, the camera head tilted a little.
    """
    xacro = Path(get_package_share_directory("rover_description")) / "urdf/rover.urdf.xacro"
    urdf = ElementTree.fromstring(
        subprocess.run(
            ["xacro", str(xacro), "world_quality:=high", f"arm:={str(arm).lower()}"],
            check=True,
            capture_output=True,
            text=True,
        ).stdout
    )

    def numbers(element, name):
        text = element.get(name) if element is not None else None
        return np.array([float(v) for v in text.split()] if text else [0.0, 0.0, 0.0])

    start = {}
    for joint in urdf.findall("ros2_control/joint"):
        value = joint.find("state_interface[@name='position']/param[@name='initial_value']")
        if value is not None:
            start[joint.get("name")] = float(value.text)
    parents = {}
    for joint in urdf.findall("joint"):
        origin, axis = joint.find("origin"), joint.find("axis")
        xyz, rotation = numbers(origin, "xyz"), turn(numbers(origin, "rpy"))
        value = start.get(joint.get("name"), 0.0)
        if joint.get("type") == "revolute":
            rotation = rotation @ about(numbers(axis, "xyz"), value)
        elif joint.get("type") == "prismatic":
            xyz = xyz + rotation @ numbers(axis, "xyz") * value
        parents[joint.find("child").get("link")] = (joint.find("parent").get("link"), xyz, rotation)
    visuals = []
    for link in urdf.findall("link"):
        for n, visual in enumerate(link.findall("visual")):
            mesh = visual.find("geometry/mesh")
            if mesh is None:
                continue
            name, origin = link.get("name"), visual.find("origin")
            xyz, rotation = numbers(origin, "xyz"), turn(numbers(origin, "rpy"))
            while name in parents:
                name, offset, by = parents[name]
                xyz, rotation = offset + by @ xyz, by @ rotation
            rpy = (
                math.atan2(rotation[2, 1], rotation[2, 2]),
                math.asin(max(-1.0, min(1.0, -rotation[2, 0]))),
                math.atan2(rotation[1, 0], rotation[0, 0]),
            )
            where = " ".join(f"{v:.6f}" for v in (*xyz, *rpy))
            scale = f"<scale>{mesh.get('scale')}</scale>" if mesh.get("scale") else ""
            visuals.append(
                f'<visual name="{link.get("name")}_{n}"><pose>{where}</pose><geometry><mesh>'
                f"<uri>{mesh.get('filename')}</uri>{scale}</mesh></geometry></visual>"
            )
    x, y, z, yaw = pose
    return (
        f'<model name="{robot}"><static>true</static><pose>{x} {y} {z} 0 0 {yaw}</pose>'
        f'<link name="link">{"".join(visuals)}</link></model>'
    )


class Recording:
    """Poses at any time, interpolated between the recorded ones."""

    def __init__(self, path: Path):
        frames = [json.loads(line) for line in path.read_text().splitlines() if line]
        if not frames:
            raise SystemExit(f"{path} holds no poses")
        self.series: dict[str, list] = {}
        for frame in frames:
            for name, pose in frame["poses"].items():
                self.series.setdefault(name, []).append((frame["t"], pose))
        self.start, self.end = frames[0]["t"], frames[-1]["t"]

    def at(self, name: str, t: float) -> list[float]:
        series = self.series[name]
        i = bisect.bisect_left(series, t, key=lambda item: item[0])
        if i == 0 or i == len(series):
            return series[min(i, len(series) - 1)][1]
        (t0, a), (t1, b) = series[i - 1], series[i]
        k = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
        result = [u + (v - u) * k for u, v in zip(a[:3], b[:3], strict=True)]
        return [*result, a[3] + math.remainder(b[3] - a[3], math.tau) * k]


class Frames:
    """The newest image of every camera, by the frame index in its time stamp."""

    def __init__(self, node: Node, names, fps: float):
        self.fps = fps
        self.images = {}
        self.arrived = threading.Condition()
        for name in names:
            node.subscribe(Image, f"/film/{name}", self.receiver(name))

    def receiver(self, name):
        def receive(msg: Image):
            stamp = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
            with self.arrived:
                self.images[name] = (round(stamp * self.fps), msg.width, msg.height, msg.data)
                self.arrived.notify_all()

        return receive

    def wait(self, names, index: int, timeout: float) -> bool:
        with self.arrived:
            return self.arrived.wait_for(
                lambda: all(self.images.get(n, (-1,))[0] >= index for n in names), timeout
            )


def encoder(path: Path, width: int, height: int, fps: float) -> subprocess.Popen:
    return subprocess.Popen(
        ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
         "-s", f"{width}x{height}", "-r", str(fps), "-i", "-", "-c:v", "libx264",
         "-crf", "17", "-preset", "medium", "-pix_fmt", "yuv420p", str(path)],
        stdin=subprocess.PIPE,
    )  # fmt: skip


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--cameras", default="chase", help="comma-separated, or all")
    parser.add_argument("--fps", type=float, default=30.0)
    parser.add_argument("--start", type=float, default=0.0, help="seconds into the recording")
    parser.add_argument("--duration", type=float, help="default: to the end")
    parser.add_argument("--arm", action="store_true", help="the run was made with the arm")
    parser.add_argument("--png", action="store_true", help="also keep the last frame as PNG")
    parser.add_argument("--layout", type=Path, default=SHARE / "config/warehouse.yaml")
    args = parser.parse_args()

    layout = layout_lib.load(args.layout)
    film = cameras.load(SHARE / "config/film.yaml")
    film["cameras"].update(layout.get("film_cameras", {}))
    film["image"]["rate"] = args.fps
    wanted = cameras.names(film, args.cameras)
    recording = Recording(args.recording)
    args.out.mkdir(parents=True, exist_ok=True)

    path = world_gen.generate(
        layout,
        args.out / "world",
        people=True,
        quality="high",
        arm=args.arm,
        share=SHARE,
    )
    begin = recording.start + args.start
    movers = [m["name"] for m in layout["people"] + layout.get("vehicles", [])]
    movers = [name for name in movers if name in recording.series]
    # One step per frame; the cameras render on every step.
    cameras_sdf = "".join(cameras.camera_model(name, film) for name in wanted)
    cameras_sdf = cameras_sdf.replace(f"<update_rate>{args.fps}</update_rate>", "")
    world = path.read_text().replace(
        "<max_step_size>0.004</max_step_size>", f"<max_step_size>{1 / args.fps}</max_step_size>"
    )
    # Physics only carries out the pose commands: without gravity nothing drifts in between.
    world = world.replace("<physics name=", "<gravity>0 0 0</gravity>\n    <physics name=")
    robots = sorted(name for name in recording.series if name.startswith("rover"))
    extra = cameras_sdf + "".join(rover_model(r, recording.at(r, begin), args.arm) for r in robots)
    path.write_text(world.replace("  </world>", extra + "\n  </world>"))

    node = Node()
    frames = Frames(node, wanted, args.fps)
    log = (args.out / "gz.log").open("w")
    sim = subprocess.Popen(
        ["gz", "sim", "-s", "--headless-rendering", str(path)],
        stdout=log,
        stderr=log,
        start_new_session=True,
    )

    def request(service, message, kind, timeout=10000):
        ok, reply = node.request(f"/world/warehouse/{service}", message, kind, Boolean, timeout)
        return ok and reply.data

    chase = cameras.Chase(film["cameras"]["chase"], layout) if "chase" in wanted else None
    people = [p["name"] for p in layout["people"] if p["name"] in movers]
    figures = {name: gait.Figure(name) for name in people}
    for n in range(int(2 * args.fps)):  # let them find their stride before the first frame
        t = begin - 2 + n / args.fps
        for name, figure in figures.items():
            x, y, _, yaw = recording.at(name, t)
            figure.update(t, x, y, yaw)
    end = recording.end if args.duration is None else min(begin + args.duration, recording.end)
    count = max(1, int((end - begin) * args.fps))
    encoders = {}
    try:
        deadline = time.monotonic() + 60
        while not any("warehouse/control" in s for s in node.service_list()):
            if time.monotonic() > deadline or sim.poll() is not None:
                raise SystemExit(f"Gazebo did not start, see {args.out / 'gz.log'}")
            time.sleep(0.2)
        # The first frames load meshes and textures: render some before keeping any.
        warm_up, step = 4, 0
        started = time.monotonic()
        for n in range(-warm_up, count):
            t = begin + max(n, 0) / args.fps
            moves = Pose_V()
            for name in [*robots, *movers]:
                x, y, z, yaw = recording.at(name, t)
                moves.pose.append(pose_message(name, (x, y, z, 0.0, 0.0, yaw)))
                if name in figures:
                    moves.pose.extend(part_messages(figures[name], t, x, y, yaw))
            if chase:
                x, y, _, yaw = recording.at(robots[0], t)
                dt = 1 / args.fps if n > 0 else 0.0
                moves.pose.append(pose_message("film_chase", chase.update(x, y, yaw, dt)))
            if not request("set_pose_vector", moves, Pose_V):
                raise SystemExit("set_pose_vector failed")
            step += 1
            if not request("control", WorldControl(pause=True, multi_step=1), WorldControl):
                raise SystemExit("step failed")
            if not frames.wait(wanted, step, 120 if n < 0 else 30):
                raise SystemExit(
                    f"no image for frame {n}: {[frames.images.get(c, (-1,))[0]
                                 for c in wanted]} < {step}"
                )
            if n < 0:
                continue
            for name in wanted:
                _, width, height, data = frames.images[name]
                if name not in encoders:
                    encoders[name] = encoder(args.out / f"{name}.mp4", width, height, args.fps)
                encoders[name].stdin.write(data)
        seconds = time.monotonic() - started
        print(f"{count} frames x {len(wanted)} cameras in {seconds:.1f} s")
        if args.png:
            for name in wanted:
                _, width, height, data = frames.images[name]
                subprocess.run(
                    ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
                     "-s", f"{width}x{height}", "-i", "-", "-frames:v", "1",
                     str(args.out / f"{name}.png")],
                    input=data,
                    check=True,
                )  # fmt: skip
    finally:
        for process in encoders.values():
            process.stdin.close()
            process.wait()
        try:
            if sim.poll() is None:
                os.killpg(sim.pid, signal.SIGTERM)
            sim.wait(10)
        except subprocess.TimeoutExpired:
            os.killpg(sim.pid, signal.SIGKILL)


if __name__ == "__main__":
    main()
