"""Motor sound for a film, made from how fast the joints really turned in the simulator.

    ros2 run rover_gazebo film_sound out/joints.jsonl                  records until Ctrl-C
    ros2 run rover_gazebo film_sound out/joints.jsonl --wav sound.wav --start 42.0 --duration 20

Gazebo has no sound. Every motor hums in proportion to its speed: a joint that stands still is
silent, and nothing is heard that did not move. The tone itself is invented, not a recording of a
real robot, and a film with it has to say so.
"""

import argparse
import json
import math
import wave
from pathlib import Path

import numpy as np

RATE = 44100
STILL = 0.004  # of a motor's full speed: what a controller that holds still trembles by


class Motor:
    def __init__(self, full: float, low: float, high: float, volume: float):
        self.full, self.low, self.high, self.volume = full, low, high, volume


# Full speed in rad/s or m/s, the tone in Hz near standstill and at full speed, loudness.
MOTORS = {
    "arm_pan_joint": Motor(1.6, 70, 330, 0.9),
    "arm_shoulder_joint": Motor(1.2, 55, 290, 1.0),
    "arm_elbow_joint": Motor(1.4, 65, 350, 0.9),
    "arm_roll_joint": Motor(2.0, 90, 460, 0.5),
    "arm_wrist_joint": Motor(2.0, 95, 520, 0.6),
    "arm_tool_joint": Motor(2.4, 110, 600, 0.4),
    "gripper_left_joint": Motor(0.15, 160, 700, 0.5),
    "gripper_right_joint": Motor(0.15, 165, 720, 0.5),
    "left_wheel_joint": Motor(8.0, 40, 210, 0.7),
    "right_wheel_joint": Motor(8.0, 41, 214, 0.7),
}


def hum(motor: Motor, speed: np.ndarray, noise: np.ndarray) -> np.ndarray:
    """The sound of one motor. `speed` has a value for every sample."""
    share = np.clip(np.abs(speed) / motor.full, 0, 1)
    phase = np.cumsum(motor.low + (motor.high - motor.low) * share) * math.tau / RATE
    tone = np.sin(phase) + 0.45 * np.sin(2 * phase + 0.6) + 0.22 * np.sin(5 * phase + 1.1)
    loud = np.clip((share - STILL) / 0.25, 0, 1) ** 0.7
    return motor.volume * loud * (tone + 0.25 * noise)


def synthesise(times, speeds: dict[str, list[float]], start: float, duration: float) -> np.ndarray:
    """Samples between -1 and 1 for a stretch of the recording, in simulated time."""
    clock = start + np.arange(round(duration * RATE)) / RATE
    noise = np.random.default_rng(1).normal(0, 1, len(clock))
    noise = np.convolve(noise, np.full(24, 1 / 24), mode="same") * 4  # a soft hiss, not a sharp one
    sound = np.zeros(len(clock))
    for name, motor in MOTORS.items():
        if name in speeds:
            sound += hum(motor, np.interp(clock, times, speeds[name]), noise)
    return np.tanh(0.16 * sound)


def record(path: Path) -> None:
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from sensor_msgs.msg import JointState

    rclpy.init()
    node = rclpy.create_node("film_sound")
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w") as out:

        def on_joints(msg: JointState) -> None:
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            speeds = {
                n: round(v, 5)
                for n, v in zip(msg.name, msg.velocity, strict=False)
                if n in MOTORS and math.isfinite(v)
            }
            if speeds:
                out.write(json.dumps({"t": round(stamp, 4), "speeds": speeds}) + "\n")

        node.create_subscription(JointState, "joint_states", on_joints, 100)
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
    rclpy.try_shutdown()


def load(path: Path) -> tuple[list[float], dict[str, list[float]]]:
    """Times and speeds. Wheels and arm may come in separate messages: the last speed holds."""
    times, rows, last = [], [], {}
    for line in path.read_text().splitlines():
        try:
            entry = json.loads(line)
        except json.JSONDecodeError:  # the last line, when the recording was cut off
            continue
        if times and entry["t"] < times[-1]:
            continue
        last = {**last, **entry["speeds"]}
        times.append(entry["t"])
        rows.append(last)
    if not rows:
        raise SystemExit(f"{path} holds no joint speeds")
    return times, {name: [row.get(name, 0.0) for row in rows] for name in last}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    parser.add_argument("--wav", type=Path, help="make this sound file instead of recording")
    parser.add_argument("--start", type=float, help="simulated time; default: the beginning")
    parser.add_argument("--duration", type=float, help="seconds; default: to the end")
    args, _ = parser.parse_known_args()
    if not args.wav:
        return record(args.recording)
    times, speeds = load(args.recording)
    start = times[0] if args.start is None else args.start
    sound = synthesise(times, speeds, start, args.duration or times[-1] - start)
    with wave.open(str(args.wav), "wb") as out:
        out.setnchannels(1)
        out.setsampwidth(2)
        out.setframerate(RATE)
        out.writeframes((sound * 32000).astype("<i2").tobytes())


if __name__ == "__main__":
    main()
