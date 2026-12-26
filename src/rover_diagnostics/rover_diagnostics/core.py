"""Judging rates, missing nodes, Nav2's servers and load. No ROS in here."""

from __future__ import annotations

from collections.abc import Iterable, Mapping

OK, WARN, ERROR = 0, 1, 2  # levels of diagnostic_msgs/DiagnosticStatus

# name shown: (topic, message type, expected Hz)
SENSORS = {
    "Lidar": ("scan", "LaserScan", 10.0),
    "IMU": ("imu/data", "Imu", 100.0),
    "Wheel odometry": ("wheel/odometry", "Odometry", 30.0),
    "Fused odometry": ("odometry/filtered", "Odometry", 30.0),
    "Camera": ("camera/image_raw", "Image", 10.0),
}

# Nodes that have to be there, by the part of the robot they belong to. Nav2's servers are asked
# for their state instead, see NAV2.
NODES = {
    "Wheel nodes": ("controller_manager", "command_stamper"),
    "Localisation nodes": ("ekf_filter_node", "slam_toolbox"),
    "Perception nodes": ("apriltag", "places"),
    "Mission nodes": ("mission", "explorer"),
    "Operator nodes": ("stt_node", "intent_node", "stop_node", "tts_node", "rosbridge_websocket"),
}
# Only with the arm.
ARM_NODES = {"Arm nodes": ("arm", "move_group")}

WHEEL_CONTROLLERS = ("joint_state_broadcaster", "wheel_controller")
ARM_CONTROLLERS = ("arm_controller", "gripper_controller")

# What has to be active before the robot can drive; the order of navigation.launch.py.
NAV2 = (
    "controller_server",
    "planner_server",
    "behavior_server",
    "bt_navigator",
    "velocity_smoother",
    "collision_monitor",
    "docking_server",
)


class Servers:
    """Whether every server of Nav2 is active, by asking each for its state again and again.

    Nav2's own "Nav2 Health" cannot be used: its lifecycle manager notices that a server has died,
    then waits for ever for that server's answer, and goes on reporting that all are active.
    """

    def __init__(self, names: Iterable[str] = NAV2, patience: int = 4):
        """`patience`: rounds without an answer before a server counts as dead. Rounds and not
        seconds, so that a computer that stalled as a whole is not taken for a dead server."""
        self._patience = patience
        self._states = dict.fromkeys(names, "not started")
        self._unanswered = dict.fromkeys(self._states, 0)
        self._started = False

    def asked(self, name: str) -> bool:
        """A new round. True if the last question has waited long enough to be asked again."""
        self._unanswered[name] += 1
        return self._unanswered[name] > self._patience

    def answered(self, name: str, state: str) -> None:
        self._unanswered[name] = 0
        self._states[name] = state

    def level(self) -> tuple[int, str]:
        silent = [n for n, rounds in self._unanswered.items() if rounds > self._patience]
        idle = [n for n, state in self._states.items() if state != "active" and n not in silent]
        if not silent and not idle:
            self._started = True
            return OK, f"all {len(self._states)} servers active"
        if not self._started:
            return WARN, "starting: " + ", ".join(silent + idle)
        problems = [f"{n} does not answer" for n in silent]
        problems += [f"{n} is {self._states[n]}" for n in idle]
        return ERROR, ", ".join(problems)


def rate_level(hz: float, expected: float) -> tuple[int, str]:
    if hz <= 0:
        return ERROR, "no messages"
    if hz < 0.7 * expected:
        return WARN, f"slow: {hz:.0f} of {expected:.0f} Hz"
    return OK, f"{hz:.0f} Hz"


def nodes_level(running: Iterable[str], expected: Iterable[str]) -> tuple[int, str]:
    missing = sorted(set(expected) - set(running))
    if missing:
        return ERROR, "missing: " + ", ".join(missing)
    return OK, f"all {len(tuple(expected))} present"


def controllers_level(states: Mapping[str, str] | None, expected: Iterable[str]) -> tuple[int, str]:
    """`states` by controller, as controller_manager reports them; it calls inactive ones "OK"."""
    if states is None:
        return WARN, "no report from controller_manager yet"
    idle = [n for n in expected if states.get(n) != "active"]
    if idle:
        return ERROR, ", ".join(f"{n} is {states.get(n, 'not loaded')}" for n in idle)
    return OK, f"all {len(tuple(expected))} active"


def cpu_percent(before: str, after: str) -> float:
    """Busy share of all cores between two first lines of /proc/stat."""
    a = [int(v) for v in before.split()[1:9]]
    b = [int(v) for v in after.split()[1:9]]
    total = sum(b) - sum(a)
    idle = (b[3] + b[4]) - (a[3] + a[4])
    return 100.0 * (total - idle) / total if total > 0 else 0.0


def load_level(cpu: float, memory: float) -> tuple[int, str]:
    text = f"CPU {cpu:.0f} %, memory {memory:.0f} %"
    return (WARN if cpu > 90 or memory > 90 else OK), text


def memory_percent(meminfo: str) -> float:
    values = {line.split(":")[0]: int(line.split()[1]) for line in meminfo.splitlines()}
    return 100.0 * (1 - values["MemAvailable"] / values["MemTotal"])
