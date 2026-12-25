"""Judging rates, missing nodes and load. No ROS in here."""

from __future__ import annotations

from collections.abc import Iterable

OK, WARN, ERROR = 0, 1, 2  # levels of diagnostic_msgs/DiagnosticStatus

# name shown: (topic, message type, expected Hz)
SENSORS = {
    "Lidar": ("scan", "LaserScan", 10.0),
    "IMU": ("imu/data", "Imu", 100.0),
    "Wheel odometry": ("wheel/odometry", "Odometry", 30.0),
    "Fused odometry": ("odometry/filtered", "Odometry", 30.0),
    "Camera": ("camera/image_raw", "Image", 10.0),
}

NODES = (
    "slam_toolbox",
    "ekf_filter_node",
    "planner_server",
    "controller_server",
    "bt_navigator",
    "velocity_smoother",
    "collision_monitor",
    "docking_server",
    "explorer",
    "mission",
    "places",
    "apriltag",
    "intent_node",
    "stop_node",
    "stt_node",
    "tts_node",
    "rosbridge_websocket",
)


def rate_level(hz: float, expected: float) -> tuple[int, str]:
    if hz <= 0:
        return ERROR, "no messages"
    if hz < 0.7 * expected:
        return WARN, f"slow: {hz:.0f} of {expected:.0f} Hz"
    return OK, f"{hz:.0f} Hz"


def nodes_level(running: Iterable[str], expected: Iterable[str] = NODES) -> tuple[int, str]:
    missing = sorted(set(expected) - set(running))
    if missing:
        return ERROR, "missing: " + ", ".join(missing)
    return OK, f"all {len(tuple(expected))} present"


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
