"""Where the time goes: beside any other check, splits its simulated time by what the robot did.

    ros2 run rover_benchmark time_split --out out/time_split &
    ros2 run rover_benchmark explore_check --seed 1

Writes ten lines a second to track.csv until it is ended (SIGINT) or the simulation is gone.
Again from such a file, without a simulation: time_split --read out/time_split/track.csv
"""

import argparse
import csv
import json
import math
from pathlib import Path

RATE = 10.0  # samples per simulated second
STANDS, TURNS = 0.03, 0.08  # m/s and rad/s: slower is standing
AT_SPEED = 0.9  # of the top speed
COLUMNS = ("t", "x", "y", "yaw", "v", "w", "asked_v", "asked_w", "sent_v", "sent_w",
           "guard", "state", "detail", "stowed")  # fmt: skip


def kind(row: dict, top: float) -> str:
    """What the robot was doing in one line of the track."""
    v, w = abs(float(row["v"])), abs(float(row["w"]))
    if row["state"] == "HANDLING":
        return "arm work"
    if v < STANDS:
        if w >= TURNS:
            return "turning on the spot"
        asked = abs(float(row["asked_v"])) >= STANDS or abs(float(row["asked_w"])) >= TURNS
        return "standing, held by the collision monitor" if asked and row["guard"] else "standing"
    if v >= AT_SPEED * top:
        return "at speed"
    if row["guard"]:
        return "slowed by the collision monitor"
    return "slower: corners, narrow places, starting and stopping"


def split(rows: list[dict], top: float) -> dict:
    """Seconds and metres of every kind, between the first and the last movement."""
    moving = [i for i, r in enumerate(rows)
              if kind(r, top) not in ("standing", "standing, held by the collision monitor")]  # fmt: skip
    if not moving:
        return {}
    rows = rows[moving[0] : moving[-1] + 2]
    result, stops, before = {}, 0, ""
    for a, b in zip(rows, rows[1:], strict=False):
        doing = kind(a, top)
        entry = result.setdefault(doing, {"seconds": 0.0, "metres": 0.0})
        entry["seconds"] += float(b["t"]) - float(a["t"])
        entry["metres"] += math.hypot(
            float(b["x"]) - float(a["x"]), float(b["y"]) - float(a["y"])
        )
        stops += doing.startswith("standing") and not before.startswith("standing")
        before = doing
    total = sum(e["seconds"] for e in result.values())
    for entry in result.values():
        entry["share"] = round(entry["seconds"] / total, 3)
        entry["seconds"], entry["metres"] = round(entry["seconds"], 1), round(entry["metres"], 1)
    order = sorted(result.items(), key=lambda e: -e[1]["seconds"])
    metres = sum(e["metres"] for e in result.values())
    return {"seconds": round(total, 1), "metres": round(metres, 1), "stops": stops,
            "top_speed": top, "kinds": dict(order)}  # fmt: skip


def record(path: Path) -> None:
    import rclpy
    from geometry_msgs.msg import Twist
    from nav2_msgs.msg import CollisionMonitorState
    from nav_msgs.msg import Odometry
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, QoSProfile

    from rover_interfaces.msg import ArmState, MissionStatus

    states = {
        getattr(MissionStatus, n): n
        for n in ("IDLE", "NAVIGATING", "EXPLORING", "PAUSED", "SUCCEEDED", "FAILED", "DOCKING",
                  "CHARGING", "UNDOCKING", "FOLLOWING", "HANDLING")
    }  # fmt: skip
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    rclpy.init()
    node = Node("time_split", parameter_overrides=[Parameter("use_sim_time", value=True)])
    now = dict.fromkeys(COLUMNS, "")
    now.update(asked_v=0.0, asked_w=0.0, sent_v=0.0, sent_w=0.0, stowed=1)
    with path.open("w", newline="") as file:
        writer = csv.DictWriter(file, COLUMNS)
        writer.writeheader()
        last = [-1.0]

        def on_truth(msg: Odometry) -> None:
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if t - last[0] < 1 / RATE - 1e-3:
                return
            last[0] = t
            p, q, twist = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            now.update(
                t=round(t, 2), x=round(p.x, 3), y=round(p.y, 3), yaw=round(yaw, 3),
                v=round(math.copysign(math.hypot(twist.linear.x, twist.linear.y), twist.linear.x),
                        3), w=round(twist.angular.z, 3),
            )  # fmt: skip
            writer.writerow(now)
            file.flush()

        def on_twist(name: str):
            return lambda msg: now.update(
                {f"{name}_v": round(msg.linear.x, 3), f"{name}_w": round(msg.angular.z, 3)}
            )

        def on_status(msg: MissionStatus) -> None:
            now.update(state=states.get(msg.state, msg.state), detail=msg.detail)

        def on_guard(msg: CollisionMonitorState) -> None:
            now.update(guard=msg.polygon_name if msg.action_type else "")

        node.create_subscription(Odometry, "ground_truth/odom", on_truth, 20)
        node.create_subscription(Twist, "cmd_vel_nav", on_twist("asked"), 10)
        node.create_subscription(Twist, "cmd_vel", on_twist("sent"), 10)
        node.create_subscription(CollisionMonitorState, "collision_monitor_state", on_guard, 10)
        node.create_subscription(MissionStatus, "mission/status", on_status, latched)
        node.create_subscription(
            ArmState, "arm/state", lambda m: now.update(stowed=int(m.stowed)), latched
        )
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("out/time_split"))
    parser.add_argument("--read", type=Path, help="only split a track recorded earlier")
    parser.add_argument("--top", type=float, default=0.6, help="m/s, the top speed of the run")
    args = parser.parse_args()
    path = args.read or args.out / "track.csv"
    if not args.read:
        args.out.mkdir(parents=True, exist_ok=True)
        record(path)
    with path.open(newline="") as file:
        result = split(list(csv.DictReader(file)), args.top)
    path.with_suffix(".json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
