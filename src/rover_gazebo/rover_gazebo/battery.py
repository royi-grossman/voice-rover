"""The battery of the simulated robot, and the charging plates that fill it.

Gazebo has no charger, so this node is one: it drains the battery with time and motion and charges
it while the robot stands on a charging plate. Whether it does is a matter of physics, so the node
asks Gazebo for the robot's true pose over gz-transport, as the people driver does, and the pose
never appears on a ROS topic. All the robot learns is what a real battery monitor tells it.
"""

import math
import threading
from dataclasses import dataclass

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.experimental import EventsExecutor
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import BatteryState

from rover_gazebo import layout as layout_lib
from rover_gazebo.pose_feed import PoseFeed

EMPTY_VOLTAGE, FULL_VOLTAGE = 21.0, 25.2  # six lithium-ion cells


@dataclass
class BatteryModel:
    """Counts charge. Currents in ampere, positive into the battery, as in BatteryState."""

    capacity: float = 10.0  # Ah
    level: float = 1.0  # 0 to 1
    idle_current: float = 1.5  # computer and sensors
    drive_current: float = 5.0  # per m/s
    turn_current: float = 1.0  # per rad/s
    charge_current: float = 20.0
    float_current: float = 1.0  # keeps flowing on the plate when the battery is full
    current: float = 0.0

    def update(self, dt: float, linear: float, angular: float, on_charger: bool) -> None:
        if on_charger:
            self.current = self.charge_current if self.level < 1.0 else self.float_current
        else:
            self.current = -(
                self.idle_current
                + self.drive_current * abs(linear)
                + self.turn_current * abs(angular)
            )
        self.level = min(max(self.level + self.current * dt / (3600 * self.capacity), 0.0), 1.0)

    @property
    def voltage(self) -> float:
        return EMPTY_VOLTAGE + (FULL_VOLTAGE - EMPTY_VOLTAGE) * self.level


def on_plate(robot, plate, radius: float, angle: float) -> bool:
    """Whether the contacts of a robot at (x, y, yaw) meet those of a plate."""
    return math.dist(robot[:2], plate[:2]) <= radius and (
        abs(math.remainder(robot[2] - plate[2], math.tau)) <= angle
    )


class Battery(Node):
    def __init__(self, **kwargs):
        super().__init__("battery", **kwargs)

        def number(name: str, default: float) -> float:
            return float(self.declare_parameter(name, default).value)

        model = BatteryModel()
        self.model = BatteryModel(
            capacity=number("capacity", model.capacity),
            level=number("level", model.level),
            idle_current=number("idle_current", model.idle_current),
            drive_current=number("drive_current", model.drive_current),
            turn_current=number("turn_current", model.turn_current),
            charge_current=number("charge_current", model.charge_current),
            float_current=number("float_current", model.float_current),
        )
        self.radius = number("contact_radius", 0.05)  # m
        self.angle = number("contact_angle", 0.2)  # rad
        layout = self.declare_parameter("layout", "").value
        self.body = self.declare_parameter("model", "rover").value  # its name in the simulator
        self.plates = [p["pose"] for p in layout_lib.load(layout)["chargers"]] if layout else []

        self.lock = threading.Lock()  # gz-transport calls back from a thread of its own
        self.robot = None
        self.last_stamp = None
        self.publisher = self.create_publisher(BatteryState, "battery_state", 10)
        self.create_subscription(Odometry, "sim/wheel_odometry", self.on_odometry, 10)
        self.create_timer(1.0 / number("rate", 2.0), self.publish)
        self.add_post_set_parameters_callback(self.on_parameters)
        self.poses = PoseFeed(self.on_poses)

    def destroy_node(self):
        self.poses.close()
        super().destroy_node()

    def on_parameters(self, parameters):
        """Rates and the level can be changed while running, to see what the robot does then."""
        for parameter in parameters:
            if hasattr(self.model, parameter.name):
                setattr(self.model, parameter.name, float(parameter.value))

    def on_poses(self, msg):
        for pose in msg.pose:
            if pose.name == self.body:
                q = pose.orientation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                with self.lock:
                    self.robot = (pose.position.x, pose.position.y, yaw)

    def on_charger(self) -> bool:
        with self.lock:
            robot = self.robot
        return robot is not None and any(
            on_plate(robot, plate, self.radius, self.angle) for plate in self.plates
        )

    def on_odometry(self, msg: Odometry):
        stamp = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        dt = 0.0 if self.last_stamp is None else max(stamp - self.last_stamp, 0.0)
        self.last_stamp = stamp
        twist = msg.twist.twist
        charged = self.model.current > 0
        charging = self.on_charger()
        self.model.update(dt, twist.linear.x, twist.angular.z, charging)
        if charging != charged:  # docking waits for the current to flow
            self.publish()

    def publish(self):
        if self.last_stamp is None:
            return
        model = self.model
        msg = BatteryState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.voltage = model.voltage
        msg.current = model.current
        msg.charge = model.level * model.capacity
        msg.capacity = msg.design_capacity = model.capacity
        msg.percentage = model.level
        msg.temperature = math.nan
        if model.current <= 0:
            msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        elif model.level >= 1.0:
            msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_FULL
        else:
            msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_CHARGING
        msg.power_supply_health = BatteryState.POWER_SUPPLY_HEALTH_GOOD
        msg.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LION
        msg.present = True
        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = Battery()
    executor = EventsExecutor()  # less than half the cost per message, see DESIGN.md
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
