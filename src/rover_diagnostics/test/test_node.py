"""What the node makes of the report of controller_manager."""

import pytest
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from diagnostic_updater import DiagnosticStatusWrapper
from rclpy.parameter import Parameter

from rover_diagnostics import core
from rover_diagnostics.node import DiagnosticsNode


@pytest.fixture
def node():
    rclpy.init()
    node = DiagnosticsNode(parameter_overrides=[Parameter("arm", value=True)])
    yield node
    node.destroy_node()
    rclpy.shutdown()


def test_an_arm_that_cannot_move_is_an_error(node):
    names = core.WHEEL_CONTROLLERS + core.ARM_CONTROLLERS
    values = [KeyValue(key=f"{name}.state", value="active") for name in names]
    values.append(KeyValue(key="arm_controller.periodicity.average", value="100"))
    report = DiagnosticStatus(name="controller_manager: Controllers Activity", values=values)
    node._on_report(DiagnosticArray(status=[report]))
    status = node._active(core.ARM_CONTROLLERS, DiagnosticStatusWrapper())
    assert (status.level, status.message) == (DiagnosticStatus.OK, "all 2 active")
    values[2].value = "inactive"  # and controller_manager still says OK
    report.values = values
    node._on_report(DiagnosticArray(status=[report]))
    status = node._active(core.ARM_CONTROLLERS, DiagnosticStatusWrapper())
    assert (status.level, status.message) == (DiagnosticStatus.ERROR, "arm_controller is inactive")
    status = node._active(core.WHEEL_CONTROLLERS, DiagnosticStatusWrapper())
    assert status.level == DiagnosticStatus.OK  # the robot can still drive
