"""Real processes with real keys: who hears what, and who may command."""

import os
import subprocess
import sys
import time
from pathlib import Path

import pytest

from rover_security import keystore

POLICY = Path(__file__).resolve().parents[1] / "policies" / "viewer.xml"

LISTEN = """
import sys, time, rclpy
from std_msgs.msg import String
rclpy.init()
node = rclpy.create_node("listener_test")
got = []
node.create_subscription(String, "secured_chatter", got.append, 10)
end = time.time() + float(sys.argv[1])
while time.time() < end and not got:
    rclpy.spin_once(node, timeout_sec=0.2)
print("heard" if got else "nothing")
"""

COMMAND = """
import rclpy
from geometry_msgs.msg import Twist
rclpy.init()
node = rclpy.create_node("commander_test")
node.create_publisher(Twist, "cmd_vel", 10)
print("may command")
"""

TALK = """
import rclpy
from std_msgs.msg import String
rclpy.init()
node = rclpy.create_node("talker_test")
out = node.create_publisher(String, "secured_chatter", 10)
node.create_timer(0.2, lambda: out.publish(String(data="x")))
rclpy.spin(node)
"""


def test_makes_the_keys_once(tmp_path):
    assert keystore.create(tmp_path / "keys", POLICY)
    key = (tmp_path / "keys" / "enclaves" / "key.pem").read_bytes()
    assert not keystore.create(tmp_path / "keys", POLICY)
    assert (tmp_path / "keys" / "enclaves" / "key.pem").read_bytes() == key


@pytest.fixture(scope="module")
def secured(tmp_path_factory):
    folder = tmp_path_factory.mktemp("sros2") / "keys"
    keystore.create(folder, POLICY)
    environment = {**os.environ, **keystore.environment(folder), "ROS_DOMAIN_ID": "0"}
    talker = subprocess.Popen([sys.executable, "-c", TALK], env=environment)
    time.sleep(2)
    yield environment
    talker.kill()
    talker.wait()


def run(code, environment, *args):
    command = [sys.executable, "-c", code, *args]
    return subprocess.run(command, env=environment, capture_output=True, text=True, timeout=60)


def test_the_robots_key_hears_and_commands(secured):
    assert "heard" in run(LISTEN, secured, "20").stdout
    assert "may command" in run(COMMAND, secured).stdout


def test_without_a_key_nothing_is_heard(secured):
    stranger = {**secured, "ROS_SECURITY_ENABLE": "false"}
    assert "nothing" in run(LISTEN, stranger, "8").stdout


def test_the_viewer_hears_but_may_not_command(secured):
    viewer = {**secured, "ROS_SECURITY_ENCLAVE_OVERRIDE": keystore.VIEWER}
    assert "heard" in run(LISTEN, viewer, "20").stdout
    refused = run(COMMAND, viewer)
    assert refused.returncode != 0
    assert "may command" not in refused.stdout
