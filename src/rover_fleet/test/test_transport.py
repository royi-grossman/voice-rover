"""The settings of Fast DDS: every program must go on hearing every other one on a busy computer."""

import os
import signal
import subprocess
import time
from pathlib import Path

PROFILE = Path(__file__).resolve().parents[3] / "docker/fastdds.xml"
DOMAIN = 77  # of its own, so that no other test is heard
QUEUE = f"/dev/shm/fastrtps_port{7400 + 250 * DOMAIN}"  # where all announce themselves
FROZEN = 12.0  # seconds


def a_program(number: int) -> subprocess.Popen:
    publisher = Path("/opt/ros/jazzy/lib/tf2_ros/static_transform_publisher")
    return subprocess.Popen(
        [publisher, "--frame-id", "a", "--child-frame-id", f"b{number}"],
        env={
            **os.environ,
            "ROS_DOMAIN_ID": str(DOMAIN),
            "FASTRTPS_DEFAULT_PROFILES_FILE": str(PROFILE),
        },
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )


def queues(program: subprocess.Popen) -> set[str]:
    """The copies of the common queue a program has open. Two with one name are two queues: one
    was deleted while it was in use."""
    lines = Path(f"/proc/{program.pid}/maps").read_text().splitlines()
    return {line.split()[4] for line in lines if QUEUE in line}


def test_programs_that_start_while_one_is_frozen_share_one_queue():
    """The launch of a fleet keeps a program from the processor for seconds. With a
    healthy_check_timeout_ms of 10 s the others then deleted the queue from under each other, and
    the simulator waited for ever for the description of a robot."""
    programs = [a_program(number) for number in range(4)]
    try:
        time.sleep(3.0)
        programs[0].send_signal(signal.SIGSTOP)
        time.sleep(FROZEN)
        programs += [a_program(number) for number in range(4, 12)]
        time.sleep(FROZEN)
        assert all(program.poll() is None for program in programs)
        awake = [queues(program) for program in programs[1:]]
        assert all(awake)
        assert len(set.union(*awake)) == 1
    finally:
        for program in programs:
            program.kill()
            program.wait()
