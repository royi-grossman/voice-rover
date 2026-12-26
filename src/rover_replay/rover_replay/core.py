"""Starting and stopping `ros2 bag record`, without ROS in this module."""

from __future__ import annotations

import os
import signal
import subprocess
import time
from pathlib import Path

# What the console needs to show a run again.
TOPICS = (
    "/tf",
    "/tf_static",
    "/map",
    "/scan",
    "/plan",
    "/places",
    "/people/tracks",
    "/mission/status",
    "/voice/transcript",
    "/voice/command",
    "/voice/say",
    "/camera/image_raw/compressed",
)


def run_name(at: float) -> str:
    return time.strftime("run-%Y%m%d-%H%M%S", time.localtime(at))


def command(directory: Path) -> list[str]:
    # "--topics" does not exist in Jazzy: they are positional.
    return ["ros2", "bag", "record", "--storage", "mcap", "--output", str(directory), *TOPICS]


class Recording:
    """One `ros2 bag record` process, or none."""

    def __init__(
        self, folder: Path, limit: float, start=subprocess.Popen, clock=time.time, make=command
    ):
        self.folder = folder
        self.limit = limit
        self._start = start
        self._clock = clock
        self._make = make  # the command line for a run folder
        self._process = None
        self._began = 0.0
        self.name = ""

    def start(self) -> str:
        """The name of the run now being recorded."""
        if self._process is not None:
            return self.name
        self.folder.mkdir(parents=True, exist_ok=True)
        name = base = run_name(self._clock())
        number = 1
        while (self.folder / name).exists():
            number += 1
            name = f"{base}-{number}"
        # A group of its own, so that Ctrl+C for the launch does not reach it before we do.
        self._process = self._start(self._make(self.folder / name), start_new_session=True)
        self.name = name
        self._began = self._clock()
        return name

    def stop(self) -> None:
        """SIGINT lets rosbag2 write the index and the metadata."""
        process, self._process, self.name = self._process, None, ""
        if process is None or process.poll() is not None:
            return
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=15)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()

    def check(self) -> str | None:
        """Why the recording ended by itself, or None."""
        if self._process is None:
            return None
        if self._process.poll() is not None:
            self._process, self.name = None, ""
            return "the recorder exited"
        if self._clock() - self._began >= self.limit:
            self.stop()
            return "the time limit was reached"
        return None
