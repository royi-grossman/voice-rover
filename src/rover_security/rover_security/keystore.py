"""The demo's SROS2 keystore: one key for the robot's own programs, one that may only listen.

/        every node of the robot (a node started without --enclave uses it): may do everything.
/viewer  for somebody who is to watch: may subscribe, may not publish a command.
"""

from __future__ import annotations

import shutil
from pathlib import Path

import sros2.keystore

VIEWER = "/viewer"


def environment(folder: Path) -> dict[str, str]:
    """What a program needs in its environment to join."""
    return {
        "ROS_SECURITY_KEYSTORE": str(folder),
        "ROS_SECURITY_ENABLE": "true",
        "ROS_SECURITY_STRATEGY": "Enforce",
    }


def create(folder: Path, viewer_policy: Path) -> bool:
    """Makes the keystore unless it is there. Returns whether it was made now."""
    done = folder / "complete"
    if done.exists():
        return False
    for half_made in ("enclaves", "private", "public"):
        shutil.rmtree(folder / half_made, ignore_errors=True)
    sros2.keystore.create_keystore(folder)
    sros2.keystore.create_enclave(folder, "/")
    sros2.keystore.create_enclave(folder, VIEWER)
    sros2.keystore.create_permission(folder, VIEWER, viewer_policy)
    done.touch()
    return True
