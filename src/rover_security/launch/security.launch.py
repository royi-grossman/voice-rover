"""Switches SROS2 on for all that is launched after this. Keys are made at the first start."""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import LogInfo, SetEnvironmentVariable

from rover_security import keystore


def generate_launch_description():
    folder = Path(os.environ.get("ROVER_KEYSTORE", "out/keystore")).resolve()
    policy = Path(get_package_share_directory("rover_security")) / "policies" / "viewer.xml"
    made = keystore.create(folder, policy)
    return LaunchDescription(
        [
            LogInfo(msg=f"SROS2 on, {'new' if made else 'existing'} keys in {folder}"),
            *[SetEnvironmentVariable(k, v) for k, v in keystore.environment(folder).items()],
        ]
    )
