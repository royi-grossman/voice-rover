"""Read the sign poses from warehouse.yaml with no yaml package (Blender has none)."""

import re
from pathlib import Path

LAYOUT = Path(__file__).resolve().parents[2] / "src/rover_gazebo/config/warehouse.yaml"


def signs():
    pattern = re.compile(r'\{id: (\d+), label: "(\w+)".*?pose: \[([-\d., ]+)\]')
    return [
        {"id": int(i), "label": label, "pose": [float(v) for v in pose.split(",")]}
        for i, label, pose in pattern.findall(LAYOUT.read_text())
    ]
