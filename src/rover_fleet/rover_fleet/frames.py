"""Where the map of one robot lies on the common map of all. Without ROS nodes.

While robots explore together, each has a map frame of its own that drifts by itself; the fleet_map
node tells how it lies on the common one (fleet/offset). On a saved map all share one frame.
"""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class Shift:
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0

    @classmethod
    def of(cls, pose) -> Shift:
        """From a geometry_msgs/Pose."""
        return cls(
            pose.position.x,
            pose.position.y,
            2.0 * math.atan2(pose.orientation.z, pose.orientation.w),
        )

    def apply(self, x: float, y: float, yaw: float = 0.0) -> tuple[float, float, float]:
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return self.x + c * x - s * y, self.y + s * x + c * y, self.yaw + yaw

    def inverse(self) -> Shift:
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return Shift(-c * self.x - s * self.y, s * self.x - c * self.y, -self.yaw)
