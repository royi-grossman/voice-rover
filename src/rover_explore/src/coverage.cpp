#include "rover_explore/coverage.hpp"

#include <algorithm>

namespace rover_explore
{

void Coverage::observe(const Grid & map, Pose2 camera, const CameraModel & model)
{
  cast_rays(
    map, camera.point(), camera.yaw - model.fov / 2.0, model.fov, model.range, resolution_,
    [this](Point p, double) {seen_.insert(key(p));});
}

}  // namespace rover_explore
