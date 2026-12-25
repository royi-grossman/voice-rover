#include "rover_explore/coverage.hpp"

#include <algorithm>

namespace rover_explore
{

void Coverage::observe(const Grid & map, Pose2 camera, const CameraModel & model)
{
  cast_rays(
    map, camera.point(), camera.yaw - model.fov / 2.0, model.fov, model, resolution_ / 2.0,
    [this](const Face & face, double) {seen_.insert(key(face));});
}

}  // namespace rover_explore
