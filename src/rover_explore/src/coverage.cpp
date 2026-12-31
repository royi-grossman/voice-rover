#include "rover_explore/coverage.hpp"

#include <algorithm>

namespace rover_explore
{

void Coverage::observe(const Grid & map, Pose2 camera, const CameraModel & model)
{
  cast_rays(
    map, camera.point(), camera.yaw - model.fov / 2.0, model.fov, model, resolution_ / 2.0,
    [this](const Face & face, double) {seen_.insert_or_assign(key(face), face);});
}

double Coverage::unread_width(const Grid & map, const Face & face, double limit) const
{
  const Cell normal = face.normal;
  const Cell along{normal.y != 0 ? 1 : 0, normal.x != 0 ? 1 : 0};
  const Cell start = map.cell(face.centre);
  int cells = 1;
  for (const int direction : {1, -1}) {
    Cell last = start;
    int reached = 0;
    // The surface may be slanted, ragged or have holes of a cell.
    for (int i = 1; i <= reached + 2 && cells * map.resolution() < limit; ++i) {
      for (const int shift : {0, 1, -1}) {
        const Cell c{start.x + direction * i * along.x, start.y + direction * i * along.y};
        const Cell n{(along.x != 0 ? c.x : last.x) + shift * normal.x,
          (along.y != 0 ? c.y : last.y) + shift * normal.y};
        if (map.at(n) < Grid::kOccupied || !map.free(Cell{n.x + normal.x, n.y + normal.y})) {
          continue;
        }
        if (seen({map.centre(n), normal})) {
          i = reached + 2;  // read from here on
        } else {
          cells += i - reached;
          reached = i;
          last = n;
        }
        break;
      }
    }
  }
  return cells * map.resolution();
}

}  // namespace rover_explore
