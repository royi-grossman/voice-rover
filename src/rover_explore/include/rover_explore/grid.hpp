// Occupancy grid geometry shared by the explorer and the place registry. ROS-free.
#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

namespace rover_explore
{

struct Point
{
  double x{0.0};
  double y{0.0};
};

struct Pose2
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};

  [[nodiscard]] Point point() const {return {x, y};}
};

struct Cell
{
  int x{0};
  int y{0};
};

[[nodiscard]] inline double distance(Point a, Point b) {return std::hypot(a.x - b.x, a.y - b.y);}

/// Wraps an angle to [-pi, pi].
[[nodiscard]] inline double wrap(double angle) {return std::remainder(angle, 2.0 * M_PI);}

/// Row-major grid with the value convention of nav_msgs/OccupancyGrid (-1 unknown, 0..100).
class Grid
{
public:
  static constexpr int8_t kUnknown = -1;
  static constexpr int8_t kOccupied = 50;  ///< Values from here upwards block sight and motion.

  Grid() = default;
  Grid(int width, int height, double resolution, Point origin, std::vector<int8_t> data)
  : width_(width), height_(height), resolution_(resolution), origin_(origin), data_(std::move(data))
  {
    data_.resize(static_cast<std::size_t>(width_) * static_cast<std::size_t>(height_), kUnknown);
  }

  [[nodiscard]] int width() const {return width_;}
  [[nodiscard]] int height() const {return height_;}
  [[nodiscard]] double resolution() const {return resolution_;}
  [[nodiscard]] std::size_t size() const {return data_.size();}
  [[nodiscard]] bool empty() const {return data_.empty();}

  [[nodiscard]] bool contains(Cell c) const
  {
    return c.x >= 0 && c.y >= 0 && c.x < width_ && c.y < height_;
  }
  [[nodiscard]] std::size_t index(Cell c) const
  {
    return static_cast<std::size_t>(c.y) * static_cast<std::size_t>(width_) +
           static_cast<std::size_t>(c.x);
  }
  [[nodiscard]] Cell cell(std::size_t index) const
  {
    const auto w = static_cast<std::size_t>(width_);
    return {static_cast<int>(index % w), static_cast<int>(index / w)};
  }
  [[nodiscard]] Cell cell(Point p) const
  {
    return {static_cast<int>(std::floor((p.x - origin_.x) / resolution_)),
      static_cast<int>(std::floor((p.y - origin_.y) / resolution_))};
  }
  [[nodiscard]] Point centre(Cell c) const
  {
    return {origin_.x + (c.x + 0.5) * resolution_, origin_.y + (c.y + 0.5) * resolution_};
  }

  [[nodiscard]] int8_t at(Cell c) const {return contains(c) ? data_[index(c)] : kUnknown;}
  [[nodiscard]] int8_t at(Point p) const {return at(cell(p));}
  [[nodiscard]] bool free(Cell c) const {return at(c) >= 0 && at(c) < kOccupied;}

  /// Overwrites a rectangle, as sent in map_msgs/OccupancyGridUpdate.
  void patch(Cell corner, int width, int height, const std::vector<int8_t> & values)
  {
    for (int y = 0; y < height; ++y) {
      for (int x = 0; x < width; ++x) {
        const Cell c{corner.x + x, corner.y + y};
        const auto i = static_cast<std::size_t>(y) * static_cast<std::size_t>(width) +
          static_cast<std::size_t>(x);
        if (contains(c) && i < values.size()) {data_[index(c)] = values[i];}
      }
    }
  }

private:
  int width_{0};
  int height_{0};
  double resolution_{0.05};
  Point origin_{};
  std::vector<int8_t> data_;
};

/// True if every cell from `from` up to `margin` metres short of `to` is known free.
[[nodiscard]] inline bool line_of_sight(
  const Grid & grid, Point from, Point to, double margin = 0.0)
{
  const double length = distance(from, to);
  const double step = grid.resolution() * 0.5;
  for (double s = 0.0; s < length - margin; s += step) {
    const double t = s / length;
    if (!grid.free(grid.cell({from.x + t * (to.x - from.x), from.y + t * (to.y - from.y)}))) {
      return false;
    }
  }
  return true;
}

}  // namespace rover_explore
