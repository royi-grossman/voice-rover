#include "rover_fleet_map/match.hpp"

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <map>
#include <utility>

namespace rover_fleet_map
{

using rover_explore::Point;
using rover_explore::Pose2;

namespace
{

constexpr double kGrain = 0.05;  // m, one wall point for each square of this size
constexpr double kAround = 0.2;  // m, what tells which way a surface faces
constexpr double kFlat = 0.1;  // width of the points there against their length, squared
constexpr double kOn = 0.08;  // m, so near a point lies on the wall
constexpr double kNoise = 0.03;  // m, of one scan against another: noise, and a map that is bent
constexpr int kSteps = 30;

/// Points by squares, so that those near a place are found at once.
class Squares
{
public:
  explicit Squares(double size)
  : size_(size) {}

  void add(Point p, std::size_t index) {squares_[of(p)].push_back(index);}

  template<typename Visit>
  void near(Point p, Visit visit) const
  {
    const auto [x, y] = of(p);
    for (int i = x - 1; i <= x + 1; ++i) {
      for (int j = y - 1; j <= y + 1; ++j) {
        const auto found = squares_.find({i, j});
        if (found == squares_.end()) {continue;}
        for (const std::size_t index : found->second) {visit(index);}
      }
    }
  }

private:
  [[nodiscard]] std::pair<int, int> of(Point p) const
  {
    return {static_cast<int>(std::floor(p.x / size_)), static_cast<int>(std::floor(p.y / size_))};
  }

  double size_;
  std::map<std::pair<int, int>, std::vector<std::size_t>> squares_;
};

}  // namespace

std::vector<Wall> walls(const std::vector<Point> & cloud)
{
  Squares around(kAround);
  for (std::size_t i = 0; i < cloud.size(); ++i) {
    around.add(cloud[i], i);
  }
  std::map<std::pair<int, int>, Wall> found;
  for (const Point & p : cloud) {
    const std::pair<int, int> square{
      static_cast<int>(std::floor(p.x / kGrain)), static_cast<int>(std::floor(p.y / kGrain))};
    if (found.count(square) > 0) {continue;}
    Eigen::Vector2d sum = Eigen::Vector2d::Zero();
    Eigen::Matrix2d squared = Eigen::Matrix2d::Zero();
    int count = 0;
    around.near(
      p, [&](std::size_t i) {
        const Eigen::Vector2d d(cloud[i].x - p.x, cloud[i].y - p.y);
        if (d.norm() > kAround) {return;}
        sum += d;
        squared += d * d.transpose();
        ++count;
      });
    if (count < 5) {continue;}
    const Eigen::Vector2d middle = sum / count;
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> shape(
      squared / count - middle * middle.transpose());
    if (shape.eigenvalues()(0) > kFlat * shape.eigenvalues()(1)) {continue;}
    const Eigen::Vector2d facing = shape.eigenvectors().col(0);
    // On the line through its neighbours, which is steadier than the single point.
    const Eigen::Vector2d onto = facing * facing.dot(middle);
    found[square] = {{p.x + onto.x(), p.y + onto.y()}, {facing.x(), facing.y()}};
  }
  std::vector<Wall> result;
  for (const auto & entry : found) {
    result.push_back(entry.second);
  }
  return result;
}

std::optional<Match> match(
  const std::vector<Wall> & walls, const std::vector<Point> & seen, const Pose2 & pose,
  double reach)
{
  Squares near(reach);
  for (std::size_t i = 0; i < walls.size(); ++i) {
    near.add(walls[i].at, i);
  }
  Eigen::Vector3d moved = Eigen::Vector3d::Zero();  // x, y, and the turn about `pose`
  Eigen::Matrix3d known = Eigen::Matrix3d::Zero();
  std::size_t on = 0;
  for (int step = 0; step < kSteps; ++step) {
    const double c = std::cos(moved.z());
    const double s = std::sin(moved.z());
    // From far at first, then only what lies close.
    const double limit = std::max(reach * std::pow(0.85, step), 2.0 * kOn);
    known.setZero();
    Eigen::Vector3d pull = Eigen::Vector3d::Zero();
    double weights = 0.0;
    on = 0;
    for (const Point & point : seen) {
      const Point arm{point.x - pose.x, point.y - pose.y};
      const Point turned{c * arm.x - s * arm.y, s * arm.x + c * arm.y};
      const Point p{pose.x + turned.x + moved.x(), pose.y + turned.y + moved.y()};
      const Wall * nearest = nullptr;
      double best = limit;
      near.near(
        p, [&](std::size_t i) {
          const double d = rover_explore::distance(walls[i].at, p);
          if (d < best) {
            best = d;
            nearest = &walls[i];
          }
        });
      if (!nearest) {continue;}
      const Point & n = nearest->facing;
      const double off = n.x * (p.x - nearest->at.x) + n.y * (p.y - nearest->at.y);
      if (std::abs(off) < kOn) {++on;}
      const double weight = std::min(1.0, kNoise / std::max(std::abs(off), 1e-9));
      const Eigen::Vector3d row(n.x, n.y, n.y * turned.x - n.x * turned.y);
      known += weight * row * row.transpose();
      pull += weight * off * row;
      weights += weight;
    }
    if (weights < 30.0) {return std::nullopt;}
    known /= weights;
    pull /= weights;
    // Where nothing holds it, it stays where it was.
    known += Eigen::Vector3d(1e-3, 1e-3, 1e-3).asDiagonal();
    const Eigen::Vector3d change = known.ldlt().solve(pull);
    moved -= change;
    if (step > 12 && change.norm() < 1e-4) {break;}
  }
  if (moved.head<2>().norm() > reach) {return std::nullopt;}
  Match result{
    {pose.x + moved.x(), pose.y + moved.y(), pose.yaw + moved.z()},
    static_cast<double>(on) / static_cast<double>(seen.size()), {}};
  const Eigen::Matrix3d covariance = kNoise * kNoise * known.inverse();
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      result.covariance[3 * i + j] = covariance(i, j);
    }
  }
  return result;
}

}  // namespace rover_fleet_map
