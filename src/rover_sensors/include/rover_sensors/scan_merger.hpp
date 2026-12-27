// One scan from several lidars that look out of different corners of the robot. ROS-free.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numbers>
#include <vector>

namespace rover_sensors
{

/// One lidar's scan and where the lidar sits in the frame of the merged one.
struct Scan
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  double angle_min{0.0};
  double step{0.0};
  double range_min{0.0};
  double range_max{0.0};
  std::vector<float> ranges;  ///< Infinite: nothing there. NaN: not known, such as the robot's arm.
};

/// Merges scans into the one that a lidar at the origin would give: `beams` readings all round,
/// the first at -pi. A beam that met something carries its distance, one that met nothing up to
/// `range_max` is infinite, and one that no lidar can tell about, behind an edge, is NaN.
///
/// A lidar at a corner sees the same wall with other gaps than one in the middle. So neighbouring
/// points on one surface are joined, and every beam in between is cut with that line.
class ScanMerger
{
public:
  ScanMerger(std::size_t beams, double range_max)
  : step_(2.0 * std::numbers::pi / static_cast<double>(beams)), range_max_(range_max),
    hits_(beams), free_(beams) {}

  [[nodiscard]] double step() const {return step_;}

  [[nodiscard]] std::vector<float> merge(const std::vector<Scan> & scans)
  {
    std::fill(hits_.begin(), hits_.end(), kNothing);
    std::fill(free_.begin(), free_.end(), false);
    for (const Scan & scan : scans) {
      add(scan);
    }
    std::vector<float> ranges(hits_.size());
    for (std::size_t i = 0; i < ranges.size(); ++i) {
      ranges[i] = hits_[i] <= range_max_ ? static_cast<float>(hits_[i]) :
        free_[i] ? std::numeric_limits<float>::infinity() :
        std::numeric_limits<float>::quiet_NaN();
    }
    return ranges;
  }

private:
  enum class Seen {kHit, kFree, kUnknown};
  struct Point
  {
    Seen seen{Seen::kUnknown};
    double range{0.0};  ///< From its own lidar.
    double x{0.0};
    double y{0.0};
    double beam{0.0};   ///< Its place among the merged beams, not rounded.
  };

  static constexpr double kNothing = std::numeric_limits<double>::infinity();
  static constexpr double kNoise = 0.04;   // m between neighbours on one surface, by noise alone
  static constexpr double kFlattest = 7.0;  // a surface seen at less than about 8 degrees is an edge

  [[nodiscard]] Point locate(const Scan & scan, std::size_t i) const
  {
    Point p;
    p.range = scan.ranges[i];
    if (std::isnan(p.range) || p.range < scan.range_min) {return p;}
    p.seen = p.range <= scan.range_max ? Seen::kHit : Seen::kFree;
    p.range = std::min(p.range, scan.range_max);
    const double angle = scan.yaw + scan.angle_min + static_cast<double>(i) * scan.step;
    p.x = scan.x + p.range * std::cos(angle);
    p.y = scan.y + p.range * std::sin(angle);
    p.beam = (std::atan2(p.y, p.x) + std::numbers::pi) / step_;
    return p;
  }

  [[nodiscard]] std::size_t index(long beam) const
  {
    const long n = static_cast<long>(hits_.size());
    return static_cast<std::size_t>(((beam % n) + n) % n);
  }

  void add(const Scan & scan)
  {
    Point last;
    bool joined = false;  // the last point with the one before it
    for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
      const Point p = locate(scan, i);
      const bool on = p.seen == last.seen && p.seen != Seen::kUnknown &&
        std::abs(p.range - last.range) <= kNoise + kFlattest * p.range * scan.step;
      if (on) {
        join(last, p);
      }
      if (!on || !joined) {mark(last);}
      last = p;
      joined = on;
    }
    mark(last);
  }

  /// A point at the end of a surface, or alone. Those in between are not at the middle of a beam,
  /// and along a wall that is seen flat that makes a decimetre: there the lines are more exact.
  void mark(const Point & p)
  {
    if (p.seen == Seen::kHit) {
      double & hit = hits_[index(std::lround(p.beam))];
      hit = std::min(hit, std::hypot(p.x, p.y));
    } else if (p.seen == Seen::kFree) {
      free_[index(std::lround(p.beam))] = true;
    }
  }

  /// Every merged beam between two neighbouring points of a lidar.
  void join(const Point & a, const Point & b)
  {
    const double all = static_cast<double>(hits_.size());
    const double turn = std::remainder(b.beam - a.beam, all);
    const double from = std::min(a.beam, a.beam + turn);
    const double to = std::max(a.beam, a.beam + turn);
    const double dx = b.x - a.x, dy = b.y - a.y;
    for (long k = std::lround(std::ceil(from)); static_cast<double>(k) <= to; ++k) {
      if (a.seen == Seen::kFree) {
        free_[index(k)] = true;
        continue;
      }
      const double angle = static_cast<double>(k) * step_ - std::numbers::pi;
      const double c = std::cos(angle), s = std::sin(angle);
      const double across = c * dy - s * dx;
      if (std::abs(across) < 1e-9) {continue;}
      double & hit = hits_[index(k)];
      hit = std::min(hit, (a.x * dy - a.y * dx) / across);
    }
  }

  double step_;
  double range_max_;
  std::vector<double> hits_;
  std::vector<bool> free_;
};

}  // namespace rover_sensors
