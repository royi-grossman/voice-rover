// Nav2's backup for a robot among people.
//
// Nav2 always reverses. Beside a person who waits for the robot to leave, that went back and forth
// until the robot stood 4 cm from them, too near to turn or to plan, and neither of the two moved
// again. This one goes to the side, back or ahead, where the lidar sees more room, and not at all
// if that would bring it closer to something that is near already.

#include <algorithm>
#include <cmath>
#include <memory>
#include <optional>

#include "nav2_behaviors/plugins/back_up.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rover_navigation/lidar_room.hpp"

namespace rover_navigation
{

class StepAway : public nav2_behaviors::BackUp
{
public:
  void onConfigure() override
  {
    BackUp::onConfigure();
    const auto node = node_.lock();
    lidar_.emplace(node, behavior_name_);
    half_length_ = node->declare_parameter(behavior_name_ + ".half_length", 0.29);
    half_width_ = node->declare_parameter(behavior_name_ + ".half_width", 0.23);
    enough_ = node->declare_parameter(behavior_name_ + ".enough", 0.38);
  }

  void onCleanup() override
  {
    lidar_.reset();
    BackUp::onCleanup();
  }

  nav2_behaviors::ResultStatus onRun(
    const std::shared_ptr<const BackUpActionGoal> command) override
  {
    const auto started = BackUp::onRun(command);
    if (started.status != nav2_behaviors::Status::SUCCEEDED) {return started;}
    const double far = std::abs(command_x_);
    const auto here = room(0.0), behind = room(-far), ahead = room(far);
    if (!here || !behind || !ahead) {return refusal("no lidar scan");}
    const bool forward = *ahead > *behind + kClearly;
    if (std::max(*ahead, *behind) < std::min(*here, enough_) - kNoise) {
      return refusal("no side is freer");
    }
    command_x_ = forward ? far : -far;
    command_speed_ = std::copysign(command_speed_, command_x_);
    RCLCPP_INFO(
      logger_, "Stepping %s: %.2f m to the nearest thing now, then %.2f m",
      forward ? "ahead" : "back", *here, forward ? *ahead : *behind);
    return started;
  }

private:
  static constexpr double kClearly = 0.05;  // m
  static constexpr double kNoise = 0.02;  // m, of the lidar

  /// More than a metre is as good as any.
  [[nodiscard]] std::optional<double> room(double ahead)
  {
    const auto room = lidar_->room_at(
      clock_->now(), *tf_, robot_base_frame_, ahead, half_length_, half_width_);
    return room ? std::optional(std::min(*room, 1.0)) : std::nullopt;
  }

  [[nodiscard]] nav2_behaviors::ResultStatus refusal(const char * why)
  {
    RCLCPP_WARN(logger_, "Not stepping away: %s", why);
    return {nav2_behaviors::Status::FAILED, BackUpActionResult::COLLISION_AHEAD};
  }

  std::optional<LidarRoom> lidar_;
  double half_length_{}, half_width_{}, enough_{};
};

}  // namespace rover_navigation

PLUGINLIB_EXPORT_CLASS(rover_navigation::StepAway, nav2_core::Behavior)
