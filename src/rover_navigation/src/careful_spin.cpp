// Nav2's spin for a robot with corners among people.
//
// Nav2 asks its costmap, which is up to half a second old and knows the legs of a person, not the
// body above them. This one asks the last lidar scan as well, before and during the turn, and gives
// up when anything is closer than `turning_room`. The behaviour tree then waits instead.

#include <memory>
#include <optional>

#include "nav2_behaviors/plugins/spin.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rover_navigation/lidar_room.hpp"

namespace rover_navigation
{

class CarefulSpin : public nav2_behaviors::Spin
{
public:
  void onConfigure() override
  {
    Spin::onConfigure();
    lidar_.emplace(node_.lock(), behavior_name_);
  }

  void onCleanup() override
  {
    lidar_.reset();
    Spin::onCleanup();
  }

  nav2_behaviors::ResultStatus onRun(
    const std::shared_ptr<const SpinActionGoal> command) override
  {
    return room_to_turn() ? Spin::onRun(command) : refusal();
  }

  nav2_behaviors::ResultStatus onCycleUpdate() override
  {
    if (room_to_turn()) {return Spin::onCycleUpdate();}
    stopRobot();
    return refusal();
  }

private:
  [[nodiscard]] static nav2_behaviors::ResultStatus refusal()
  {
    return {nav2_behaviors::Status::FAILED, SpinActionResult::COLLISION_AHEAD};
  }

  [[nodiscard]] bool room_to_turn()
  {
    const auto objection = lidar_->objection(clock_->now(), *tf_, robot_base_frame_);
    if (!objection.empty()) {RCLCPP_WARN(logger_, "Not turning: %s", objection.c_str());}
    return objection.empty();
  }

  std::optional<LidarRoom> lidar_;
};

}  // namespace rover_navigation

PLUGINLIB_EXPORT_CLASS(rover_navigation::CarefulSpin, nav2_core::Behavior)
