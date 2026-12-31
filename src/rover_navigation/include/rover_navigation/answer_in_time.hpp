// For the behavior tree: a server that does not answer is asked again.

#pragma once

#include <chrono>
#include <string>

#include "behaviortree_cpp/decorator_node.h"
#include "rclcpp/logging.hpp"

namespace rover_navigation
{

/// Takes a request back that has no answer after `seconds` and makes it again, `times` in all.
///
/// Nav2's action servers can lose a goal that comes in just when the last one ends: accepted, but
/// never begun. Its tree waits for the result without a limit, and the robot stood there for good.
/// The next goal does begin. By the clock on the wall, because the planners' own limits are too.
class AnswerInTime : public BT::DecoratorNode
{
public:
  AnswerInTime(const std::string & name, const BT::NodeConfig & config)
  : DecoratorNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("seconds", 10.0, "how long to wait for an answer"),
      BT::InputPort<int>("times", 2, "how often to ask in all")};
  }

private:
  using Clock = std::chrono::steady_clock;

  BT::NodeStatus tick() override
  {
    if (status() == BT::NodeStatus::IDLE) {
      asked_ = 1;
      since_ = Clock::now();
    }
    setStatus(BT::NodeStatus::RUNNING);
    const auto answer = child()->executeTick();
    if (answer != BT::NodeStatus::RUNNING) {
      resetChild();
      return answer;
    }
    double seconds = 10.0;
    int times = 2;
    getInput("seconds", seconds);
    getInput("times", times);
    if (std::chrono::duration<double>(Clock::now() - since_).count() < seconds) {return answer;}
    haltChild();
    const bool again = asked_ < times;
    RCLCPP_WARN(
      rclcpp::get_logger("bt_navigator"), "%s: no answer for %.0f s, %s", child()->name().c_str(),
      seconds, again ? "asking again" : "going on without");
    if (!again) {return BT::NodeStatus::FAILURE;}
    ++asked_;
    since_ = Clock::now();
    return BT::NodeStatus::RUNNING;
  }

  int asked_{0};
  Clock::time_point since_;
};

}  // namespace rover_navigation
