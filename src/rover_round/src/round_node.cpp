// The inspection round: ticks trees/round.xml and gives its nodes Nav2 and a voice.
//
// Start and stop: /round/request (std_msgs/Bool). A spoken command that moves or stops the robot,
// or the mission node setting off by itself (to charge, say), calls the round off: the two never
// drive against each other.

#include <chrono>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "behaviortree_cpp/loggers/bt_cout_logger.h"
#include "behaviortree_cpp/loggers/groot2_publisher.h"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rover_interfaces/msg/mission_status.hpp"
#include "rover_interfaces/msg/place_array.hpp"
#include "rover_interfaces/msg/voice_command.hpp"
#include "rover_round/tree.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"

namespace rover_round
{

using NavigateToPose = nav2_msgs::action::NavigateToPose;
using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;
using Command = rover_interfaces::msg::VoiceCommand;
using Mission = rover_interfaces::msg::MissionStatus;

class RoundNode : public rclcpp::Node, public Robot
{
public:
  RoundNode()
  : Node("round")
  {
    const std::string file = declare_parameter<std::string>("tree", "");
    const int port = static_cast<int>(declare_parameter<int>("groot_port", 0));
    register_nodes(factory_, *this);
    factory_.registerBehaviorTreeFromFile(file);
    tree_ = factory_.createTree("InspectionRound");
    logger_ = std::make_unique<BT::StdCoutLogger>(tree_);
    if (port > 0) {
      groot_ = std::make_unique<BT::Groot2Publisher>(tree_, static_cast<unsigned>(port));
      RCLCPP_INFO(get_logger(), "Groot2 can watch the tree on port %d", port);
    }

    nav_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");
    say_ = create_publisher<std_msgs::msg::String>("voice/say", 10);
    places_sub_ = create_subscription<rover_interfaces::msg::PlaceArray>(
      "places", rclcpp::QoS(1).transient_local(),
      [this](const rover_interfaces::msg::PlaceArray & msg) {
        places_.clear();
        for (const auto & place : msg.places) {
          places_[place.name] = place.pose;
        }
      });
    mission_sub_ = create_subscription<Mission>(
      "mission/status", 10, [this](const Mission & msg) {
        mission_ = msg.state;
        if (running_ && busy(msg.state)) {
          end("The round is off.");
        }
      });
    command_sub_ = create_subscription<Command>(
      "voice/command", 10, [this](const Command & msg) {
        if (running_ && calls_off(msg.action)) {
          end("The round is off.");
        }
      });
    request_sub_ = create_subscription<std_msgs::msg::Bool>(
      "round/request", 10, [this](const std_msgs::msg::Bool & msg) {
        if (!msg.data) {
          if (running_) {
            end("The round is off.");
          }
        } else if (!running_) {
          start();
        }
      });
    timer_ = create_wall_timer(std::chrono::milliseconds(100), [this] {tick();});
  }

  void drive(const std::string & place) override
  {
    cancel();
    const auto found = places_.find(place);
    if (found == places_.end() || !nav_->action_server_is_ready()) {
      RCLCPP_WARN(get_logger(), "cannot drive to '%s'", place.c_str());
      drive_ = BT::NodeStatus::FAILURE;
      return;
    }
    NavigateToPose::Goal goal;
    goal.pose.header.frame_id = "map";
    goal.pose.header.stamp = now();
    goal.pose.pose = found->second;
    drive_ = BT::NodeStatus::RUNNING;
    const auto number = number_;
    rclcpp_action::Client<NavigateToPose>::SendGoalOptions options;
    options.goal_response_callback = [this, number](const GoalHandle::SharedPtr & handle) {
        if (number != number_) {
          if (handle) {
            nav_->async_cancel_goal(handle);  // called off before Nav2 had answered
          }
        } else if (!handle) {
          drive_ = BT::NodeStatus::FAILURE;
        } else {
          goal_ = handle;
        }
      };
    options.result_callback = [this, number](const GoalHandle::WrappedResult & result) {
        if (number == number_) {
          goal_.reset();
          drive_ = result.code == rclcpp_action::ResultCode::SUCCEEDED ?
            BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
        }
      };
    nav_->async_send_goal(goal, options);
  }

  BT::NodeStatus driving() override {return drive_;}

  void cancel() override
  {
    ++number_;  // whatever is still to come for an earlier goal is stale
    if (goal_) {
      nav_->async_cancel_goal(goal_);
      goal_.reset();
    }
  }

  void say(const std::string & text) override
  {
    RCLCPP_INFO(get_logger(), "say: %s", text.c_str());
    std_msgs::msg::String msg;
    msg.data = text;
    say_->publish(msg);
  }

private:
  static bool busy(std::uint8_t state)
  {
    return state != Mission::IDLE && state != Mission::SUCCEEDED && state != Mission::FAILED &&
           state != Mission::PAUSED;
  }

  static bool calls_off(std::uint8_t action)
  {
    return action != Command::UNKNOWN && action != Command::STATUS &&
           action != Command::LIST_PLACES && action != Command::WHERE &&
           action != Command::REMEMBER && action != Command::SCHEDULE;
  }

  void start()
  {
    std::vector<std::string> names;
    for (const auto & [name, pose] : places_) {
      names.push_back(name);
    }
    const auto stops = stops_of(names);
    if (busy(mission_)) {
      say("I'm busy. Tell me to stop first.");
    } else if (stops.empty() || !places_.contains("home")) {
      say("I don't know any areas yet. Ask me to explore first.");
    } else {
      tree_.rootBlackboard()->set(
        "stops", std::make_shared<std::deque<std::string>>(stops.begin(), stops.end()));
      running_ = true;
    }
  }

  void end(const std::string & why)
  {
    running_ = false;
    tree_.haltTree();
    cancel();
    if (!why.empty()) {
      say(why);
    }
  }

  void tick()
  {
    if (running_ && tree_.tickExactlyOnce() != BT::NodeStatus::RUNNING) {
      end("");
    }
  }

  BT::BehaviorTreeFactory factory_;
  BT::Tree tree_;
  std::unique_ptr<BT::StdCoutLogger> logger_;
  std::unique_ptr<BT::Groot2Publisher> groot_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_;
  GoalHandle::SharedPtr goal_;
  std::map<std::string, geometry_msgs::msg::Pose> places_;
  BT::NodeStatus drive_ = BT::NodeStatus::IDLE;
  std::uint64_t number_ = 0;
  std::uint8_t mission_ = Mission::IDLE;
  bool running_ = false;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr say_;
  rclcpp::Subscription<rover_interfaces::msg::PlaceArray>::SharedPtr places_sub_;
  rclcpp::Subscription<Mission>::SharedPtr mission_sub_;
  rclcpp::Subscription<Command>::SharedPtr command_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr request_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace rover_round

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rover_round::RoundNode>());
  rclcpp::shutdown();
  return 0;
}
