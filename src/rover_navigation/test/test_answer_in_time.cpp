// A planner that accepts a request and does not answer, as Nav2's did for 240 s.

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/utils/shared_library.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/compute_path_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rover_navigation/answer_in_time.hpp"

using namespace std::chrono_literals;
using Plan = nav2_msgs::action::ComputePathToPose;
using Handle = rclcpp_action::ServerGoalHandle<Plan>;

class Planner : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    node_ = std::make_shared<rclcpp::Node>("planner");
    server_ = rclcpp_action::create_server<Plan>(
      node_, "compute_path_to_pose",
      [](const rclcpp_action::GoalUUID &, std::shared_ptr<const Plan::Goal>) {
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [this](const std::shared_ptr<Handle>) {
        ++cancelled_;
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](const std::shared_ptr<Handle> handle) {
        if (asked_++ < silent_) {
          lost_.push_back(handle);
          return;
        }
        auto result = std::make_shared<Plan::Result>();
        result->path.poses.resize(2);
        handle->succeed(result);
      });
    executor_.add_node(node_);
    thread_ = std::thread([this] {executor_.spin();});

    factory_.registerFromPlugin(
      BT::SharedLibrary::getOSName("nav2_compute_path_to_pose_action_bt_node"));
    factory_.registerNodeType<rover_navigation::AnswerInTime>("AnswerInTime");
    blackboard_ = BT::Blackboard::create();
    blackboard_->set("node", std::make_shared<rclcpp::Node>("tree"));
    blackboard_->set("server_timeout", 1000ms);
    blackboard_->set("bt_loop_duration", 10ms);
    blackboard_->set("cancel_timeout", 50ms);
    blackboard_->set("wait_for_service_timeout", 5000ms);
    blackboard_->set("goal", geometry_msgs::msg::PoseStamped());
  }

  void TearDown() override
  {
    executor_.cancel();
    thread_.join();
  }

  BT::NodeStatus run(const std::string & before, const std::string & after)
  {
    auto tree = factory_.createTreeFromText(
      R"(<root BTCPP_format="4"><BehaviorTree ID="T">)" + before +
      R"(<ComputePathToPose goal="{goal}" path="{path}" planner_id="Near"/>)" + after +
      "</BehaviorTree></root>", blackboard_);
    auto status = BT::NodeStatus::RUNNING;
    const auto end = std::chrono::steady_clock::now() + 4s;
    while (status == BT::NodeStatus::RUNNING && std::chrono::steady_clock::now() < end) {
      status = tree.tickOnce();
      std::this_thread::sleep_for(10ms);
    }
    tree.haltTree();
    return status;
  }

  BT::NodeStatus run_in_time()
  {
    return run(R"(<AnswerInTime seconds="0.5" times="2">)", "</AnswerInTime>");
  }

  std::atomic<int> silent_{0}, asked_{0}, cancelled_{0};
  std::vector<std::shared_ptr<Handle>> lost_;
  rclcpp::Node::SharedPtr node_;
  rclcpp_action::Server<Plan>::SharedPtr server_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread thread_;
  BT::BehaviorTreeFactory factory_;
  BT::Blackboard::Ptr blackboard_;
};

TEST_F(Planner, NavTwoAloneWaitsForGood)
{
  silent_ = 1;
  EXPECT_EQ(run("", ""), BT::NodeStatus::RUNNING);
  EXPECT_EQ(asked_, 1);
}

TEST_F(Planner, IsAskedAgainWhenItDoesNotAnswer)
{
  silent_ = 1;
  EXPECT_EQ(run_in_time(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(asked_, 2);
  EXPECT_EQ(cancelled_, 1);
}

TEST_F(Planner, FailsWhenItNeverAnswers)
{
  silent_ = 100;
  EXPECT_EQ(run_in_time(), BT::NodeStatus::FAILURE);
  EXPECT_EQ(asked_, 2);
}

TEST_F(Planner, IsAskedOnceWhenItAnswers)
{
  EXPECT_EQ(run_in_time(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(asked_, 1);
  EXPECT_EQ(cancelled_, 0);
}
