#include <gtest/gtest.h>

#include <chrono>
#include <deque>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "rover_round/tree.hpp"

using BT::NodeStatus;

/// Arrives at once, except where it is told not to.
class FakeRobot : public rover_round::Robot
{
public:
  void drive(const std::string & place) override
  {
    log.push_back("drive " + place);
    result = place == blocked ? NodeStatus::FAILURE : NodeStatus::SUCCESS;
    if (place == slow) {
      result = NodeStatus::RUNNING;
    }
  }
  NodeStatus driving() override {return result;}
  void cancel() override {log.push_back("cancel");}
  void say(const std::string & text) override {log.push_back(text);}

  std::string blocked, slow;
  NodeStatus result = NodeStatus::IDLE;
  std::vector<std::string> log;
};

class Round : public ::testing::Test
{
protected:
  BT::Tree make(const std::vector<std::string> & stops)
  {
    rover_round::register_nodes(factory, robot);
    factory.registerBehaviorTreeFromFile(TREE_FILE);
    auto tree = factory.createTree("InspectionRound");
    tree.rootBlackboard()->set(
      "stops", std::make_shared<std::deque<std::string>>(stops.begin(), stops.end()));
    return tree;
  }

  static NodeStatus run(BT::Tree & tree)
  {
    NodeStatus status = NodeStatus::RUNNING;
    for (int i = 0; i < 1000 && status == NodeStatus::RUNNING; ++i) {
      status = tree.tickExactlyOnce();
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return status;
  }

  FakeRobot robot;
  BT::BehaviorTreeFactory factory;
};

TEST_F(Round, VisitsEveryStopThenHome)
{
  auto tree = make({"area A", "area B"});
  EXPECT_EQ(run(tree), NodeStatus::SUCCESS);
  const std::vector<std::string> expected = {
    "Starting the round.", "drive area A", "drive area B", "drive home", "Round finished."};
  EXPECT_EQ(robot.log, expected);
}

TEST_F(Round, TriesTwiceThenSkipsAStop)
{
  robot.blocked = "area A";
  auto tree = make({"area A", "area B"});
  EXPECT_EQ(run(tree), NodeStatus::SUCCESS);
  const std::vector<std::string> expected = {
    "Starting the round.", "drive area A", "drive area A",
    "I can't reach area A. Skipping it.", "drive area B", "drive home", "Round finished."};
  EXPECT_EQ(robot.log, expected);
}

TEST_F(Round, HaltingCancelsTheDrive)
{
  robot.slow = "area A";
  auto tree = make({"area A"});
  for (int i = 0; i < 3; ++i) {
    EXPECT_EQ(tree.tickExactlyOnce(), NodeStatus::RUNNING);
  }
  tree.haltTree();
  EXPECT_EQ(robot.log.back(), "cancel");
}

TEST(Stops, AreTheAreasInOrder)
{
  const std::vector<std::string> expected = {"area A", "area C"};
  EXPECT_EQ(
    rover_round::stops_of({"home", "area C", "charging station", "area A"}), expected);
}
