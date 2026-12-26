#include "rover_round/tree.hpp"

#include <algorithm>

namespace rover_round
{
namespace
{

class NavigateTo : public BT::StatefulActionNode
{
public:
  NavigateTo(const std::string & name, const BT::NodeConfig & config, Robot & robot)
  : BT::StatefulActionNode(name, config), robot_(robot) {}

  static BT::PortsList providedPorts() {return {BT::InputPort<std::string>("place")};}

  BT::NodeStatus onStart() override
  {
    robot_.drive(getInput<std::string>("place").value());
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override {return robot_.driving();}

  void onHalted() override {robot_.cancel();}

private:
  Robot & robot_;
};

class Say : public BT::SyncActionNode
{
public:
  Say(const std::string & name, const BT::NodeConfig & config, Robot & robot)
  : BT::SyncActionNode(name, config), robot_(robot) {}

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>("text"), BT::InputPort<std::string>("place", "", "for {}")};
  }

  BT::NodeStatus tick() override
  {
    std::string text = getInput<std::string>("text").value();
    if (const auto gap = text.find("{}"); gap != std::string::npos) {
      text.replace(gap, 2, getInput<std::string>("place").value());
    }
    robot_.say(text);
    return BT::NodeStatus::SUCCESS;
  }

private:
  Robot & robot_;
};

}  // namespace

void register_nodes(BT::BehaviorTreeFactory & factory, Robot & robot)
{
  factory.registerNodeType<NavigateTo>("NavigateTo", std::ref(robot));
  factory.registerNodeType<Say>("Say", std::ref(robot));
}

std::vector<std::string> stops_of(std::vector<std::string> places)
{
  std::erase_if(places, [](const std::string & name) {return !name.starts_with("area ");});
  std::sort(places.begin(), places.end());
  return places;
}

}  // namespace rover_round
