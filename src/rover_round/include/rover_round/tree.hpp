#ifndef ROVER_ROUND__TREE_HPP_
#define ROVER_ROUND__TREE_HPP_

#include <string>
#include <vector>

#include "behaviortree_cpp/bt_factory.h"

namespace rover_round
{

/// What the tree can do in the world. The node does it with Nav2, the tests pretend.
class Robot
{
public:
  virtual ~Robot() = default;
  /// Sets off for a named place, dropping any drive still going.
  virtual void drive(const std::string & place) = 0;
  /// RUNNING until the drive has arrived (SUCCESS) or failed (FAILURE).
  virtual BT::NodeStatus driving() = 0;
  virtual void cancel() = 0;
  virtual void say(const std::string & text) = 0;
};

/// Registers NavigateTo and Say. `robot` must outlive every tree made by the factory.
void register_nodes(BT::BehaviorTreeFactory & factory, Robot & robot);

/// The stops of a round: every known place whose name starts with "area", in order.
std::vector<std::string> stops_of(std::vector<std::string> places);

}  // namespace rover_round

#endif  // ROVER_ROUND__TREE_HPP_
