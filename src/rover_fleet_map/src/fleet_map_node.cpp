// Joins the maps of robots that explore together, and passes on to each what the others do.
//
// Every robot keeps working on its own map frame. It gets the joined map, the goals of the others
// and the walls they have read as they lie on its own map, so nothing else has to know that there
// is more than one frame.
#include <cmath>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rover_fleet_map/relation.hpp"
#include "rover_interfaces/msg/explore_share.hpp"
#include "rover_interfaces/msg/place_array.hpp"
#include "std_msgs/msg/string.hpp"

namespace rover_fleet_map
{

class FleetMap : public rclcpp::Node
{
  using OccupancyGrid = nav_msgs::msg::OccupancyGrid;
  using PlaceArray = rover_interfaces::msg::PlaceArray;
  using PoseStamped = geometry_msgs::msg::PoseStamped;
  using Share = rover_interfaces::msg::ExploreShare;

public:
  FleetMap()
  : Node("fleet_map"),
    fleet_(declare_parameter("robots", std::vector<std::string> {"robot_1", "robot_2"}))
  {
    const auto latched = rclcpp::QoS(1).reliable().transient_local();
    common_ = create_publisher<OccupancyGrid>("/fleet/map", latched);
    for (const std::string & robot : fleet_.robots()) {
      Topics & t = topics_[robot];
      const std::string ns = "/" + robot + "/";
      t.map = create_publisher<OccupancyGrid>(ns + "fleet/map", latched);
      t.others = create_publisher<Share>(ns + "fleet/others", 10);
      t.offset = create_publisher<PoseStamped>(ns + "fleet/offset", latched);
      t.map_sub = create_subscription<OccupancyGrid>(
        ns + "map", latched, [this, robot](const OccupancyGrid & msg) {on_map(robot, msg);});
      t.places_sub = create_subscription<PlaceArray>(
        ns + "places", latched, [this, robot](const PlaceArray & msg) {on_places(robot, msg);});
      t.share_sub = create_subscription<Share>(
        ns + "explore/share", 10, [this, robot](const Share & msg) {pass_on(robot, msg);});
      tell_offset(robot);
    }
    // Every robot has loaded the common map: from now on they share its frame.
    saved_sub_ = create_subscription<std_msgs::msg::String>(
      "/fleet/saved_map", latched, [this](const std_msgs::msg::String &) {
        fleet_.reset();
        for (const std::string & robot : fleet_.robots()) {tell_offset(robot);}
      });
    timer_ = rclcpp::create_timer(
      this, get_clock(), rclcpp::Duration::from_seconds(declare_parameter("period", 5.0)),
      [this] {correct();});
  }

private:
  struct Topics
  {
    rclcpp::Publisher<OccupancyGrid>::SharedPtr map;
    rclcpp::Publisher<Share>::SharedPtr others;
    rclcpp::Publisher<PoseStamped>::SharedPtr offset;
    rclcpp::Subscription<OccupancyGrid>::SharedPtr map_sub;
    rclcpp::Subscription<PlaceArray>::SharedPtr places_sub;
    rclcpp::Subscription<Share>::SharedPtr share_sub;
  };

  OccupancyGrid message(const Grid & grid)
  {
    OccupancyGrid msg;
    msg.header.frame_id = "map";
    msg.header.stamp = now();
    msg.info.map_load_time = now();
    msg.info.resolution = static_cast<float>(grid.resolution());
    msg.info.width = static_cast<std::uint32_t>(grid.width());
    msg.info.height = static_cast<std::uint32_t>(grid.height());
    const Point corner = grid.centre({0, 0});
    msg.info.origin.position.x = corner.x - grid.resolution() / 2.0;
    msg.info.origin.position.y = corner.y - grid.resolution() / 2.0;
    msg.info.origin.orientation.w = 1.0;
    msg.data.reserve(grid.size());
    for (std::size_t i = 0; i < grid.size(); ++i) {msg.data.push_back(grid.at(grid.cell(i)));}
    return msg;
  }

  void on_map(const std::string & robot, const OccupancyGrid & msg)
  {
    // The resolution comes as a float: as a double it would be off by a cell over a hall.
    const double resolution = std::round(msg.info.resolution * 1e4) / 1e4;
    fleet_.set_map(
      robot, Grid(static_cast<int>(msg.info.width), static_cast<int>(msg.info.height), resolution,
      {msg.info.origin.position.x, msg.info.origin.position.y}, msg.data));
    if (const auto grid = fleet_.joined(robot)) {topics_[robot].map->publish(message(*grid));}
  }

  void on_places(const std::string & robot, const PlaceArray & msg)
  {
    Signs signs;
    for (const auto & place : msg.places) {
      if (place.source != rover_interfaces::msg::Place::TAG || place.sign_distance <= 0.0F) {
        continue;
      }
      const auto & pose = place.pose;
      const Pose2 stand{pose.position.x, pose.position.y,
        2.0 * std::atan2(pose.orientation.z, pose.orientation.w)};
      signs[place.name] = apply(stand, Point{place.sign_distance, 0.0});
    }
    fleet_.set_signs(robot, std::move(signs));
  }

  void pass_on(const std::string & robot, const Share & msg)
  {
    for (const std::string & other : fleet_.robots()) {
      if (other == robot) {continue;}
      const Pose2 shift = fleet_.between(robot, other);
      const auto move = [&](geometry_msgs::msg::Point & p) {
          const Point moved = apply(shift, Point{p.x, p.y});
          p.x = moved.x;
          p.y = moved.y;
        };
      Share theirs = msg;
      theirs.robot = robot;
      move(theirs.position);
      for (auto * points : {&theirs.goal, &theirs.given_up, &theirs.read}) {
        for (auto & point : *points) {move(point);}
      }
      topics_[other].others->publish(theirs);
    }
  }

  void correct()
  {
    for (const auto & [robot, relation] : fleet_.correct()) {
      const Pose2 & s = relation.shift;
      const Pose2 & before = told_[robot];
      if (relation.refused && !relation.matched) {
        RCLCPP_WARN(
          get_logger(), "%s: the walls fit elsewhere, but not the signs (%zu). Refused.",
          robot.c_str(), relation.signs);
      }
      if (rover_explore::distance(before.point(), s.point()) > 0.02 ||
        std::abs(rover_explore::wrap(before.yaw - s.yaw)) > 0.002)
      {
        RCLCPP_INFO(
          get_logger(), "%s is off by %.2f, %.2f m and %.2f degrees; %.0f %% of the walls match, "
          "%zu signs", robot.c_str(), s.x, s.y, s.yaw * 180.0 / M_PI, 100.0 * relation.share,
          relation.signs);
        tell_offset(robot);
      }
    }
    if (const auto grid = fleet_.joined(fleet_.robots().front())) {
      common_->publish(message(*grid));
    }
  }

  void tell_offset(const std::string & robot)
  {
    const Pose2 shift = fleet_.shift(robot);
    told_[robot] = shift;
    PoseStamped msg;
    msg.header.frame_id = "map";
    msg.header.stamp = now();
    msg.pose.position.x = shift.x;
    msg.pose.position.y = shift.y;
    msg.pose.orientation.z = std::sin(shift.yaw / 2.0);
    msg.pose.orientation.w = std::cos(shift.yaw / 2.0);
    topics_[robot].offset->publish(msg);
  }

  Fleet fleet_;
  std::map<std::string, Topics> topics_;
  std::map<std::string, Pose2> told_;
  rclcpp::Publisher<OccupancyGrid>::SharedPtr common_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr saved_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace rover_fleet_map

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rover_fleet_map::FleetMap>());
  rclcpp::shutdown();
}
