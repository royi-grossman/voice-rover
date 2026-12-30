#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "nav2_costmap_2d/layered_costmap.hpp"
#include "rover_navigation/people_layers.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2_ros/create_timer_ros.h"

using nav2_costmap_2d::LETHAL_OBSTACLE;
using rover_interfaces::msg::Person;
using rover_navigation::Walker;
using rover_interfaces::msg::PersonArray;

namespace
{

// m above the floor, at least one per voxel
const std::vector<double> LEG{0.12, 0.17, 0.22, 0.27, 0.32, 0.37}, SHOE{0.07};

/// One layer alone in a costmap of 10 x 10 m, with a tracker that is told what to say.
template<class Layer>
class Costmap
{
public:
  explicit Costmap(const std::vector<rclcpp::Parameter> & parameters)
  : node_(std::make_shared<nav2_util::LifecycleNode>(
        "costmap", "", rclcpp::NodeOptions().parameter_overrides(parameters))),
    tf_(node_->get_clock()), costmap_("map", false, false), layer_(std::make_shared<Layer>()),
    tracks_(node_->create_publisher<PersonArray>("/people/tracks", 1)),
    scans_(node_->create_publisher<sensor_msgs::msg::LaserScan>("/scan", rclcpp::SensorDataQoS()))
  {
    tf_.setCreateTimerInterface(
      std::make_shared<tf2_ros::CreateTimerROS>(
        node_->get_node_base_interface(), node_->get_node_timers_interface()));
    node_->declare_parameter("track_unknown_space", false);  // the layers read it unasked
    geometry_msgs::msg::TransformStamped fixed;
    fixed.header.frame_id = "world";
    fixed.child_frame_id = "map";
    fixed.transform.rotation.w = 1.0;
    tf_.setTransform(fixed, "test", true);
    fixed.header.frame_id = "map";
    fixed.child_frame_id = "lidar";
    fixed.transform.translation.x = fixed.transform.translation.y = 5.0;
    fixed.transform.translation.z = 0.26;
    tf_.setTransform(fixed, "test", true);
    tracks_->on_activate();
    scans_->on_activate();
    costmap_.resizeMap(100, 100, 0.1, 0.0, 0.0);
    costmap_.addPlugin(layer_);
    auto group = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    layer_->initialize(&costmap_, "layer", &tf_, node_, group);
    executor_.add_node(node_->get_node_base_interface());
  }

  void people(const std::vector<Walker> & walkers, double age = 0.0)
  {
    PersonArray message;
    message.header.stamp = node_->now() - rclcpp::Duration::from_seconds(age);
    message.header.frame_id = "map";
    for (const auto & walker : walkers) {
      Person person;
      person.pose.pose.position.x = walker.x;
      person.pose.pose.position.y = walker.y;
      person.twist.twist.linear.x = walker.vx;
      person.twist.twist.linear.y = walker.vy;
      message.people.push_back(person);
    }
    for (int i = 0; i < 100 && tracks_->get_subscription_count() == 0; ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    tracks_->publish(message);
    for (int i = 0; i < 10; ++i) {
      executor_.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }

  /// The lidar in the middle of the costmap measures this far in every direction
  void scan(float range)
  {
    sensor_msgs::msg::LaserScan message;
    message.header.stamp = node_->now();
    message.header.frame_id = "lidar";
    message.angle_min = -M_PI;
    message.angle_increment = M_PI / 180.0;
    message.range_min = 0.1;
    message.range_max = 12.0;
    message.ranges.assign(360, range);
    for (int i = 0; i < 100 && scans_->get_subscription_count() == 0; ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    scans_->publish(message);
    for (int i = 0; i < 10; ++i) {
      executor_.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }

  /// What the camera sees at the moment: points at these heights above each spot
  void seen(const std::vector<std::array<double, 2>> & spots, const std::vector<double> & heights)
  {
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.frame_id = "map";
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(spots.size() * heights.size());
    sensor_msgs::PointCloud2Iterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
    for (const auto & spot : spots) {
      for (const double height : heights) {
        *x = spot[0], *y = spot[1], *z = height;
        ++x, ++y, ++z;
      }
    }
    geometry_msgs::msg::Point camera;
    camera.x = camera.y = 5.0;
    nav2_costmap_2d::Observation observation(camera, cloud, 20.0, 0.0, 0.0, 0.0);
    layer_->clearStaticObservations(true, true);
    layer_->addStaticObservation(observation, true, false);
  }

  /// One message of the node that remembers low things: a thing lies at this spot
  void low_thing(double px, double py)
  {
    layer_->activate();  // before that it does not listen
    auto things = node_->create_publisher<sensor_msgs::msg::PointCloud2>(
      "/low_things", rclcpp::SensorDataQoS());
    things->on_activate();
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.stamp = node_->now();
    cloud.header.frame_id = "lidar";  // its range counts from there, 5 m from the corner
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(1);
    sensor_msgs::PointCloud2Iterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
    *x = static_cast<float>(px - 5.0), *y = static_cast<float>(py - 5.0), *z = -0.16F;
    for (int i = 0; i < 100 && things->get_subscription_count() == 0; ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    things->publish(cloud);
    for (int i = 0; i < 10; ++i) {
      executor_.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }

  /// What the service does that clears the whole costmap
  void clear()
  {
    costmap_.getCostmap()->resetMap(0, 0, 100, 100);
    layer_->reset();
  }
  [[nodiscard]] bool current() {return costmap_.isCurrent();}

  uint8_t at(double x, double y)
  {
    costmap_.updateMap(5.0, 5.0, 0.0);
    unsigned int i, j;
    EXPECT_TRUE(costmap_.getCostmap()->worldToMap(x, y, i, j));
    return costmap_.getCostmap()->getCost(i, j);
  }

private:
  std::shared_ptr<nav2_util::LifecycleNode> node_;
  tf2_ros::Buffer tf_;
  nav2_costmap_2d::LayeredCostmap costmap_;
  std::shared_ptr<Layer> layer_;
  rclcpp_lifecycle::LifecyclePublisher<PersonArray>::SharedPtr tracks_;
  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::LaserScan>::SharedPtr scans_;
  rclcpp::executors::SingleThreadedExecutor executor_;
};

const std::vector<rclcpp::Parameter> FORGET{{"layer.forget_traces", true},
  {"layer.z_resolution", 0.08}, {"layer.z_voxels", 16}};

using People = Costmap<rover_navigation::PeopleLayer>;
using Voxels = Costmap<rover_navigation::FreshVoxelLayer>;

}  // namespace

TEST(PeopleLayer, TheWayAheadIsExpensiveAndFreeAgainAfterwards)
{
  People costmap({{"layer.enabled", true}});
  costmap.people({{3.0, 3.0, 0.7, 0.0}});
  EXPECT_GT(costmap.at(3.8, 3.05), 150);
  EXPECT_LT(costmap.at(3.8, 3.05), 253);
  EXPECT_EQ(costmap.at(2.5, 3.05), 0);
  costmap.people({{7.0, 7.0, 0.7, 0.0}});
  EXPECT_EQ(costmap.at(3.8, 3.05), 0);
  EXPECT_GT(costmap.at(7.8, 7.05), 150);
}

TEST(PeopleLayer, NothingFromAnOldMessage)
{
  People costmap({{"layer.enabled", true}});
  costmap.people({{3.0, 3.0, 0.7, 0.0}}, 1.5);
  EXPECT_EQ(costmap.at(3.8, 3.05), 0);
}

TEST(FreshVoxelLayer, ForgetsSomebodyTheLidarSeesThrough)
{
  Voxels costmap(FORGET);
  costmap.scan(INFINITY);
  costmap.seen({{3.05, 3.05}}, LEG);
  EXPECT_EQ(costmap.at(3.05, 3.05), LETHAL_OBSTACLE) << "at once is too early";
  costmap.seen({{3.15, 3.15}}, SHOE);  // beside it, too low for the lidar
  EXPECT_EQ(costmap.at(3.05, 3.05), 0);
  costmap.seen({}, SHOE);
  EXPECT_EQ(costmap.at(3.15, 3.15), 0);
}

TEST(FreshVoxelLayer, KeepsWhatTheLidarSeesToo)
{
  Voxels costmap(FORGET);
  costmap.scan(2.8);  // all round, as far away as the leg
  costmap.seen({{3.05, 3.05}}, LEG);
  for (int i = 0; i < 5; ++i) {
    EXPECT_EQ(costmap.at(3.05, 3.05), LETHAL_OBSTACLE);
  }
}

TEST(FreshVoxelLayer, KeepsWhatIsTooLowForTheLidar)
{
  Voxels costmap(FORGET);
  costmap.scan(INFINITY);
  costmap.seen({{3.05, 3.05}}, SHOE);
  for (int i = 0; i < 5; ++i) {
    EXPECT_EQ(costmap.at(3.05, 3.05), LETHAL_OBSTACLE);
  }
}

TEST(FreshVoxelLayer, KeepsAPalletThatSomebodyWalksPast)
{
  Voxels costmap(FORGET);
  costmap.scan(INFINITY);
  costmap.seen({{3.15, 3.15}}, SHOE);
  costmap.at(3.15, 3.15);
  std::this_thread::sleep_for(std::chrono::milliseconds(1700));
  costmap.scan(INFINITY);
  costmap.seen({{3.05, 3.05}}, LEG);
  costmap.at(3.05, 3.05);
  costmap.seen({}, LEG);
  costmap.at(3.05, 3.05);
  EXPECT_EQ(costmap.at(3.05, 3.05), 0);
  EXPECT_EQ(costmap.at(3.15, 3.15), LETHAL_OBSTACLE);
}

// The controller waits after a clearing until the costmap is current again.
TEST(FreshVoxelLayer, MarksLowThingsAgainRightAfterItWasCleared)
{
  auto parameters = FORGET;
  parameters.insert(
    parameters.end(), {{"layer.observation_sources", "low_things"},
      {"layer.low_things.topic", "/low_things"}, {"layer.low_things.data_type", "PointCloud2"},
      {"layer.low_things.marking", true}, {"layer.low_things.clearing", false},
      {"layer.low_things.min_obstacle_height", 0.04},
      {"layer.low_things.max_obstacle_height", 0.6},
      {"layer.low_things.obstacle_max_range", 4.0}});
  Voxels costmap(parameters);
  costmap.scan(INFINITY);
  costmap.seen({{3.05, 3.05}}, LEG);  // somebody the camera saw
  costmap.low_thing(4.05, 4.05);
  EXPECT_EQ(costmap.at(3.05, 3.05), LETHAL_OBSTACLE);
  EXPECT_EQ(costmap.at(4.05, 4.05), LETHAL_OBSTACLE);
  EXPECT_TRUE(costmap.current());
  costmap.seen({}, LEG);
  costmap.clear();
  EXPECT_FALSE(costmap.current());
  EXPECT_EQ(costmap.at(4.05, 4.05), LETHAL_OBSTACLE) << "without a new message";
  EXPECT_EQ(costmap.at(3.05, 3.05), 0);
  EXPECT_TRUE(costmap.current());
}

TEST(FreshVoxelLayer, IsNav2sOwnWhenSwitchedOff)
{
  Voxels costmap({{"layer.forget_traces", false}});
  costmap.seen({{3.05, 3.05}}, LEG);
  for (int i = 0; i < 5; ++i) {
    EXPECT_EQ(costmap.at(3.05, 3.05), LETHAL_OBSTACLE);
  }
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
