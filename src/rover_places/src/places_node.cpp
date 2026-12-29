// Turns apriltag_ros detections into the /places registry.
#include <cmath>
#include <deque>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "apriltag_msgs/msg/april_tag_detection_array.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rover_interfaces/msg/camera_head.hpp"
#include "rover_interfaces/msg/place.hpp"
#include "rover_interfaces/msg/place_array.hpp"
#include "rover_interfaces/srv/save_place.hpp"
#include "rover_places/registry.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/empty.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker_array.hpp"

namespace rover_places
{

// Name, rounded pose and source: what has to change for /places to be worth publishing again.
using PlaceKey = std::tuple<std::string, std::int64_t, std::int64_t, std::int64_t, int>;

class PlacesNode : public rclcpp::Node
{
  using Detections = apriltag_msgs::msg::AprilTagDetectionArray;
  using PoseStamped = geometry_msgs::msg::PoseStamped;
  using PlaceArray = rover_interfaces::msg::PlaceArray;
  using SavePlace = rover_interfaces::srv::SavePlace;

public:
  explicit PlacesNode(const rclcpp::NodeOptions & options)
  : Node("places", options), registry_(load_names(), load_params()),
    tf_buffer_(get_clock()), tf_listener_(tf_buffer_)
  {
    map_frame_ = declare_parameter("map_frame", "map");
    base_frame_ = declare_parameter("base_frame", "base_footprint");
    min_margin_ = declare_parameter("min_decision_margin", 30.0);
    limits_.max_range = declare_parameter("max_range", limits_.max_range);
    limits_.max_view_angle = declare_parameter("max_view_angle", limits_.max_view_angle);
    limits_.max_normal_tilt = declare_parameter("max_normal_tilt", limits_.max_normal_tilt);
    dock_tag_ = static_cast<int>(declare_parameter("dock_tag", -1));

    const auto latched = rclcpp::QoS(1).reliable().transient_local();
    publisher_ = create_publisher<PlaceArray>("places", latched);
    dock_publisher_ = create_publisher<PoseStamped>("charging_dock", latched);
    detected_dock_publisher_ = create_publisher<PoseStamped>("detected_dock_pose", 10);
    head_sub_ = create_subscription<rover_interfaces::msg::CameraHead>(
      "camera_head/state", rclcpp::QoS(1).transient_local(),
      [this](const rover_interfaces::msg::CameraHead & msg) {
        head_moving_ = msg.moving;
        head_since_ = rclcpp::Time(msg.header.stamp).seconds();
      });
    detections_sub_ = create_subscription<Detections>(
      "detections", 10, [this](const Detections & msg) {queue(msg);});
    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      "map", latched, [this](const nav_msgs::msg::OccupancyGrid & m) {
        map_.emplace(
          static_cast<int>(m.info.width), static_cast<int>(m.info.height), m.info.resolution,
          Point{m.info.origin.position.x, m.info.origin.position.y}, m.data);
      });
    graph_sub_ = create_subscription<visualization_msgs::msg::MarkerArray>(
      "slam_toolbox/graph_visualization", 1,
      [this](const visualization_msgs::msg::MarkerArray & msg) {update_graph(msg);});
    save_ = create_service<SavePlace>(
      "places/save",
      [this](const SavePlace::Request::SharedPtr request, SavePlace::Response::SharedPtr response) {
        save(*request, *response);
      });
    keep_ = create_subscription<rover_interfaces::msg::Place>(
      "places/keep", 10, [this](const rover_interfaces::msg::Place & msg) {
        if (registry_.keep(msg.name, pose_of(msg.pose))) {publish();}
      });
    // Somebody loaded a saved map: poses from before mean nothing on it. "home" is set again
    // where the robot now stands.
    reset_ = create_subscription<std_msgs::msg::Empty>(
      "places/reset", 1, [this](const std_msgs::msg::Empty &) {
        registry_.clear();
        pending_.clear();
        published_.clear();
        dock_.reset();
        home_set_ = false;
      });
    // A localisation watch (rover_relocalise), if one runs: while the robot does not know where it
    // is, nothing it sees has a place, and what it saw just before noticing was already wrong.
    lost_sub_ = create_subscription<std_msgs::msg::Bool>(
      "localisation/lost", latched, [this](const std_msgs::msg::Bool & msg) {on_lost(msg.data);});
    history_timer_ = rclcpp::create_timer(
      this, get_clock(), rclcpp::Duration::from_seconds(1.0), [this] {remember();});
    // TF for a tag arrives just after its detection message, hence the short queue.
    pending_timer_ = rclcpp::create_timer(
      this, get_clock(), rclcpp::Duration::from_seconds(0.05), [this] {process_pending();});
    publish_timer_ = rclcpp::create_timer(
      this, get_clock(), rclcpp::Duration::from_seconds(0.5), [this] {publish();});
  }

private:
  std::map<int, std::string> load_names()
  {
    const auto ids = declare_parameter("tags.ids", std::vector<std::int64_t>{});
    const auto names = declare_parameter("tags.names", std::vector<std::string>{});
    if (ids.size() != names.size()) {
      throw std::invalid_argument("tags.ids and tags.names differ in length");
    }
    std::map<int, std::string> result;
    for (std::size_t i = 0; i < ids.size(); ++i) {result[static_cast<int>(ids[i])] = names[i];}
    return result;
  }

  RegistryParams load_params()
  {
    RegistryParams p;
    p.min_sightings = static_cast<std::size_t>(
      declare_parameter("min_sightings", static_cast<std::int64_t>(p.min_sightings)));
    p.standing.distance = declare_parameter("standing_distance", p.standing.distance);
    p.standing.clearance = declare_parameter("standing_clearance", p.standing.clearance);
    p.standing.pile_ahead = declare_parameter("pile_ahead", p.standing.pile_ahead);
    p.standing.pile_room = declare_parameter("pile_room", p.standing.pile_room);
    for (const auto id : declare_parameter("pile_tags", std::vector<std::int64_t>{})) {
      p.squares.insert(static_cast<int>(id));
    }
    p.dock.distance = declare_parameter("dock_distance", p.dock.distance);
    p.dock.side = declare_parameter("dock_side", p.dock.side);
    return p;
  }

  void remember()
  {
    if (lost_ || count_publishers("localisation/lost") == 0) {return;}
    earlier_.push_back(registry_);
    if (earlier_.size() > 4) {earlier_.pop_front();}
  }

  void on_lost(bool lost)
  {
    if (lost == lost_) {return;}
    lost_ = lost;
    pending_.clear();
    published_.clear();
    dock_.reset();
    if (!lost) {return;}
    if (!earlier_.empty()) {registry_ = earlier_.front();}  // as it was 3 to 4 s ago
    earlier_.clear();
    registry_.detach();
  }

  void queue(const Detections & msg)
  {
    // Not while the camera's motor turns it, nor pictures from before it came to rest.
    if (lost_ || head_moving_ || rclcpp::Time(msg.header.stamp).seconds() < head_since_) {return;}
    for (const auto & detection : msg.detections) {
      if (detection.hamming == 0 && detection.decision_margin >= min_margin_) {
        pending_.push_back(
          {rclcpp::Time(msg.header.stamp, get_clock()->get_clock_type()), msg.header.frame_id,
            detection.family, detection.id});
      }
    }
  }

  void process_pending()
  {
    std::deque<Pending> waiting;
    for (auto & p : pending_) {
      // apriltag_ros's default child frame name.
      const auto tag_frame = p.family + ":" + std::to_string(p.id);
      if (tf_buffer_.canTransform(map_frame_, tag_frame, p.stamp) &&
        tf_buffer_.canTransform(map_frame_, p.camera_frame, p.stamp))
      {
        learn(p, tag_frame);
      } else if ((now() - p.stamp).seconds() < 1.5) {
        waiting.push_back(std::move(p));
      }
    }
    pending_ = std::move(waiting);
  }

  struct Pending
  {
    rclcpp::Time stamp;
    std::string camera_frame;
    std::string family;
    int id;
  };

  void learn(const Pending & p, const std::string & tag_frame)
  {
    try {
      const auto tag = tf_buffer_.lookupTransform(map_frame_, tag_frame, p.stamp).transform;
      const auto camera =
        tf_buffer_.lookupTransform(map_frame_, p.camera_frame, p.stamp).transform.translation;
      const auto & q = tag.rotation;
      const tf2::Vector3 axis =
        tf2::Matrix3x3(tf2::Quaternion(q.x, q.y, q.z, q.w)).getColumn(2);
      const auto sighting = evaluate_sighting(
        p.stamp.seconds(), {tag.translation.x, tag.translation.y, tag.translation.z},
        {axis.x(), axis.y(), axis.z()}, {camera.x, camera.y, camera.z}, limits_);
      if (sighting) {
        registry_.add_sighting(p.id, *sighting);
        if (p.id == dock_tag_) {
          if (const auto dock = registry_.dock(p.id, sighting)) {
            detected_dock_publisher_->publish(stamped(*dock, p.stamp));
          }
        }
      }
    } catch (const tf2::TransformException & error) {
      RCLCPP_DEBUG(get_logger(), "%s", error.what());
    }
  }

  PoseStamped stamped(const Pose2 & pose, const rclcpp::Time & stamp) const
  {
    PoseStamped msg;
    msg.header.frame_id = map_frame_;
    msg.header.stamp = stamp;
    msg.pose.position.x = pose.x;
    msg.pose.position.y = pose.y;
    msg.pose.orientation.z = std::sin(pose.yaw / 2.0);
    msg.pose.orientation.w = std::cos(pose.yaw / 2.0);
    return msg;
  }

  void publish_dock()
  {
    const auto dock = registry_.dock(dock_tag_);
    if (!dock) {return;}
    // On change only, like the places.
    if (dock_ && rover_explore::distance(dock->point(), dock_->point()) < 0.03 &&
      std::abs(rover_explore::wrap(dock->yaw - dock_->yaw)) < 0.03)
    {
      return;
    }
    dock_ = dock;
    dock_publisher_->publish(stamped(*dock, now()));
  }

  void update_graph(const visualization_msgs::msg::MarkerArray & msg)
  {
    if (lost_) {return;}
    PoseGraph graph;
    for (const auto & marker : msg.markers) {
      if (marker.ns == "slam_toolbox" && marker.action == visualization_msgs::msg::Marker::ADD) {
        graph[marker.id] = {marker.pose.position.x, marker.pose.position.y};
      }
    }
    if (!graph.empty()) {registry_.set_graph(std::move(graph));}
  }

  std::optional<Pose2> robot_pose()
  {
    try {
      const auto t =
        tf_buffer_.lookupTransform(map_frame_, base_frame_, tf2::TimePointZero).transform;
      return Pose2{t.translation.x, t.translation.y,
        2.0 * std::atan2(t.rotation.z, t.rotation.w)};
    } catch (const tf2::TransformException &) {
      return std::nullopt;
    }
  }

  static Pose2 pose_of(const geometry_msgs::msg::Pose & pose)
  {
    return {pose.position.x, pose.position.y,
      2.0 * std::atan2(pose.orientation.z, pose.orientation.w)};
  }

  static geometry_msgs::msg::Pose message(const Pose2 & pose)
  {
    geometry_msgs::msg::Pose msg;
    msg.position.x = pose.x;
    msg.position.y = pose.y;
    msg.orientation.z = std::sin(pose.yaw / 2.0);
    msg.orientation.w = std::cos(pose.yaw / 2.0);
    return msg;
  }

  void save(const SavePlace::Request & request, SavePlace::Response & response)
  {
    std::optional<Pose2> pose;
    if (request.use_current_pose) {
      pose = robot_pose();
    } else {
      pose = pose_of(request.pose);
    }
    // "home" is where the robot was switched on: saving over it would make "go home" lie.
    if (request.name == "home") {
      response.success = false;
      response.message = "home is where I was switched on";
      return;
    }
    if (request.name.empty() || !pose) {
      response.success = false;
      response.message = request.name.empty() ? "no name given" : "the robot's pose is not known";
      return;
    }
    registry_.set_place(request.name, *pose, Source::kVoice);
    response.success = true;
    response.message = "saved " + request.name;
    publish();
  }

  void publish()
  {
    if (!home_set_) {
      if (const auto pose = robot_pose()) {
        registry_.set_place("home", *pose, Source::kStart);
        home_set_ = true;
      }
    }
    PlaceArray msg;
    msg.header.frame_id = map_frame_;
    // Publish on change only: names, or a pose that moved by more than a few centimetres.
    std::set<PlaceKey> state;
    for (const auto & place : registry_.places(map_ ? &*map_ : nullptr)) {
      rover_interfaces::msg::Place out;
      out.name = place.name;
      out.pose = message(place.pose);
      out.source = static_cast<std::uint8_t>(place.source);
      out.observations = place.observations;
      out.sign_distance = static_cast<float>(place.sign_distance);
      const auto key = [&](const Pose2 & p, int kind) {
          state.emplace(
            place.name, std::llround(p.x / 0.05), std::llround(p.y / 0.05),
            std::llround(p.yaw / 0.1), kind);
        };
      key(place.pose, static_cast<int>(place.source));
      if (place.other) {
        out.other_pose = message(*place.other);
        out.other_sign_distance = static_cast<float>(place.other_distance);
        key(*place.other, -1);
      }
      msg.places.push_back(out);
    }
    publish_dock();
    if (state == published_) {return;}
    published_ = std::move(state);
    msg.header.stamp = now();
    publisher_->publish(msg);
  }

  Registry registry_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  std::string map_frame_;
  std::string base_frame_;
  double min_margin_{30.0};
  SightingLimits limits_;
  std::optional<rover_explore::Grid> map_;
  std::deque<Pending> pending_;
  std::deque<Registry> earlier_;
  bool lost_{false};
  std::set<PlaceKey> published_;
  bool home_set_{false};
  int dock_tag_{-1};
  std::optional<Pose2> dock_;

  rclcpp::Publisher<PlaceArray>::SharedPtr publisher_;
  rclcpp::Publisher<PoseStamped>::SharedPtr dock_publisher_;
  rclcpp::Publisher<PoseStamped>::SharedPtr detected_dock_publisher_;
  bool head_moving_{false};
  double head_since_{0.0};
  rclcpp::Subscription<rover_interfaces::msg::CameraHead>::SharedPtr head_sub_;
  rclcpp::Subscription<Detections>::SharedPtr detections_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr graph_sub_;
  rclcpp::Service<SavePlace>::SharedPtr save_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr reset_;
  rclcpp::Subscription<rover_interfaces::msg::Place>::SharedPtr keep_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr lost_sub_;
  rclcpp::TimerBase::SharedPtr history_timer_;
  rclcpp::TimerBase::SharedPtr pending_timer_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
};

}  // namespace rover_places

RCLCPP_COMPONENTS_REGISTER_NODE(rover_places::PlacesNode)
