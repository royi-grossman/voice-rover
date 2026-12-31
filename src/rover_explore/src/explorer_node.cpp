// Action server /explore: drives the planner's goals through Nav2.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "map_msgs/msg/occupancy_grid_update.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rover_explore/planner.hpp"
#include "rover_interfaces/action/explore.hpp"
#include "rover_interfaces/msg/camera_head.hpp"
#include "rover_interfaces/msg/explore_share.hpp"
#include "rover_interfaces/msg/place_array.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace rover_explore
{

class Explorer : public rclcpp::Node
{
  using Explore = rover_interfaces::action::Explore;
  using ExploreHandle = rclcpp_action::ServerGoalHandle<Explore>;
  using Navigate = nav2_msgs::action::NavigateToPose;
  using NavigateHandle = rclcpp_action::ClientGoalHandle<Navigate>;
  using OccupancyGrid = nav_msgs::msg::OccupancyGrid;
  using Share = rover_interfaces::msg::ExploreShare;

public:
  explicit Explorer(const rclcpp::NodeOptions & options)
  : Node("explorer", options), planner_(load_params()),
    progress_(declare_parameter("progress_timeout", 20.0)),
    tf_buffer_(get_clock()), tf_listener_(tf_buffer_)
  {
    map_frame_ = declare_parameter("map_frame", "map");
    base_frame_ = declare_parameter("base_frame", "base_footprint");
    camera_frame_ = declare_parameter("camera_frame", "camera_link");
    head_sub_ = create_subscription<rover_interfaces::msg::CameraHead>(
      "camera_head/state", rclcpp::QoS(1).transient_local(),
      [this](const rover_interfaces::msg::CameraHead & msg) {
        looks_ahead_ = !msg.moving && msg.view == "driving";
      });
    map_timeout_ = declare_parameter("map_timeout", 30.0);
    pose_timeout_ = declare_parameter("pose_timeout", 0.3);
    const double rate = declare_parameter("rate", 2.0);

    const auto latched = rclcpp::QoS(1).reliable().transient_local();
    map_sub_ = create_subscription<OccupancyGrid>(
      declare_parameter("map_topic", "map"), latched, [this](const OccupancyGrid & msg) {
        map_ = to_grid(msg);
                                                                                                             });
    costmap_sub_ = create_subscription<OccupancyGrid>(
      "global_costmap/costmap", latched,
      [this](const OccupancyGrid & msg) {costmap_ = to_grid(msg);});
    update_sub_ = create_subscription<map_msgs::msg::OccupancyGridUpdate>(
      "global_costmap/costmap_updates", 10,
      [this](const map_msgs::msg::OccupancyGridUpdate & msg) {
        if (costmap_) {
          costmap_->patch(
            {msg.x, msg.y}, static_cast<int>(msg.width), static_cast<int>(msg.height), msg.data);
        }
      });
    places_sub_ = create_subscription<rover_interfaces::msg::PlaceArray>(
      "places", latched,
      [this](const rover_interfaces::msg::PlaceArray & msg) {places_ = msg;});

    // Several robots explore together: each says what it is about, on its own map. What the others
    // say comes back on the map of this one (rover_fleet_map).
    robot_ = declare_parameter("robot", "");
    if (!robot_.empty()) {
      share_ = create_publisher<Share>("explore/share", 10);
      others_sub_ = create_subscription<Share>(
        "fleet/others", 10, [this](const Share & msg) {hear(msg);});
      share_timer_ = rclcpp::create_timer(
        this, get_clock(), rclcpp::Duration::from_seconds(1.0), [this] {share();});
    }

    navigate_ = rclcpp_action::create_client<Navigate>(this, "navigate_to_pose");
    server_ = rclcpp_action::create_server<Explore>(
      this, "explore",
      [](const rclcpp_action::GoalUUID &, std::shared_ptr<const Explore::Goal>) {
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [this](const std::shared_ptr<ExploreHandle> handle) {
        // Stop the robot now; the result follows on the next tick.
        if (handle == active_) {stop_driving();}
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](const std::shared_ptr<ExploreHandle> handle) {start(handle);});

    look_round_ = declare_parameter("look_round", look_round_);

    // Coverage is recorded all the time: the camera also sees while the mission drives.
    coverage_timer_ = rclcpp::create_timer(
      this, get_clock(), rclcpp::Duration::from_seconds(0.2), [this] {observe();});
    timer_ = rclcpp::create_timer(
      this, get_clock(), rclcpp::Duration::from_seconds(1.0 / rate), [this] {step();});
  }

private:
  PlannerParams load_params()
  {
    PlannerParams p;
    p.min_frontier_length = declare_parameter("min_frontier_length", p.min_frontier_length);
    p.size_weight = declare_parameter("size_weight", p.size_weight);
    p.distance_weight = declare_parameter("distance_weight", p.distance_weight);
    p.heading_weight = declare_parameter("heading_weight", p.heading_weight);
    p.max_value = declare_parameter("max_value", p.max_value);
    p.goal_search_radius = declare_parameter("goal_search_radius", p.goal_search_radius);
    p.blacklist_radius = declare_parameter("blacklist_radius", p.blacklist_radius);
    p.inspect_with_camera = declare_parameter("inspect_with_camera", p.inspect_with_camera);
    p.camera.fov = declare_parameter("camera_fov", p.camera.fov);
    p.camera.range = declare_parameter("camera_range", p.camera.range);
    p.camera.min_incidence = declare_parameter("camera_min_incidence", p.camera.min_incidence);
    p.camera.max_incidence = declare_parameter("camera_max_incidence", p.camera.max_incidence);
    p.viewpoint_spacing = declare_parameter("viewpoint_spacing", p.viewpoint_spacing);
    p.min_view_gain = declare_parameter("min_view_gain", p.min_view_gain);
    p.min_unread_width = declare_parameter("min_unread_width", p.min_unread_width);
    p.drift = declare_parameter("drift", p.drift);
    p.region = declare_parameter("region", p.region);
    p.way_per_metre = declare_parameter("way_per_metre", p.way_per_metre);
    p.passage = declare_parameter("passage", p.passage);
    p.window_margin = declare_parameter("window_margin", p.window_margin);
    p.read_on_the_way = declare_parameter("read_on_the_way", p.read_on_the_way);
    p.stop_cost = declare_parameter("stop_cost", p.stop_cost);
    p.arrival_weight = declare_parameter("arrival_weight", p.arrival_weight);
    p.share_radius = declare_parameter("share_radius", p.share_radius);
    p.share_weight = declare_parameter("share_weight", p.share_weight);
    p.nearer_weight = declare_parameter("nearer_weight", p.nearer_weight);
    p.claim_radius = declare_parameter("claim_radius", p.claim_radius);
    p.leave = declare_parameter("leave", p.leave);
    p.keep = declare_parameter("keep", p.keep);
    return p;
  }

  static Grid to_grid(const OccupancyGrid & msg)
  {
    return {static_cast<int>(msg.info.width), static_cast<int>(msg.info.height),
      msg.info.resolution, {msg.info.origin.position.x, msg.info.origin.position.y}, msg.data};
  }

  std::optional<Pose2> lookup(const std::string & frame)
  {
    try {
      const auto t = tf_buffer_.lookupTransform(map_frame_, frame, tf2::TimePointZero).transform;
      const auto & q = t.rotation;
      // Heading of the frame's x axis projected on the ground.
      const double yaw = std::atan2(
        2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
      return Pose2{t.translation.x, t.translation.y, yaw};
    } catch (const tf2::TransformException &) {
      return std::nullopt;
    }
  }

  /// Whether SLAM keeps the robot's pose up to date. It falls behind while it corrects a large map,
  /// and Nav2 refuses every goal until it is back: that says nothing about the goals.
  bool localised()
  {
    const auto age = [this]() {
        try {
          return (now() - rclcpp::Time(
                   tf_buffer_.lookupTransform(map_frame_, base_frame_, tf2::TimePointZero)
                   .header.stamp, get_clock()->get_clock_type())).seconds();
        } catch (const tf2::TransformException &) {
          return pose_timeout_ + 1.0;
        }
      }();
    if (age > pose_timeout_) {last_lost_ = now();}
    return age <= pose_timeout_;
  }

  /// Also just before: Nav2 reports a failure a moment after its cause.
  bool lost_lately()
  {
    return !localised() || (last_lost_ && (now() - *last_lost_).seconds() < kLostMemory);
  }

  void observe()
  {
    if (active_) {localised();}
    if (!map_ || !looks_ahead_) {return;}
    if (const auto camera = lookup(camera_frame_)) {planner_.observe(*map_, *camera);}
  }

  static geometry_msgs::msg::Point message(Point point, double z = 0.0)
  {
    geometry_msgs::msg::Point msg;
    msg.x = point.x;
    msg.y = point.y;
    msg.z = z;
    return msg;
  }

  void share()
  {
    const auto robot = lookup(base_frame_);
    if (!share_ || !robot) {return;}
    Share msg;
    msg.header.stamp = now();
    msg.header.frame_id = map_frame_;
    msg.robot = robot_;
    msg.exploring = active_ != nullptr;
    msg.position = message(robot->point());
    if (active_ && goal_ && goal_->kind != Goal::Kind::kLook) {
      msg.goal.push_back(message(goal_->target));
    }
    for (const Point & point : planner_.given_up()) {msg.given_up.push_back(message(point));}
    for (const Face & face : planner_.coverage().faces()) {
      msg.read.push_back(message(face.centre, planner_.coverage().key(face) & 3U));
    }
    share_->publish(msg);
  }

  void hear(const Share & msg)
  {
    if (msg.robot == robot_) {return;}
    static constexpr Cell kSides[] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
    std::vector<Face> read;
    read.reserve(msg.read.size());
    for (const auto & p : msg.read) {
      read.push_back({{p.x, p.y}, kSides[static_cast<unsigned>(p.z) & 3U]});
    }
    std::vector<Point> given_up;
    for (const auto & p : msg.given_up) {given_up.push_back({p.x, p.y});}
    planner_.hear(msg.robot, read, std::move(given_up));
    if (!msg.exploring) {
      others_.erase(msg.robot);
      return;
    }
    Other other{{msg.position.x, msg.position.y}, {}, msg.robot < robot_};
    if (!msg.goal.empty()) {other.goal = Point{msg.goal.front().x, msg.goal.front().y};}
    others_.insert_or_assign(msg.robot, Heard{other, now()});
  }

  /// Tells the planner who else is exploring now. A robot that has fallen silent is not: what it
  /// wanted is free again. True if one of them is on its way somewhere.
  bool mind_others()
  {
    std::vector<Other> others;
    bool driving = false;
    for (const auto & [robot, heard] : others_) {
      if ((now() - heard.at).seconds() > kGone) {continue;}
      others.push_back(heard.other);
      driving = driving || heard.other.goal.has_value();
    }
    planner_.set_others(std::move(others));
    return driving;
  }

  void start(const std::shared_ptr<ExploreHandle> & handle)
  {
    if (active_) {
      stop_driving();
      finish(false, /*succeeded=*/ false);
    }
    active_ = handle;
    planner_.clear_blacklist();
    empty_plans_ = 0;
    looks_ = 0;
    first_looks_ = look_round_ ? 0 : kLooks;
    excused_ = 0;
    stuck_since_.reset();
    last_ready_ = now();
    RCLCPP_INFO(
      get_logger(), "exploring%s%s", handle->get_goal()->until_place.empty() ? "" : " until ",
      handle->get_goal()->until_place.c_str());
  }

  bool place_found() const
  {
    const auto & wanted = active_->get_goal()->until_place;
    return std::any_of(
      places_.places.begin(), places_.places.end(),
      [&](const auto & place) {return place.name == wanted;});
  }

  double explored_area() const
  {
    if (!map_) {return 0.0;}
    std::size_t known = 0;
    for (std::size_t i = 0; i < map_->size(); ++i) {
      known += map_->free(map_->cell(i)) ? 1U : 0U;
    }
    return static_cast<double>(known) * map_->resolution() * map_->resolution();
  }

  void finish(bool complete, bool succeeded)
  {
    auto result = std::make_shared<Explore::Result>();
    result->complete = complete;
    result->explored_area = static_cast<float>(explored_area());
    if (active_->is_canceling()) {
      active_->canceled(result);
    } else if (succeeded) {
      active_->succeed(result);
    } else {
      active_->abort(result);
    }
    active_.reset();
  }

  /// Cancels the Nav2 goal. A goal still awaiting acceptance is cancelled when it arrives.
  void stop_driving()
  {
    ++sequence_;
    if (unfinished_ > 0 && !stop_requested_) {stop_requested_ = now();}
    if (nav_handle_) {
      navigate_->async_cancel_goal(nav_handle_);
      nav_handle_.reset();
    }
    goal_.reset();
  }

  /// Nav2 drops a new goal that arrives while the previous one is still being cancelled, so the
  /// result, which invites the caller to send one, waits for Nav2 to be done with ours.
  bool nav_stopped()
  {
    if (unfinished_ > 0 && stop_requested_ &&
      (now() - *stop_requested_).seconds() <= kCancelTimeout)
    {
      return false;
    }
    if (stop_requested_) {  // Stopped, or Nav2 never said so: stop waiting.
      unfinished_ = 0;
      stop_requested_.reset();
    }
    return true;
  }

  void step()
  {
    if (!active_ || std::exchange(skip_step_, false)) {return;}
    const bool canceling = active_->is_canceling();
    if (canceling || (!active_->get_goal()->until_place.empty() && place_found())) {
      stop_driving();
      if (nav_stopped()) {finish(false, !canceling);}
      return;
    }
    const auto robot = lookup(base_frame_);
    if (!map_ || !robot || !localised() || !navigate_->action_server_is_ready()) {
      if ((now() - last_ready_).seconds() > map_timeout_) {
        RCLCPP_ERROR(get_logger(), "no map, robot pose or Nav2 after %.0f s", map_timeout_);
        stop_driving();
        finish(false, false);
      }
      return;
    }

    last_ready_ = now();
    const bool others_driving = mind_others();

    auto feedback = std::make_shared<Explore::Feedback>();
    feedback->explored_area = static_cast<float>(explored_area());
    feedback->frontiers = static_cast<std::uint32_t>(planner_.frontier_count());
    active_->publish_feedback(feedback);

    // Nav2 can lose a goal that comes in just when the last one ends: accepted, but never begun.
    // That is not the goal's fault, so choose again, without waiting for the end of a lost one.
    if (goal_ && nav_handle_ && !heard_ && silent_ < kMaxSilent &&
      (now() - accepted_).seconds() > kSilent)
    {
      ++silent_;
      RCLCPP_WARN(get_logger(), "Nav2 accepted a goal but never began, choosing again");
      lost_ = sequence_;
      stop_driving();
      ended();
    }
    if (goal_) {
      if (progress_.stalled(*robot, now().seconds())) {
        RCLCPP_WARN(get_logger(), "no progress, giving up on this goal");
        planner_.blacklist(goal_->target);
        stop_driving();
      } else if (planner_.still_useful(*goal_, *map_)) {
        // Nearly at the end of a stage: hand over the next one before the robot stops.
        if (goal_->stage && distance(robot->point(), goal_->stage->point()) < kStageEnd) {
          const auto next = next_goal(*robot);
          const auto stop = next && next->stage ? next->stage : std::nullopt;
          if (next && (!stop || distance(robot->point(), stop->point()) > kStageEnd)) {
            drive(*next, *robot);
            return;
          }
        }
        // Something came into view on the way that leaves no room there, a pallet for example. If there
        // is nothing else to do, Nav2 goes on: it may be a passer-by.
        if (costmap_ && goal_->kind != Goal::Kind::kLook &&
          !fits(*costmap_, goal_->stage.value_or(goal_->pose).point()))
        {
          if (const auto next = next_goal(*robot)) {
            RCLCPP_INFO(get_logger(), "the robot does not fit there, choosing again");
            drive(*next, *robot);
            return;
          }
        }
        // What it sees on the way changes what is worth driving to.
        if ((now() - last_choice_).seconds() >= kRethink) {
          last_choice_ = now();
          if (const auto next = planner_.better(*map_, costmap(), *robot, *goal_)) {
            drive(*next, *robot);
          }
        }
        return;
      } else if (const auto next = next_goal(*robot)) {
        // Seen from afar: hand Nav2 the next goal while it still drives, so the robot need not stop.
        drive(*next, *robot);
        return;
      } else {
        stop_driving();
      }
    }

    // Also after start() preempted another exploration: see nav_stopped().
    if (!nav_stopped()) {return;}
    // First see what hangs around the starting point: later it would only be a detour back.
    if (first_looks_ == 0) {
      if (planner_.worth_looking_round(*map_, robot->point())) {
        first_yaw_ = robot->yaw;
      } else {
        first_looks_ = kLooks;
      }
    }
    if (first_looks_ < kLooks) {
      ++first_looks_;
      look(*robot, first_yaw_ + first_looks_ * kLookTurn);
      return;
    }
    auto next = next_goal(*robot);
    if (next) {
      empty_plans_ = 0;
      stuck_since_.reset();
      drive(*next, *robot);
      return;
    }
    if (planner_.stuck()) {
      // Boxed in (a person close by, say): that is not the same as having seen everything.
      if (!stuck_since_) {stuck_since_ = now();}
      if ((now() - *stuck_since_).seconds() > map_timeout_) {
        RCLCPP_ERROR(get_logger(), "no drivable space around the robot");
        finish(false, false);
      }
      return;
    }
    // What is left is on another robot's way, or it may still find more: only it can say.
    if (planner_.claimed() || others_driving) {
      if (!std::exchange(waiting_, true)) {
        RCLCPP_INFO(get_logger(), "nothing left for me, waiting for the others");
      }
      empty_plans_ = 0;
      return;
    }
    RCLCPP_INFO(
      get_logger(), "nothing to do from (%.2f, %.2f): %zu frontiers, map %dx%d", robot->x,
      robot->y, planner_.frontier_count(), map_->width(), map_->height());
    // A single empty plan can be a half-updated map: ask again before going on.
    if (++empty_plans_ < 3) {return;}
    // SLAM adds scans only when the robot moves or turns, so turn before declaring victory.
    if (looks_ < kLooks) {
      ++looks_;
      empty_plans_ = 0;
      look(*robot, robot->yaw + kLookTurn);
      return;
    }
    finish(true, true);
  }

  const Grid * costmap() const {return costmap_ ? &*costmap_ : nullptr;}

  /// Leftovers that are not worth their way are only for somebody who waits for a certain place.
  std::optional<Goal> next_goal(Pose2 robot)
  {
    auto goal = planner_.plan(*map_, costmap(), robot, false);
    if (!goal && !planner_.stuck() && !active_->get_goal()->until_place.empty()) {
      goal = planner_.plan(*map_, costmap(), robot, true);
    }
    return goal;
  }

  void look(Pose2 robot, double yaw)
  {
    const Pose2 turned{robot.x, robot.y, wrap(yaw)};
    drive(Goal{Goal::Kind::kLook, turned, robot.point(), 0.0}, robot);
  }

  /// Sends the goal to Nav2. If Nav2 is still driving to an earlier one, it takes over in motion.
  void drive(const Goal & goal, Pose2 robot)
  {
    static constexpr const char * kKinds[] = {"frontier", "viewpoint", "look"};
    RCLCPP_INFO(
      get_logger(), "%s goal (%.2f, %.2f, %.2f) from (%.2f, %.2f), %zu frontiers",
      kKinds[static_cast<int>(goal.kind)], goal.pose.x, goal.pose.y, goal.pose.yaw, robot.x,
      robot.y, planner_.frontier_count());
    const Pose2 stop = goal.stage.value_or(goal.pose);
    if (goal.stage) {RCLCPP_INFO(get_logger(), "in stages, first to (%.2f, %.2f)", stop.x, stop.y);}
    goal_ = goal;
    waiting_ = false;
    last_choice_ = now();
    share();
    progress_.reset(robot, now().seconds());

    Navigate::Goal request;
    request.pose.header.frame_id = map_frame_;
    request.pose.header.stamp = now();
    request.pose.pose.position.x = stop.x;
    request.pose.pose.position.y = stop.y;
    request.pose.pose.orientation.z = std::sin(stop.yaw / 2.0);
    request.pose.pose.orientation.w = std::cos(stop.yaw / 2.0);

    const auto sequence = ++sequence_;
    rclcpp_action::Client<Navigate>::SendGoalOptions options;
    options.goal_response_callback = [this, sequence](const NavigateHandle::SharedPtr & handle) {
        if (!handle) {ended();}
        if (sequence != sequence_) {
          if (handle) {navigate_->async_cancel_goal(handle);}
        } else if (!handle) {
          stop_driving();  // Nav2 is not ready: try again later without blaming the goal.
        } else {
          nav_handle_ = handle;
          accepted_ = now();
        }
      };
    heard_ = false;
    options.feedback_callback = [this, sequence](
      const NavigateHandle::SharedPtr &, const std::shared_ptr<const Navigate::Feedback> &) {
        if (sequence == sequence_) {
          heard_ = true;
          silent_ = 0;
        }
      };
    options.result_callback = [this, sequence](const NavigateHandle::WrappedResult & result) {
        if (sequence != lost_) {ended();}
        if (sequence != sequence_ || !goal_) {return;}
        // Cancelled from outside (a STOP): not the goal's fault, and no new goal at once, so that
        // the cancel of /explore can arrive first, even if a tick is already due. The timer goes on
        // if exploring is still wanted.
        if (result.code == rclcpp_action::ResultCode::CANCELED) {
          nav_handle_.reset();
          goal_.reset();
          skip_step_ = true;
          return;
        }
        // Failed for want of a pose, not because of the goal: choose again when SLAM is back. Not
        // for ever, though: a goal that cannot be reached must not hide behind a slow SLAM.
        if (result.code != rclcpp_action::ResultCode::SUCCEEDED && lost_lately() &&
          excused_ < kMaxExcused)
        {
          ++excused_;
          RCLCPP_WARN(get_logger(), "goal failed while the robot's pose was out of date");
          nav_handle_.reset();
          goal_.reset();
          return;
        }
        excused_ = 0;
        // Arrived but the frontier survives, or Nav2 gave up: do not pick it again.
        const bool stage_done =
          goal_->stage && result.code == rclcpp_action::ResultCode::SUCCEEDED;
        if (goal_->kind != Goal::Kind::kLook && !stage_done &&
          (result.code != rclcpp_action::ResultCode::SUCCEEDED ||
          goal_->kind == Goal::Kind::kViewpoint || (map_ && planner_.still_useful(*goal_, *map_))))
        {
          planner_.blacklist(goal_->target);
        }
        nav_handle_.reset();
        goal_.reset();
        step();  // choose the next goal now rather than at the next tick
      };
    ++unfinished_;
    navigate_->async_send_goal(request, options);
  }

  /// One of the Nav2 goals sent has ended.
  void ended()
  {
    if (unfinished_ > 0 && --unfinished_ == 0) {stop_requested_.reset();}
  }

  Planner planner_;
  ProgressMonitor progress_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  std::string map_frame_;
  std::string base_frame_;
  std::string camera_frame_;
  bool looks_ahead_{true};  ///< The camera's motor holds it in the view for driving.
  rclcpp::Subscription<rover_interfaces::msg::CameraHead>::SharedPtr head_sub_;
  double map_timeout_{30.0};
  double pose_timeout_{0.3};

  std::optional<Grid> map_;
  std::optional<Grid> costmap_;
  rover_interfaces::msg::PlaceArray places_;

  struct Heard
  {
    Other other;
    rclcpp::Time at;
  };
  static constexpr double kGone = 5.0;  // s without news from a robot, which reports every second
  std::string robot_;  ///< Its name among several, empty for one alone.
  std::map<std::string, Heard> others_;  ///< Those that explore too.
  bool waiting_{false};
  rclcpp::Publisher<Share>::SharedPtr share_;
  rclcpp::Subscription<Share>::SharedPtr others_sub_;
  rclcpp::TimerBase::SharedPtr share_timer_;

  std::shared_ptr<ExploreHandle> active_;
  std::optional<Goal> goal_;
  NavigateHandle::SharedPtr nav_handle_;
  std::uint64_t sequence_{0};
  bool skip_step_{false};  // the next step() does nothing
  static constexpr double kCancelTimeout = 3.0;  // s
  int unfinished_{0};  // Nav2 goals sent whose end has not been reported
  std::optional<rclcpp::Time> stop_requested_;
  static constexpr double kSilent = 5.0;  // s, Nav2 reports 100 times a second on a goal under way
  static constexpr int kMaxSilent = 2;    // in a row, then a goal without progress is given up
  rclcpp::Time accepted_;  // when Nav2 took the present goal
  bool heard_{false};      // Nav2 has reported on it
  int silent_{0};
  std::uint64_t lost_{0};  // the last goal given up for that, which has been counted as ended
  static constexpr double kRethink = 1.0;  // s
  rclcpp::Time last_choice_;  // when the present goal was chosen or last compared
  static constexpr double kStageEnd = 2.0;  // m
  static constexpr double kLostMemory = 1.0;  // s
  static constexpr int kMaxExcused = 5;  // failures in a row
  std::optional<rclcpp::Time> last_lost_;
  int excused_{0};
  int empty_plans_{0};
  static constexpr int kLooks = 3;          // turns on the spot before giving up
  static constexpr double kLookTurn = 2.1;  // rad, a third of a circle
  int looks_{0};
  bool look_round_{true};
  int first_looks_{0};  // turns on the spot at the start of an exploration
  double first_yaw_{0.0};  // before the first of them
  std::optional<rclcpp::Time> stuck_since_;
  rclcpp::Time last_ready_;

  rclcpp::Subscription<OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<OccupancyGrid>::SharedPtr costmap_sub_;
  rclcpp::Subscription<map_msgs::msg::OccupancyGridUpdate>::SharedPtr update_sub_;
  rclcpp::Subscription<rover_interfaces::msg::PlaceArray>::SharedPtr places_sub_;
  rclcpp_action::Client<Navigate>::SharedPtr navigate_;
  rclcpp_action::Server<Explore>::SharedPtr server_;
  rclcpp::TimerBase::SharedPtr coverage_timer_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace rover_explore

RCLCPP_COMPONENTS_REGISTER_NODE(rover_explore::Explorer)
