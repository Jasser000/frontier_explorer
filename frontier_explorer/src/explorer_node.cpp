// Copyright 2026 Jasser Zaag
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "frontier_explorer/explorer_node.hpp"

#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp_components/register_node_macro.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/exceptions.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace frontier_explorer
{

namespace
{

/// Copy a ROS occupancy grid into the ROS-free GridMap used by the algorithm.
GridMap toGridMap(const nav_msgs::msg::OccupancyGrid & msg)
{
  GridMap map;
  map.width = msg.info.width;
  map.height = msg.info.height;
  map.resolution = msg.info.resolution;
  map.origin_x = msg.info.origin.position.x;
  map.origin_y = msg.info.origin.position.y;
  map.data = msg.data;
  return map;
}

double distance2D(const Point2D & a, const Point2D & b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

double distance2D(const geometry_msgs::msg::Pose & a, const geometry_msgs::msg::Pose & b)
{
  return std::hypot(a.position.x - b.position.x, a.position.y - b.position.y);
}

/// Goal pose on a frontier, facing the direction of travel (a frontier has no heading).
geometry_msgs::msg::Pose makeGoalPose(const Point2D & goal, const geometry_msgs::msg::Pose & robot)
{
  geometry_msgs::msg::Pose pose;
  pose.position.x = goal.x;
  pose.position.y = goal.y;
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, std::atan2(goal.y - robot.position.y, goal.x - robot.position.x));
  pose.orientation = tf2::toMsg(q);
  return pose;
}

}  // namespace

ExplorerNode::ExplorerNode(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("frontier_explorer", options)
{
  // Only parameters are declared here, so that tools can list and set them while the
  // node is still unconfigured. Everything else is created in on_configure().
  start_time_ = now();
  declareParameters();
}

ExplorerNode::CallbackReturn ExplorerNode::on_configure(const rclcpp_lifecycle::State &)
{
  // The map is latched by SLAM: subscribe TRANSIENT_LOCAL to get the last map immediately.
  auto latched_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
  map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
    map_topic_, latched_qos,
    [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {mapCallback(msg);});
  if (use_costmap_) {
    costmap_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      costmap_topic_, latched_qos,
      [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {costmapCallback(msg);});
  }

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("~/frontiers", 10);
  status_pub_ = create_publisher<Status>("~/status", 10);

  nav_client_ = rclcpp_action::create_client<NavigateToPose>(this, navigate_action_);
  save_map_client_ = create_client<nav2_msgs::srv::SaveMap>(map_saver_service_);

  using std::placeholders::_1;
  using std::placeholders::_2;
  start_srv_ = create_service<Trigger>(
    "~/start", std::bind(&ExplorerNode::onStart, this, _1, _2));
  stop_srv_ = create_service<Trigger>(
    "~/stop", std::bind(&ExplorerNode::onStop, this, _1, _2));
  pause_srv_ = create_service<Trigger>(
    "~/pause", std::bind(&ExplorerNode::onPause, this, _1, _2));

  RCLCPP_INFO(
    get_logger(), "Configured (map: '%s', frames: '%s' -> '%s', %.2f Hz)",
    map_topic_.c_str(), global_frame_.c_str(), robot_base_frame_.c_str(), planner_frequency_);
  return CallbackReturn::SUCCESS;
}

ExplorerNode::CallbackReturn ExplorerNode::on_activate(const rclcpp_lifecycle::State &)
{
  marker_pub_->on_activate();
  status_pub_->on_activate();

  // create_timer uses the node clock, so it follows /clock when use_sim_time is true.
  const auto period = std::chrono::duration<double>(1.0 / planner_frequency_);
  timer_ = create_timer(period, [this]() {explorationStep();});

  if (start_immediately_) {
    startExploration();
  } else {
    state_ = State::kIdle;
    RCLCPP_INFO(get_logger(), "Active; call ~/start to begin exploring");
  }
  return CallbackReturn::SUCCESS;
}

ExplorerNode::CallbackReturn ExplorerNode::on_deactivate(const rclcpp_lifecycle::State &)
{
  cancelCurrentGoal();
  timer_.reset();
  state_ = State::kIdle;
  marker_pub_->on_deactivate();
  status_pub_->on_deactivate();
  RCLCPP_INFO(get_logger(), "Deactivated");
  return CallbackReturn::SUCCESS;
}

ExplorerNode::CallbackReturn ExplorerNode::on_cleanup(const rclcpp_lifecycle::State &)
{
  releaseInterfaces();
  RCLCPP_INFO(get_logger(), "Cleaned up");
  return CallbackReturn::SUCCESS;
}

ExplorerNode::CallbackReturn ExplorerNode::on_shutdown(const rclcpp_lifecycle::State &)
{
  cancelCurrentGoal();
  releaseInterfaces();
  return CallbackReturn::SUCCESS;
}

void ExplorerNode::releaseInterfaces()
{
  timer_.reset();
  start_srv_.reset();
  stop_srv_.reset();
  pause_srv_.reset();
  save_map_client_.reset();
  nav_client_.reset();
  status_pub_.reset();
  marker_pub_.reset();
  tf_listener_.reset();
  tf_buffer_.reset();
  costmap_sub_.reset();
  map_sub_.reset();
  map_.reset();
  costmap_.reset();
  last_empty_map_.reset();
  goal_handle_.reset();
  state_ = State::kIdle;
}

void ExplorerNode::costmapCallback(nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg)
{
  costmap_ = msg;
}

std::optional<geometry_msgs::msg::Pose> ExplorerNode::getRobotPose()
{
  try {
    // TimePointZero = "latest available": avoids extrapolation errors with slow SLAM TF.
    const auto tf = tf_buffer_->lookupTransform(
      global_frame_, robot_base_frame_, tf2::TimePointZero);
    geometry_msgs::msg::Pose pose;
    pose.position.x = tf.transform.translation.x;
    pose.position.y = tf.transform.translation.y;
    pose.position.z = tf.transform.translation.z;
    pose.orientation = tf.transform.rotation;
    return pose;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000, "Waiting for transform %s -> %s: %s",
      global_frame_.c_str(), robot_base_frame_.c_str(), ex.what());
    return std::nullopt;
  }
}

void ExplorerNode::declareParameters()
{
  rcl_interfaces::msg::ParameterDescriptor read_only;
  read_only.read_only = true;

  read_only.description = "Occupancy grid topic published by SLAM";
  map_topic_ = declare_parameter("map_topic", "map", read_only);

  read_only.description = "Fixed frame of the map, used for goals";
  global_frame_ = declare_parameter("global_frame", "map", read_only);

  read_only.description = "Robot base frame, as configured in Nav2";
  robot_base_frame_ = declare_parameter("robot_base_frame", "base_link", read_only);

  rcl_interfaces::msg::ParameterDescriptor frequency_desc;
  frequency_desc.description = "How often the exploration loop runs [Hz]";
  frequency_desc.read_only = true;
  frequency_desc.floating_point_range.resize(1);
  frequency_desc.floating_point_range[0].from_value = 0.1;
  frequency_desc.floating_point_range[0].to_value = 10.0;
  planner_frequency_ = declare_parameter("planner_frequency", 1.0, frequency_desc);

  // Frontier search
  search_params_.free_threshold = declare_parameter("free_threshold", 25);
  search_params_.min_frontier_size =
    static_cast<std::size_t>(declare_parameter("min_frontier_size", 5));
  visualize_ = declare_parameter("visualize", true);

  // Goal selection
  distance_weight_ = declare_parameter("distance_weight", 1.0);
  size_weight_ = declare_parameter("size_weight", 0.5);
  min_goal_distance_ = declare_parameter("min_goal_distance", 0.75);

  // Navigation
  read_only.description = "Name of the Nav2 NavigateToPose action server";
  navigate_action_ = declare_parameter("navigate_to_pose_action", "navigate_to_pose", read_only);
  behavior_tree_ = declare_parameter("behavior_tree", "");

  // Exploration loop
  blacklist_radius_ = declare_parameter("blacklist_radius", 0.5);
  progress_timeout_ = declare_parameter("progress_timeout", 30.0);
  finish_after_empty_maps_ = declare_parameter("finish_after_empty_maps", 3);

  // Control interface
  start_immediately_ = declare_parameter("start_immediately", true);
  return_to_home_ = declare_parameter("return_to_home", false);
  save_map_on_finish_ = declare_parameter("save_map_on_finish", false);
  map_save_path_ = declare_parameter("map_save_path", "");
  read_only.description = "nav2_map_server SaveMap service";
  map_saver_service_ = declare_parameter("map_saver_service", "map_saver/save_map", read_only);

  // Advanced goal selection
  read_only.description = "Pick goals away from obstacles using the Nav2 global costmap";
  use_costmap_ = declare_parameter("use_costmap", false, read_only);
  read_only.description = "nav_msgs/OccupancyGrid version of the Nav2 global costmap";
  costmap_topic_ = declare_parameter("costmap_topic", "global_costmap/costmap", read_only);
  costmap_max_cost_ = declare_parameter("costmap_max_cost", 70);
  information_gain_weight_ = declare_parameter("information_gain_weight", 0.0);
  information_gain_radius_ = declare_parameter("information_gain_radius", 1.0);

  const auto boundary = declare_parameter("boundary", std::vector<double>{});
  if (boundary.size() >= 6 && boundary.size() % 2 == 0) {
    for (std::size_t i = 0; i < boundary.size(); i += 2) {
      boundary_.push_back(Point2D{boundary[i], boundary[i + 1]});
    }
  } else if (!boundary.empty()) {
    RCLCPP_WARN(
      get_logger(), "Ignoring 'boundary': expected [x1, y1, x2, y2, x3, y3, ...] (>= 3 points)");
  }
}

void ExplorerNode::mapCallback(nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg)
{
  if (msg->header.frame_id != global_frame_) {
    RCLCPP_WARN_ONCE(
      get_logger(), "Map frame '%s' differs from global_frame '%s'",
      msg->header.frame_id.c_str(), global_frame_.c_str());
  }
  map_ = msg;
}

void ExplorerNode::explorationStep()
{
  if (state_ == State::kIdle || state_ == State::kPaused || state_ == State::kFinished) {
    publishStatus();
    return;
  }
  if (!map_) {
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 5000, "Waiting for map on '%s'...", map_topic_.c_str());
    return;
  }
  const auto robot = getRobotPose();
  if (!robot) {
    return;
  }
  if (!home_) {
    home_ = *robot;  // remember where exploration started
  }
  if (state_ == State::kReturningHome) {
    publishStatus();  // waiting for the result of the home goal
    return;
  }

  const GridMap grid = toGridMap(*map_);
  const Point2D robot_xy{robot->position.x, robot->position.y};
  const auto frontiers = findFrontiers(grid, robot_xy, search_params_);
  const auto best = selectFrontier(frontiers, grid, robot_xy);
  if (visualize_) {
    publishMarkers(frontiers, best ? best->frontier : nullptr);
  }

  if (!nav_client_->action_server_is_ready()) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000, "Waiting for action server '%s'...",
      navigate_action_.c_str());
    publishStatus();
    return;
  }
  if (state_ == State::kNavigating) {
    checkProgress(*robot);
    // Is the frontier we are driving to still there? The map may already have
    // revealed it from a distance; then there is no need to drive all the way.
    bool goal_still_frontier = false;
    for (const auto & f : frontiers) {
      for (const auto & c : f.cells) {
        if (distance2D(c, current_goal_) < blacklist_radius_) {
          goal_still_frontier = true;
          break;
        }
      }
      if (goal_still_frontier) {
        break;
      }
    }
    if (goal_still_frontier || state_ != State::kNavigating) {
      publishStatus();
      return;
    }
    RCLCPP_INFO(get_logger(), "Current frontier is explored, choosing a new goal");
    state_ = State::kExploring;
  }
  if (!best) {
    // Count map updates, not loop cycles: SLAM may publish the map much more slowly
    // than this loop runs, and only a new map can reveal new frontiers.
    if (map_ != last_empty_map_) {
      last_empty_map_ = map_;
      ++empty_maps_;
      RCLCPP_INFO(
        get_logger(), "No frontier in map update %d/%d", empty_maps_, finish_after_empty_maps_);
    }
    if (empty_maps_ >= finish_after_empty_maps_) {
      finishExploration(*robot);
    }
    publishStatus();
    return;
  }
  empty_maps_ = 0;
  sendGoal(makeGoalPose(best->goal, *robot), *robot);
  state_ = State::kNavigating;
  publishStatus();
}

std::optional<ExplorerNode::Candidate> ExplorerNode::selectFrontier(
  const std::vector<Frontier> & frontiers, const GridMap & grid, const Point2D & robot)
{
  std::optional<GridMap> costmap;
  if (use_costmap_ && costmap_) {
    costmap = toGridMap(*costmap_);
  }

  GoalConstraints constraints;
  constraints.robot = robot;
  constraints.min_distance = min_goal_distance_;
  if (costmap) {
    // Slide the goal along the frontier, away from obstacles.
    constraints.costmap = &*costmap;
    constraints.max_cost = costmap_max_cost_;
  }

  std::optional<Candidate> best;
  frontier_count_ = 0;
  for (const auto & f : frontiers) {
    const auto goal_cell = pickGoal(f, constraints);
    if (!goal_cell) {
      continue;
    }
    const Point2D goal = *goal_cell;
    if (isBlacklisted(goal) || !pointInPolygon(goal, boundary_)) {
      continue;
    }
    ++frontier_count_;

    // Lower cost is better: close frontiers are cheap, long frontiers promise more area.
    const double length = static_cast<double>(f.size()) * grid.resolution;
    double cost = distance_weight_ * f.distance - size_weight_ * length;
    if (information_gain_weight_ > 0.0) {
      // Information gain: unknown area visible from the goal [m^2].
      const double unknown_area = static_cast<double>(
        countUnknownInRadius(grid, goal, information_gain_radius_)) *
        grid.resolution * grid.resolution;
      cost -= information_gain_weight_ * unknown_area;
    }
    if (!best || cost < best->cost) {
      best = Candidate{&f, goal, cost};
    }
  }
  return best;
}

void ExplorerNode::sendGoal(
  const geometry_msgs::msg::Pose & target, const geometry_msgs::msg::Pose & robot)
{
  NavigateToPose::Goal nav_goal;
  nav_goal.pose.header.frame_id = global_frame_;
  nav_goal.pose.header.stamp = now();
  nav_goal.pose.pose = target;
  nav_goal.behavior_tree = behavior_tree_;

  const uint64_t seq = ++goal_seq_;
  rclcpp_action::Client<NavigateToPose>::SendGoalOptions options;
  options.goal_response_callback = [this, seq](const GoalHandle::SharedPtr & handle) {
      onGoalResponse(seq, handle);
    };
  options.feedback_callback = [this, seq](
    GoalHandle::SharedPtr, const std::shared_ptr<const NavigateToPose::Feedback> feedback) {
      onFeedback(seq, feedback);
    };
  options.result_callback = [this, seq](const GoalHandle::WrappedResult & result) {
      onResult(seq, result);
    };
  nav_client_->async_send_goal(nav_goal, options);

  current_goal_ = Point2D{target.position.x, target.position.y};
  last_progress_pose_ = robot;
  last_progress_time_ = now();
  RCLCPP_INFO(get_logger(), "New goal: (%.2f, %.2f)", target.position.x, target.position.y);
}

void ExplorerNode::onGoalResponse(uint64_t seq, const GoalHandle::SharedPtr & handle)
{
  if (seq != goal_seq_) {
    return;  // an older goal; we have already moved on
  }
  if (!handle) {
    RCLCPP_WARN(get_logger(), "Goal was rejected by Nav2");
    blacklist(current_goal_, "rejected");
    if (state_ == State::kNavigating) {
      state_ = State::kExploring;
    }
    return;
  }
  goal_handle_ = handle;
}

void ExplorerNode::onFeedback(
  uint64_t seq, const std::shared_ptr<const NavigateToPose::Feedback> & feedback)
{
  if (seq != goal_seq_) {
    return;
  }
  RCLCPP_DEBUG(
    get_logger(), "Distance remaining: %.2f m, recoveries: %d",
    feedback->distance_remaining, feedback->number_of_recoveries);
}

void ExplorerNode::onResult(uint64_t seq, const GoalHandle::WrappedResult & result)
{
  if (seq != goal_seq_) {
    return;  // result of a goal we replaced (Nav2 reports it as aborted/canceled)
  }
  goal_handle_.reset();

  if (state_ == State::kReturningHome) {
    if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
      RCLCPP_INFO(get_logger(), "Back at the start pose");
    } else {
      RCLCPP_WARN(get_logger(), "Could not return to the start pose");
    }
    state_ = State::kFinished;
    saveMap();
    publishStatus();
    return;
  }

  switch (result.code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      // If this frontier is still there although the robot stands on it, the sensor
      // cannot see it (e.g. closer than the lidar's minimum range): never come back.
      blacklist_.push_back(current_goal_);
      RCLCPP_INFO(get_logger(), "Goal reached");
      break;
    case rclcpp_action::ResultCode::ABORTED:
      blacklist(
        current_goal_, "aborted, Nav2 error " + std::to_string(result.result->error_code));
      break;
    case rclcpp_action::ResultCode::CANCELED:
      RCLCPP_INFO(get_logger(), "Goal canceled");
      break;
    default:
      RCLCPP_WARN(get_logger(), "Unknown goal result");
      break;
  }
  if (state_ == State::kNavigating) {
    state_ = State::kExploring;
  }
}

void ExplorerNode::checkProgress(const geometry_msgs::msg::Pose & robot)
{
  constexpr double kMinProgress = 0.1;  // [m]
  if (distance2D(robot, last_progress_pose_) > kMinProgress) {
    last_progress_pose_ = robot;
    last_progress_time_ = now();
    return;
  }
  if ((now() - last_progress_time_).seconds() > progress_timeout_) {
    blacklist(current_goal_, "no progress for " + std::to_string(progress_timeout_) + " s");
    cancelCurrentGoal();
    state_ = State::kExploring;
  }
}

void ExplorerNode::cancelCurrentGoal()
{
  ++goal_seq_;  // ignore every callback of the goal we are canceling
  if (goal_handle_ && nav_client_) {
    nav_client_->async_cancel_goal(goal_handle_);
    goal_handle_.reset();
  }
}

bool ExplorerNode::isBlacklisted(const Point2D & p) const
{
  for (const auto & b : blacklist_) {
    if (distance2D(p, b) < blacklist_radius_) {
      return true;
    }
  }
  return false;
}

void ExplorerNode::blacklist(const Point2D & p, const std::string & reason)
{
  blacklist_.push_back(p);
  RCLCPP_WARN(get_logger(), "Blacklisted goal (%.2f, %.2f): %s", p.x, p.y, reason.c_str());
}

void ExplorerNode::finishExploration(const geometry_msgs::msg::Pose & robot)
{
  RCLCPP_INFO(
    get_logger(), "Exploration finished in %.0f s", (now() - start_time_).seconds());
  if (return_to_home_ && home_) {
    RCLCPP_INFO(get_logger(), "Returning to the start pose");
    state_ = State::kReturningHome;
    sendGoal(*home_, robot);
    return;
  }
  state_ = State::kFinished;
  saveMap();
}

void ExplorerNode::startExploration()
{
  blacklist_.clear();
  empty_maps_ = 0;
  last_empty_map_.reset();
  home_.reset();
  start_time_ = now();
  state_ = State::kExploring;
  RCLCPP_INFO(get_logger(), "Exploration started");
}

void ExplorerNode::onStart(const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr res)
{
    if (!timer_) {
    res->success = false;
    res->message = "Node is not active";
    return;
  }
  switch (state_) {
    case State::kPaused:
      state_ = State::kExploring;  // resume: keep the blacklist and the start pose
      res->success = true;
      res->message = "Exploration resumed";
      break;
    case State::kIdle:
    case State::kFinished:
      startExploration();
      res->success = true;
      res->message = "Exploration started";
      break;
    default:
      res->success = false;
      res->message = "Already exploring";
      break;
  }
  publishStatus();
}

void ExplorerNode::onPause(const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr res)
{
  if (state_ != State::kExploring && state_ != State::kNavigating) {
    res->success = false;
    res->message = "Not exploring";
    return;
  }
  cancelCurrentGoal();
  state_ = State::kPaused;
  res->success = true;
  res->message = "Exploration paused; call ~/start to resume";
  publishStatus();
}

void ExplorerNode::onStop(const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr res)
{
  if (!timer_) {
    res->success = false;
    res->message = "Node is not active";
    return;
  }
  cancelCurrentGoal();
  state_ = State::kIdle;
  res->success = true;
  res->message = "Exploration stopped";
  publishStatus();
}

void ExplorerNode::saveMap()
{
  if (!save_map_on_finish_) {
    return;
  }
  if (map_save_path_.empty()) {
    RCLCPP_WARN(get_logger(), "save_map_on_finish is true but map_save_path is empty");
    return;
  }
  if (!save_map_client_->service_is_ready()) {
    RCLCPP_WARN(
      get_logger(), "Map saver service '%s' is not available", map_saver_service_.c_str());
    return;
  }
  auto request = std::make_shared<nav2_msgs::srv::SaveMap::Request>();
  request->map_topic = map_topic_;
  request->map_url = map_save_path_;
  request->image_format = "pgm";
  request->map_mode = "trinary";
  request->free_thresh = 0.25f;
  request->occupied_thresh = 0.65f;
  save_map_client_->async_send_request(
    request, [this](rclcpp::Client<nav2_msgs::srv::SaveMap>::SharedFuture future) {
      if (future.get()->result) {
        RCLCPP_INFO(get_logger(), "Map saved to '%s'", map_save_path_.c_str());
      } else {
        RCLCPP_ERROR(get_logger(), "Map saver failed to save '%s'", map_save_path_.c_str());
      }
    });
}

void ExplorerNode::publishStatus()
{
  Status msg;
  msg.header.stamp = now();
  msg.header.frame_id = global_frame_;
  switch (state_) {
    case State::kIdle: msg.state = Status::IDLE; break;
    case State::kExploring: msg.state = Status::EXPLORING; break;
    case State::kNavigating: msg.state = Status::NAVIGATING; break;
    case State::kPaused: msg.state = Status::PAUSED; break;
    case State::kReturningHome: msg.state = Status::RETURNING_HOME; break;
    case State::kFinished: msg.state = Status::FINISHED; break;
  }
  msg.frontier_count = static_cast<uint32_t>(frontier_count_);
  msg.blacklisted_count = static_cast<uint32_t>(blacklist_.size());
  msg.current_goal.x = current_goal_.x;
  msg.current_goal.y = current_goal_.y;
  if (map_) {
    std::size_t known = 0;
    for (const auto v : map_->data) {
      known += (v >= 0) ? 1 : 0;
    }
    const double res = map_->info.resolution;
    msg.known_area = static_cast<float>(known * res * res);
  }
  msg.elapsed = now() - start_time_;
  status_pub_->publish(msg);
}

void ExplorerNode::publishMarkers(
  const std::vector<Frontier> & frontiers,
  const Frontier * selected)
{
  visualization_msgs::msg::MarkerArray array;
  const auto stamp = now();

  visualization_msgs::msg::Marker clear;
  clear.action = visualization_msgs::msg::Marker::DELETEALL;
  array.markers.push_back(clear);

  const double scale = map_ ? map_->info.resolution : 0.05;
  int id = 0;
  for (const auto & f : frontiers) {
    const bool is_selected = (&f == selected);
    const bool is_blacklisted = isBlacklisted(f.goal);

    visualization_msgs::msg::Marker cells;
    cells.header.frame_id = global_frame_;
    cells.header.stamp = stamp;
    cells.ns = "frontier_cells";
    cells.id = id;
    cells.type = visualization_msgs::msg::Marker::POINTS;
    cells.action = visualization_msgs::msg::Marker::ADD;
    cells.pose.orientation.w = 1.0;
    cells.scale.x = scale;
    cells.scale.y = scale;
    // green = selected, red = blacklisted, blue = candidate
    cells.color.r = is_blacklisted ? 1.0f : 0.0f;
    cells.color.g = is_selected ? 1.0f : 0.0f;
    cells.color.b = (!is_selected && !is_blacklisted) ? 1.0f : 0.0f;
    cells.color.a = 1.0f;
    for (const auto & c : f.cells) {
      geometry_msgs::msg::Point p;
      p.x = c.x;
      p.y = c.y;
      cells.points.push_back(p);
    }
    array.markers.push_back(cells);

    visualization_msgs::msg::Marker goal;
    goal.header = cells.header;
    goal.ns = "frontier_goals";
    goal.id = id;
    goal.type = visualization_msgs::msg::Marker::SPHERE;
    goal.action = visualization_msgs::msg::Marker::ADD;
    goal.pose.position.x = f.goal.x;
    goal.pose.position.y = f.goal.y;
    goal.pose.orientation.w = 1.0;
    const double size = is_selected ? 0.3 : 0.15;
    goal.scale.x = size;
    goal.scale.y = size;
    goal.scale.z = size;
    goal.color = cells.color;
    array.markers.push_back(goal);
    ++id;
  }

  if (!boundary_.empty()) {
    // Show the exploration boundary as a closed yellow line.
    visualization_msgs::msg::Marker line;
    line.header.frame_id = global_frame_;
    line.header.stamp = stamp;
    line.ns = "boundary";
    line.id = 0;
    line.type = visualization_msgs::msg::Marker::LINE_STRIP;
    line.action = visualization_msgs::msg::Marker::ADD;
    line.pose.orientation.w = 1.0;
    line.scale.x = 0.05;
    line.color.r = 1.0f;
    line.color.g = 1.0f;
    line.color.a = 1.0f;
    for (std::size_t i = 0; i <= boundary_.size(); ++i) {
      geometry_msgs::msg::Point p;
      p.x = boundary_[i % boundary_.size()].x;
      p.y = boundary_[i % boundary_.size()].y;
      line.points.push_back(p);
    }
    array.markers.push_back(line);
  }
  marker_pub_->publish(array);
}

}  // namespace frontier_explorer

RCLCPP_COMPONENTS_REGISTER_NODE(frontier_explorer::ExplorerNode)
