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
#include <memory>
#include <string>
#include <vector>

#include "rclcpp_components/register_node_macro.hpp"
#include "tf2/exceptions.h"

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

}  // namespace

ExplorerNode::ExplorerNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("frontier_explorer", options)
{
  declareParameters();

  // The map is latched by SLAM: subscribe TRANSIENT_LOCAL to get the last map immediately.
  auto map_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
  map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
    map_topic_, map_qos,
    [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {mapCallback(msg);});

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("~/frontiers", 10);

  // create_timer uses the node clock, so it follows /clock when use_sim_time is true.
  const auto period = std::chrono::duration<double>(1.0 / planner_frequency_);
  timer_ = create_timer(period, [this]() {explorationStep();});

  RCLCPP_INFO(
    get_logger(), "Frontier explorer started (map: '%s', frames: '%s' -> '%s', %.2f Hz)",
    map_topic_.c_str(), global_frame_.c_str(), robot_base_frame_.c_str(), planner_frequency_);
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
  if (!map_) {
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 5000, "Waiting for map on '%s'...", map_topic_.c_str());
    return;
  }
  const auto robot = getRobotPose();
  if (!robot) {
    return;
  }
  const GridMap grid = toGridMap(*map_);
  const Point2D robot_xy{robot->position.x, robot->position.y};
  const auto frontiers = findFrontiers(grid, robot_xy, search_params_);
  const auto best = selectFrontier(frontiers, grid, robot_xy);
  if (visualize_) {
    publishMarkers(frontiers, best ? best->frontier : nullptr);
  }
  if (best) {
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 5000, "%zu frontiers, best goal (%.2f, %.2f), cost %.2f",
      frontiers.size(), best->goal.x, best->goal.y, best->cost);
  }

}

std::optional<ExplorerNode::Candidate> ExplorerNode::selectFrontier(
  const std::vector<Frontier> & frontiers, const GridMap & grid, const Point2D & robot)
{
  GoalConstraints constraints;
  constraints.robot = robot;
  constraints.min_distance = min_goal_distance_;

  std::optional<Candidate> best;
  for (const auto & f : frontiers) {
    const auto goal_cell = pickGoal(f, constraints);
    if (!goal_cell) {
      continue;
    }
    const Point2D goal = *goal_cell;

    // Lower cost is better: close frontiers are cheap, long frontiers promise more area.
    const double length = static_cast<double>(f.size()) * grid.resolution;
    const double cost = distance_weight_ * f.distance - size_weight_ * length;
    if (!best || cost < best->cost) {
      best = Candidate{&f, goal, cost};
    }
  }
  return best;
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
    // green = selected, blue = candidate
    cells.color.g = is_selected ? 1.0f : 0.0f;
    cells.color.b = is_selected ? 0.0f : 1.0f;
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
  marker_pub_->publish(array);
}

}  // namespace frontier_explorer

RCLCPP_COMPONENTS_REGISTER_NODE(frontier_explorer::ExplorerNode)
