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

#ifndef FRONTIER_EXPLORER__EXPLORER_NODE_HPP_
#define FRONTIER_EXPLORER__EXPLORER_NODE_HPP_

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "frontier_explorer/frontier_search.hpp"
#include "frontier_explorer_msgs/msg/exploration_status.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav2_msgs/srv/save_map.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker_array.hpp"

namespace frontier_explorer
{

class ExplorerNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;
  using Status = frontier_explorer_msgs::msg::ExplorationStatus;
  using Trigger = std_srvs::srv::Trigger;
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  enum class State { kIdle, kExploring, kNavigating, kPaused, kReturningHome, kFinished };

  explicit ExplorerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  // Lifecycle transitions
  CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;

private:
  /// A frontier chosen as the next goal, with the exact point to send to Nav2.
  struct Candidate
  {
    const Frontier * frontier{nullptr};
    Point2D goal;
    double cost{0.0};
  };

  void declareParameters();
  void releaseInterfaces();
  void mapCallback(nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg);
  void costmapCallback(nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg);
  void explorationStep();

  // Robot pose
  std::optional<geometry_msgs::msg::Pose> getRobotPose();

  // Visualisation
  void publishMarkers(const std::vector<Frontier> & frontiers, const Frontier * selected);

  // Goal selection and navigation
  std::optional<Candidate> selectFrontier(
    const std::vector<Frontier> & frontiers, const GridMap & grid, const Point2D & robot);
  void sendGoal(const geometry_msgs::msg::Pose & target, const geometry_msgs::msg::Pose & robot);
  void onGoalResponse(uint64_t seq, const GoalHandle::SharedPtr & handle);
  void onFeedback(uint64_t seq, const std::shared_ptr<const NavigateToPose::Feedback> & feedback);
  void onResult(uint64_t seq, const GoalHandle::WrappedResult & result);

  // Exploration loop helpers
  void checkProgress(const geometry_msgs::msg::Pose & robot);
  void cancelCurrentGoal();
  bool isBlacklisted(const Point2D & p) const;
  void blacklist(const Point2D & p, const std::string & reason);
  void finishExploration(const geometry_msgs::msg::Pose & robot);

  // Control interface
  void onStart(const Trigger::Request::SharedPtr req, Trigger::Response::SharedPtr res);
  void onStop(const Trigger::Request::SharedPtr req, Trigger::Response::SharedPtr res);
  void onPause(const Trigger::Request::SharedPtr req, Trigger::Response::SharedPtr res);
  void startExploration();
  void saveMap();
  void publishStatus();

  // Parameters
  std::string map_topic_;
  std::string global_frame_;
  std::string robot_base_frame_;
  double planner_frequency_{1.0};
  FrontierSearchParams search_params_;
  bool visualize_{true};
  double distance_weight_{1.0};
  double size_weight_{0.5};
  double min_goal_distance_{0.75};
  std::string navigate_action_;
  std::string behavior_tree_;
  double blacklist_radius_{0.5};
  double progress_timeout_{30.0};
  int finish_after_empty_maps_{3};
  bool start_immediately_{true};
  bool return_to_home_{false};
  bool save_map_on_finish_{false};
  std::string map_save_path_;
  std::string map_saver_service_;
  bool use_costmap_{false};
  std::string costmap_topic_;
  int costmap_max_cost_{70};
  double information_gain_weight_{0.0};
  double information_gain_radius_{1.0};
  std::vector<Point2D> boundary_;

  // ROS interfaces
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_sub_;
  rclcpp_lifecycle::LifecyclePublisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp_lifecycle::LifecyclePublisher<Status>::SharedPtr status_pub_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
  rclcpp::Client<nav2_msgs::srv::SaveMap>::SharedPtr save_map_client_;
  rclcpp::Service<Trigger>::SharedPtr start_srv_;
  rclcpp::Service<Trigger>::SharedPtr stop_srv_;
  rclcpp::Service<Trigger>::SharedPtr pause_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  // State
  State state_{State::kIdle};
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr map_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr costmap_;
  GoalHandle::SharedPtr goal_handle_;
  uint64_t goal_seq_{0};        // identifies the current goal; stale callbacks are ignored
  Point2D current_goal_;
  geometry_msgs::msg::Pose last_progress_pose_;
  rclcpp::Time last_progress_time_;
  std::vector<Point2D> blacklist_;
  int empty_maps_{0};
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr last_empty_map_;
  rclcpp::Time start_time_;
  std::optional<geometry_msgs::msg::Pose> home_;
  std::size_t frontier_count_{0};
};

}  // namespace frontier_explorer

#endif  // FRONTIER_EXPLORER__EXPLORER_NODE_HPP_
