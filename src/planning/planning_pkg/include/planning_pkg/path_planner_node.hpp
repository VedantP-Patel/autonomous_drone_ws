// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#ifndef PLANNING_PKG__PATH_PLANNER_NODE_HPP_
#define PLANNING_PKG__PATH_PLANNER_NODE_HPP_

#include <memory>
#include <string>
#include <vector>

#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"

#include "drone_common/lifecycle_helpers.hpp"
#include "drone_interfaces/msg/height_map_grid.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "planning_pkg/planner_interface.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"

namespace planning_pkg
{

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

/// Composable LifecycleNode orchestrating pluginlib IGlobalPlanner backends and hysteresis replanning.
class PathPlannerNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  explicit PathPlannerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~PathPlannerNode() override;

protected:
  CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;

private:
  rcl_interfaces::msg::SetParametersResult onParameterChange(
    const std::vector<rclcpp::Parameter> & params);
  void planStep();

  std::unique_ptr<pluginlib::ClassLoader<IGlobalPlanner>> plugin_loader_;
  std::shared_ptr<IGlobalPlanner> planner_plugin_;
  std::unique_ptr<drone_common::FrequencyDiagnostic> diag_;

  rclcpp::TimerBase::SharedPtr auto_start_timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Point>::SharedPtr waypoint_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_sub_;
  rclcpp::Subscription<drone_interfaces::msg::HeightMapGrid>::SharedPtr height_sub_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::PointStamped>::SharedPtr safe_wp_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  nav_msgs::msg::OccupancyGrid::SharedPtr latest_grid_;
  drone_interfaces::msg::HeightMapGrid::SharedPtr latest_height_;
  geometry_msgs::msg::Point current_pos_{};
  geometry_msgs::msg::Point mission_waypoint_{};
  std::vector<geometry_msgs::msg::Point> active_waypoints_;
  bool has_odom_ = false;
  bool has_waypoint_ = false;
};

}  // namespace planning_pkg

#endif  // PLANNING_PKG__PATH_PLANNER_NODE_HPP_
