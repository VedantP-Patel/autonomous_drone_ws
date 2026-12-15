// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#include "planning_pkg/path_planner_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <utility>

#include "rclcpp_components/register_node_macro.hpp"

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "planning_pkg/path_smoother.hpp"

using namespace std::chrono_literals;

namespace planning_pkg
{

PathPlannerNode::PathPlannerNode(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode(
    "path_planner",
    rclcpp::NodeOptions(options).use_intra_process_comms(true))
{
  declare_parameter("planner_plugin", "planning_pkg::LazyThetaStarPlanner");
  declare_parameter("lethal_cost_threshold", 95);
  declare_parameter("los_cost_threshold", 35);
  declare_parameter("replan_cost_threshold", 50);
  declare_parameter("lookahead_distance", 1.45);
  declare_parameter("replan_improvement_ratio", 0.88);
  declare_parameter("esdf_weight", 0.28);
  declare_parameter("esdf_quad_weight", 36.0);
  declare_parameter("climb_weight", 4.5);
  declare_parameter("max_climb_agl", 6.0);
  declare_parameter("desired_agl", 2.5);
  declare_parameter("min_agl", 1.1);
  declare_parameter("vertical_clearance", 1.25);
  declare_parameter("pose_topic", "/odom");

  param_cb_handle_ = add_on_set_parameters_callback(
    std::bind(&PathPlannerNode::onParameterChange, this, std::placeholders::_1));
  diag_ = std::make_unique<drone_common::FrequencyDiagnostic>(
    this, "path_planner", "planner_hz", 2.0, 20.0);
  auto_start_timer_ = drone_common::setupAutoStartLifecycle(this, true);
}

PathPlannerNode::~PathPlannerNode()
{
  planner_plugin_.reset();
  plugin_loader_.reset();
}

rcl_interfaces::msg::SetParametersResult PathPlannerNode::onParameterChange(
  const std::vector<rclcpp::Parameter> & params)
{
  rcl_interfaces::msg::SetParametersResult res;
  res.successful = true;
  for (const auto & p : params) {
    if (p.get_name() == "lookahead_distance" && p.as_double() <= 0.2) {
      res.successful = false;
      res.reason = "lookahead_distance must be > 0.2m";
    } else if (p.get_name() == "esdf_weight" && p.as_double() < 0.0) {
      res.successful = false;
      res.reason = "esdf_weight must be >= 0.0";
    }
  }
  return res;
}

CallbackReturn PathPlannerNode::on_configure(const rclcpp_lifecycle::State &)
{
  plugin_loader_ = std::make_unique<pluginlib::ClassLoader<IGlobalPlanner>>(
    "planning_pkg", "planning_pkg::IGlobalPlanner");
  const std::string plugin_name = get_parameter("planner_plugin").as_string();
  try {
    planner_plugin_ = plugin_loader_->createSharedInstance(plugin_name);
  } catch (const pluginlib::PluginlibException & e) {
    RCLCPP_ERROR(get_logger(), "Failed loading planner plugin %s: %s",
      plugin_name.c_str(), e.what());
    return CallbackReturn::FAILURE;
  }

  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    get_parameter("pose_topic").as_string(), 10,
    [this](const nav_msgs::msg::Odometry & msg) {
      current_pos_ = msg.pose.pose.position;
      has_odom_ = true;
    });

  waypoint_sub_ = create_subscription<geometry_msgs::msg::Point>(
    "/mission_waypoint", 10,
    [this](const geometry_msgs::msg::Point & msg) {
      const double d = std::hypot(msg.x - mission_waypoint_.x, msg.y - mission_waypoint_.y);
      mission_waypoint_ = msg;
      if (!has_waypoint_ || d > 0.25) {
        active_waypoints_.clear();
      }
      has_waypoint_ = true;
    });

  grid_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
    "/occupancy_grid", 10,
    [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
      latest_grid_ = msg;
    });
  height_sub_ = create_subscription<drone_interfaces::msg::HeightMapGrid>(
    "/height_map", 10,
    [this](const drone_interfaces::msg::HeightMapGrid::SharedPtr msg) {
      latest_height_ = msg;
    });

  path_pub_ = create_publisher<nav_msgs::msg::Path>("/planned_path", 10);
  safe_wp_pub_ = create_publisher<geometry_msgs::msg::PointStamped>("/safe_waypoint", 10);
  RCLCPP_INFO(get_logger(), "PathPlannerNode configured (%s plugin)", plugin_name.c_str());
  return CallbackReturn::SUCCESS;
}

CallbackReturn PathPlannerNode::on_activate(const rclcpp_lifecycle::State &)
{
  path_pub_->on_activate();
  safe_wp_pub_->on_activate();
  timer_ = create_wall_timer(100ms, std::bind(&PathPlannerNode::planStep, this));
  return CallbackReturn::SUCCESS;
}

CallbackReturn PathPlannerNode::on_deactivate(const rclcpp_lifecycle::State &)
{
  if (timer_) {
    timer_->cancel();
    timer_.reset();
  }
  path_pub_->on_deactivate();
  safe_wp_pub_->on_deactivate();
  return CallbackReturn::SUCCESS;
}

CallbackReturn PathPlannerNode::on_cleanup(const rclcpp_lifecycle::State &)
{
  if (timer_) {
    timer_->cancel();
    timer_.reset();
  }
  odom_sub_.reset();
  waypoint_sub_.reset();
  grid_sub_.reset();
  height_sub_.reset();
  path_pub_.reset();
  safe_wp_pub_.reset();
  planner_plugin_.reset();
  plugin_loader_.reset();
  return CallbackReturn::SUCCESS;
}

CallbackReturn PathPlannerNode::on_shutdown(const rclcpp_lifecycle::State & state)
{
  return on_cleanup(state);
}

void PathPlannerNode::planStep()
{
  if (!has_odom_ || !has_waypoint_ || !planner_plugin_) {
    return;
  }

  PlannerConfig cfg;
  cfg.lethal_cost_threshold = static_cast<int>(get_parameter("lethal_cost_threshold").as_int());
  cfg.los_cost_threshold = static_cast<int>(get_parameter("los_cost_threshold").as_int());
  cfg.esdf_weight = get_parameter("esdf_weight").as_double();
  cfg.esdf_quad_weight = get_parameter("esdf_quad_weight").as_double();
  cfg.climb_weight = get_parameter("climb_weight").as_double();
  cfg.max_climb_agl = get_parameter("max_climb_agl").as_double();
  cfg.desired_agl = get_parameter("desired_agl").as_double();
  cfg.min_agl = get_parameter("min_agl").as_double();
  cfg.vertical_clearance = get_parameter("vertical_clearance").as_double();
  planner_plugin_->configure(cfg);

  const int replan_cost = static_cast<int>(get_parameter("replan_cost_threshold").as_int());
  const double lookahead = get_parameter("lookahead_distance").as_double();
  const double improve_ratio = get_parameter("replan_improvement_ratio").as_double();

  std::vector<geometry_msgs::msg::Point> candidate;
  if (latest_grid_ && planner_plugin_->makePlanWithHeight(
      *latest_grid_, latest_height_.get(), current_pos_, mission_waypoint_, candidate))
  {
    bool existing_valid = active_waypoints_.size() >= 2;
    if (existing_valid) {
      double min_d = std::numeric_limits<double>::infinity();
      for (size_t i = 0; i < active_waypoints_.size(); ++i) {
        min_d = std::min(
          min_d,
          std::hypot(
            active_waypoints_[i].x - current_pos_.x,
            active_waypoints_[i].y - current_pos_.y));
        if (i > 0 && !PathSmoother::lineOfSightFree3D(
            *latest_grid_, latest_height_.get(),
            active_waypoints_[i - 1], active_waypoints_[i], replan_cost, cfg))
        {
          existing_valid = false;
          break;
        }
      }
      if (min_d > 1.2) {
        existing_valid = false;
      }
    }
    if (!existing_valid ||
      PathSmoother::pathScore(*latest_grid_, candidate) <
      improve_ratio * PathSmoother::pathScore(*latest_grid_, active_waypoints_))
    {
      active_waypoints_ = std::move(candidate);
    }
  } else if (active_waypoints_.empty()) {
    active_waypoints_ = {current_pos_, mission_waypoint_};
  }

  const auto stamp = this->now();
  nav_msgs::msg::Path path_msg;
  path_msg.header.stamp = stamp;
  path_msg.header.frame_id = "odom";
  for (const auto & pt : active_waypoints_) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header = path_msg.header;
    ps.pose.position = pt;
    ps.pose.orientation.w = 1.0;
    path_msg.poses.push_back(ps);
  }
  if (path_pub_->is_activated()) {
    path_pub_->publish(path_msg);
  }

  size_t closest_idx = 0;
  double best_d = std::numeric_limits<double>::infinity();
  for (size_t i = 0; i < active_waypoints_.size(); ++i) {
    const double d = std::hypot(
      active_waypoints_[i].x - current_pos_.x,
      active_waypoints_[i].y - current_pos_.y);
    if (d < best_d) {
      best_d = d;
      closest_idx = i;
    }
  }

  geometry_msgs::msg::Point carrot = mission_waypoint_;
  for (size_t i = closest_idx + 1; i < active_waypoints_.size(); ++i) {
    const double d = std::hypot(
      active_waypoints_[i].x - current_pos_.x,
      active_waypoints_[i].y - current_pos_.y);
    carrot = active_waypoints_[i];
    if (d >= lookahead) {
      break;
    }
  }

  geometry_msgs::msg::PointStamped safe_wp;
  safe_wp.header = path_msg.header;
  safe_wp.point = carrot;
  if (safe_wp_pub_->is_activated()) {
    safe_wp_pub_->publish(safe_wp);
  }
  diag_->tick();
}

}  // namespace planning_pkg

RCLCPP_COMPONENTS_REGISTER_NODE(planning_pkg::PathPlannerNode)
