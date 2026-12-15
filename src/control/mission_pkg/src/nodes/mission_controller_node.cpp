// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#include "isdc_autonomy/mission_controller_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>

#include "angles/angles.h"
#include "rclcpp_components/register_node_macro.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "isdc_autonomy/pursuit_controller.hpp"

using namespace std::chrono_literals;

namespace isdc_autonomy
{

MissionControllerNode::MissionControllerNode(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode(
    "mission_controller",
    rclcpp::NodeOptions(options).use_intra_process_comms(true))
{
  declare_parameter("pose_topic", "/odom");
  declare_parameter("kp", 1.2);
  declare_parameter("kp_yaw", 1.5);
  declare_parameter("max_speed", 1.5);
  declare_parameter("max_yaw_rate", 1.2);
  declare_parameter("takeoff_alt", 2.0);
  declare_parameter("hover_duration", 2.0);
  declare_parameter("lookahead_dist", 1.45);
  declare_parameter("max_accel", 2.2);
  declare_parameter("waypoint_tolerance", 0.35);
  declare_parameter("home_tolerance", 0.5);
  declare_parameter("freeze_timeout", 0.5);
  declare_parameter("hover_timeout", 1.0);
  declare_parameter("emergency_timeout", 3.0);
  declare_parameter("safety_bubble_cost", 40.0);
  declare_parameter("safety_repulsion_gain", 1.00);
  declare_parameter("min_scan_brake_dist", 0.85);
  declare_parameter("min_scan_slow_dist", 1.65);
  declare_parameter("desired_agl_m", 2.5);
  declare_parameter("min_agl_m", 0.95);
  declare_parameter("waypoints_x", std::vector<double>{10.5, -10.5, 10.5, 0.0});
  declare_parameter("waypoints_y", std::vector<double>{10.5, 10.5, -10.5, 0.0});
  declare_parameter("waypoints_z", std::vector<double>{2.5, 2.5, 2.5, 2.5});

  param_cb_handle_ = add_on_set_parameters_callback(
    std::bind(&MissionControllerNode::onParameterChange, this, std::placeholders::_1));
  diag_ = std::make_unique<drone_common::FrequencyDiagnostic>(
    this, "flight_controller", "control_loop_hz", 10.0, 30.0);
  diag_->updater().add("mission_health", this, &MissionControllerNode::produceDiagnostics);
  auto_start_timer_ = drone_common::setupAutoStartLifecycle(this, true);
}

rcl_interfaces::msg::SetParametersResult MissionControllerNode::onParameterChange(
  const std::vector<rclcpp::Parameter> & params)
{
  rcl_interfaces::msg::SetParametersResult res;
  res.successful = true;
  for (const auto & p : params) {
    if (p.get_name() == "max_speed" && p.as_double() <= 0.05) {
      res.successful = false;
      res.reason = "max_speed must be > 0.05 m/s";
    } else if (p.get_name() == "takeoff_alt" && p.as_double() < 0.3) {
      res.successful = false;
      res.reason = "takeoff_alt must be >= 0.3 m";
    } else if (p.get_name() == "waypoint_tolerance" && p.as_double() <= 0.05) {
      res.successful = false;
      res.reason = "waypoint_tolerance must be > 0.05 m";
    }
  }
  return res;
}

void MissionControllerNode::produceDiagnostics(diagnostic_updater::DiagnosticStatusWrapper & stat)
{
  if (!received_first_odom_) {
    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::WARN, "Waiting for initial odometry");
  } else if (failsafe_level_ != FailsafeLevel::NONE) {
    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR, "Odometry failsafe active");
  } else {
    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, stateToString(state_));
  }
  stat.add("mission_state", stateToString(state_));
  stat.add("battery_percent", battery_percent_);
  stat.add("waypoint_idx", static_cast<int>(current_wp_idx_));
}

CallbackReturn MissionControllerNode::on_configure(const rclcpp_lifecycle::State &)
{
  const auto wx = get_parameter("waypoints_x").as_double_array();
  const auto wy = get_parameter("waypoints_y").as_double_array();
  const auto wz = get_parameter("waypoints_z").as_double_array();
  if (!wx.empty() && wx.size() == wy.size() && wx.size() == wz.size()) {
    waypoints_.clear();
    waypoints_.reserve(wx.size());
    for (size_t i = 0; i < wx.size(); ++i) {
      waypoints_.push_back({wx[i], wy[i], wz[i]});
    }
    RCLCPP_INFO(get_logger(), "Loaded %zu mission waypoints from parameters.", waypoints_.size());
  } else {
    RCLCPP_WARN(
      get_logger(),
      "Invalid waypoints_x/y/z sizes (%zu/%zu/%zu); keeping %zu default waypoints.",
      wx.size(), wy.size(), wz.size(), waypoints_.size());
  }
  home_ = {0.0, 0.0, get_parameter("takeoff_alt").as_double()};
  cmd_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel", 10);
  mission_wp_pub_ = create_publisher<geometry_msgs::msg::Point>("/mission_waypoint", 10);
  state_pub_ = create_publisher<drone_interfaces::msg::MissionState>("/mission_state", 10);
  state_str_pub_ = create_publisher<std_msgs::msg::String>("/mission_state_str", 10);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);

  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    get_parameter("pose_topic").as_string(), 10,
    [this](const nav_msgs::msg::Odometry & msg) {
      current_x_ = msg.pose.pose.position.x;
      current_y_ = msg.pose.pose.position.y;
      current_z_ = msg.pose.pose.position.z;
      current_yaw_ = tf2::getYaw(msg.pose.pose.orientation);

      geometry_msgs::msg::TransformStamped tf_msg;
      tf_msg.header.stamp = this->now();
      tf_msg.header.frame_id = "odom";
      tf_msg.child_frame_id = "base_link";
      tf_msg.transform.translation.x = current_x_;
      tf_msg.transform.translation.y = current_y_;
      tf_msg.transform.translation.z = current_z_;
      tf_msg.transform.rotation = msg.pose.pose.orientation;
      tf_broadcaster_->sendTransform(tf_msg);
      last_odom_time_ = this->now();
      received_first_odom_ = true;
    });

  battery_sub_ = create_subscription<sensor_msgs::msg::BatteryState>(
    "/battery", 10, [this](const sensor_msgs::msg::BatteryState & msg) {
      if (msg.percentage >= 0.0f && msg.percentage <= 1.0f) {
        battery_percent_ = msg.percentage * 100.0f;
        received_battery_ = true;
      }
    });
  return_home_sub_ = create_subscription<std_msgs::msg::Bool>(
    "/return_home", 10, [this](const std_msgs::msg::Bool & msg) {
      if (msg.data && state_ != MissionState::LAND) {
        RCLCPP_INFO(get_logger(), "Operator requested return home.");
        setState(MissionState::RETURN_HOME);
      }
    });
  mission_abort_sub_ = create_subscription<std_msgs::msg::Bool>(
    "/mission_abort", 10, [this](const std_msgs::msg::Bool & msg) {
      if (msg.data && state_ != MissionState::LAND) {
        RCLCPP_WARN(get_logger(), "Mission aborted! Returning home.");
        setState(MissionState::RETURN_HOME);
      }
    });
  obstacle_sub_ = create_subscription<std_msgs::msg::Bool>(
    "/obstacle_detected", 10, [this](const std_msgs::msg::Bool & msg) {obstacle_detected_ = msg.data;});
  collision_sub_ = create_subscription<std_msgs::msg::Bool>(
    "/collision_warning", 10, [this](const std_msgs::msg::Bool & msg) {collision_warning_ = msg.data;});
  avoid_offset_sub_ = create_subscription<geometry_msgs::msg::Point>(
    "/avoidance_offset", 10, [this](const geometry_msgs::msg::Point & msg) {avoidance_offset_ = msg;});
  path_sub_ = create_subscription<nav_msgs::msg::Path>(
    "/planned_path", 10, [this](const nav_msgs::msg::Path::SharedPtr msg) {
      latest_path_ = msg;
      last_path_time_ = this->now();
      has_path_ = true;
    });
  flow_sub_ = create_subscription<drone_interfaces::msg::FlowStatus>(
    "/flow_status", 10, [this](const drone_interfaces::msg::FlowStatus & msg) {
      latest_flow_ = msg;
      last_flow_time_ = this->now();
      has_flow_ = true;
    });
  grid_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
    "/occupancy_grid", 10, [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
      latest_grid_ = msg;
      last_grid_time_ = this->now();
    });
  scan_sub_ = create_subscription<drone_interfaces::msg::MonoScan>(
    "/mono_scan", 10, [this](const drone_interfaces::msg::MonoScan::SharedPtr msg) {
      latest_scan_ = msg;
      last_scan_time_ = this->now();
    });
  landing_target_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
    "/landing_target", 10, [this](const geometry_msgs::msg::PointStamped & msg) {
      landing_target_ = msg;
      last_landing_target_time_ = this->now();
      has_landing_target_ = true;
    });
  land_detected_sub_ = create_subscription<std_msgs::msg::Bool>(
    "/land_detected", 10, [this](const std_msgs::msg::Bool & msg) {fcu_land_detected_ = msg.data;});
  terrain_sub_ = create_subscription<drone_interfaces::msg::TerrainStatus>(
    "/terrain_agl", 10, [this](const drone_interfaces::msg::TerrainStatus & msg) {
      latest_terrain_ = msg;
      last_terrain_time_ = this->now();
      has_terrain_ = true;
    });
  terrain_cue_sub_ = create_subscription<geometry_msgs::msg::Vector3Stamped>(
    "/front_terrain_cue", 10, [this](const geometry_msgs::msg::Vector3Stamped & msg) {
      latest_cue_ = msg;
      last_cue_time_ = this->now();
      has_cue_ = true;
    });

  return CallbackReturn::SUCCESS;
}

CallbackReturn MissionControllerNode::on_activate(const rclcpp_lifecycle::State &)
{
  cmd_pub_->on_activate();
  mission_wp_pub_->on_activate();
  state_pub_->on_activate();
  state_str_pub_->on_activate();
  timer_ = create_wall_timer(50ms, std::bind(&MissionControllerNode::controlLoop, this));
  return CallbackReturn::SUCCESS;
}

CallbackReturn MissionControllerNode::on_deactivate(const rclcpp_lifecycle::State &)
{
  if (timer_) {
    timer_->cancel();
    timer_.reset();
  }
  cmd_pub_->on_deactivate();
  mission_wp_pub_->on_deactivate();
  state_pub_->on_deactivate();
  state_str_pub_->on_deactivate();
  return CallbackReturn::SUCCESS;
}

CallbackReturn MissionControllerNode::on_cleanup(const rclcpp_lifecycle::State &)
{
  if (timer_) {
    timer_->cancel();
    timer_.reset();
  }
  odom_sub_.reset();
  battery_sub_.reset();
  return_home_sub_.reset();
  mission_abort_sub_.reset();
  obstacle_sub_.reset();
  collision_sub_.reset();
  avoid_offset_sub_.reset();
  path_sub_.reset();
  flow_sub_.reset();
  grid_sub_.reset();
  scan_sub_.reset();
  landing_target_sub_.reset();
  land_detected_sub_.reset();
  terrain_sub_.reset();
  terrain_cue_sub_.reset();
  cmd_pub_.reset();
  mission_wp_pub_.reset();
  state_pub_.reset();
  state_str_pub_.reset();
  tf_broadcaster_.reset();
  return CallbackReturn::SUCCESS;
}

CallbackReturn MissionControllerNode::on_shutdown(const rclcpp_lifecycle::State & s)
{
  return on_cleanup(s);
}

void MissionControllerNode::setState(MissionState new_state)
{
  if (state_ == new_state) {
    return;
  }
  RCLCPP_INFO(get_logger(), "State changed: %s -> %s",
    stateToString(state_), stateToString(new_state));
  state_ = new_state;
}

ControllerParams MissionControllerNode::readParams() const
{
  ControllerParams p;
  p.kp = get_parameter("kp").as_double();
  p.kp_yaw = get_parameter("kp_yaw").as_double();
  p.max_speed = get_parameter("max_speed").as_double();
  p.max_yaw_rate = get_parameter("max_yaw_rate").as_double();
  p.takeoff_alt = get_parameter("takeoff_alt").as_double();
  p.hover_duration = get_parameter("hover_duration").as_double();
  p.lookahead_dist = get_parameter("lookahead_dist").as_double();
  p.max_accel = get_parameter("max_accel").as_double();
  p.waypoint_tolerance = get_parameter("waypoint_tolerance").as_double();
  p.home_tolerance = get_parameter("home_tolerance").as_double();
  p.freeze_timeout = get_parameter("freeze_timeout").as_double();
  p.hover_timeout = get_parameter("hover_timeout").as_double();
  p.emergency_timeout = get_parameter("emergency_timeout").as_double();
  return p;
}

SafetyBubbleConfig MissionControllerNode::readSafetyConfig(double max_speed) const
{
  SafetyBubbleConfig cfg;
  cfg.safety_bubble_cost = get_parameter("safety_bubble_cost").as_double();
  cfg.safety_repulsion_gain = get_parameter("safety_repulsion_gain").as_double();
  cfg.min_scan_brake_dist = get_parameter("min_scan_brake_dist").as_double();
  cfg.min_scan_slow_dist = get_parameter("min_scan_slow_dist").as_double();
  cfg.max_speed = max_speed;
  return cfg;
}

void MissionControllerNode::publishTelemetry(const Waypoint & target)
{
  drone_interfaces::msg::MissionState ms;
  ms.state = stateToString(state_);
  ms.current_waypoint_idx = static_cast<uint32_t>(current_wp_idx_);
  ms.current_target.x = target.x;
  ms.current_target.y = target.y;
  ms.current_target.z = target.z;
  ms.battery_percent = static_cast<float>(battery_percent_);
  ms.failsafe_active = (failsafe_level_ != FailsafeLevel::NONE);
  if (state_pub_->is_activated()) {
    state_pub_->publish(ms);
  }

  std_msgs::msg::String ms_str;
  ms_str.data = ms.failsafe_active ? ("FAILSAFE_" + ms.state) : ms.state;
  if (state_str_pub_->is_activated()) {
    state_str_pub_->publish(ms_str);
  }

  geometry_msgs::msg::Point wp_msg;
  wp_msg.x = target.x;
  wp_msg.y = target.y;
  wp_msg.z = target.z;
  if (mission_wp_pub_->is_activated()) {
    mission_wp_pub_->publish(wp_msg);
  }
}

void MissionControllerNode::handleEmergencyAvoid(
  bool flow_fresh, bool flow_urgent, bool scan_urgent,
  double scan_r_min, double scan_open_side, bool path_fresh, bool stalled,
  bool & just_entered_avoid)
{
  const bool emergency_avoid = flow_urgent || scan_urgent || stalled ||
    ((collision_warning_ || obstacle_detected_) && (!path_fresh || scan_r_min < 1.15));
  const double cooldown_s = (stalled || scan_urgent) ? 1.5 : 3.5;
  const bool cooldown_ok = !has_avoided_ || (now() - last_avoid_time_).seconds() > cooldown_s;
  if (!emergency_avoid || !cooldown_ok || state_ == MissionState::TAKEOFF ||
    state_ == MissionState::HOVER || state_ == MissionState::LAND ||
    state_ == MissionState::RETURN_HOME || state_ == MissionState::AVOID_OBSTACLE)
  {
    return;
  }

  if (state_ == MissionState::FLY_TO_WAYPOINT && current_wp_idx_ < waypoints_.size()) {
    if (wp_avoid_idx_ != current_wp_idx_ || wp_avoid_window_start_.nanoseconds() == 0 ||
      (now() - wp_avoid_window_start_).seconds() > 18.0)
    {
      wp_avoid_idx_ = current_wp_idx_;
      wp_avoid_count_ = 1;
      wp_avoid_window_start_ = now();
    } else {
      wp_avoid_count_++;
    }
    const auto & g = waypoints_[current_wp_idx_];
    const double dist_to_goal = std::hypot(g.x - current_x_, g.y - current_y_);
    if (wp_avoid_count_ >= 3 && dist_to_goal <= 2.2) {
      RCLCPP_WARN(get_logger(),
        "Waypoint %zu unreachable/blocked after %d avoids (dist=%.2fm); advancing mission.",
        current_wp_idx_, wp_avoid_count_, dist_to_goal);
      wp_avoid_count_ = 0;
      has_avoid_target_ = false;
      avoid_from_stall_ = false;
      failsafe_monitor_.resetProgress();
      has_wp_progress_ = false;
      current_wp_idx_++;
      if (current_wp_idx_ >= waypoints_.size()) {
        setState(MissionState::RETURN_HOME);
      }
      return;
    }
  }

  resume_state_ = state_;
  avoid_from_stall_ = stalled || scan_urgent;
  avoid_steer_sign_ = (flow_fresh && std::abs(latest_flow_.steer_bias) > 0.12f) ?
    ((latest_flow_.steer_bias >= 0.0f) ? 1.0 : -1.0) : scan_open_side;
  const bool grid_fresh = latest_grid_ && (now() - last_grid_time_).seconds() <= 1.5;
  avoid_target_ = FailsafeMonitor::chooseAvoidTarget(
    grid_fresh ? latest_grid_.get() : nullptr,
    current_x_, current_y_, current_z_, current_yaw_,
    avoid_from_stall_, avoid_steer_sign_, avoidance_offset_);
  avoid_enter_time_ = now();
  has_avoid_target_ = true;
  failsafe_monitor_.resetProgress();
  just_entered_avoid = true;
  setState(MissionState::AVOID_OBSTACLE);
}

void MissionControllerNode::controlLoop()
{
  if (!received_first_odom_ || !cmd_pub_->is_activated()) {
    return;
  }

  const ControllerParams params = readParams();
  home_.z = params.takeoff_alt;
  const Waypoint active_goal =
    (state_ == MissionState::RETURN_HOME || current_wp_idx_ >= waypoints_.size()) ?
    home_ : waypoints_[current_wp_idx_];
  publishTelemetry(active_goal);

  const double odom_age = (now() - last_odom_time_).seconds();
  geometry_msgs::msg::TwistStamped cmd;
  cmd.header.stamp = now();
  cmd.header.frame_id = "base_link";

  failsafe_level_ = FailsafeMonitor::evaluateWatchdog(odom_age, params);
  switch (failsafe_level_) {
    case FailsafeLevel::NONE: break;
    case FailsafeLevel::FREEZE:
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Odometry delayed. Freezing.");
      cmd_pub_->publish(cmd);
      return;
    case FailsafeLevel::HOVER:
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Odometry stale. Hovering...");
      cmd_pub_->publish(cmd);
      return;
    case FailsafeLevel::EMERGENCY_LAND:
      setState(MissionState::LAND);
      failsafe_land_ = true;
      break;
  }

  if (!received_battery_) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Waiting for battery data...");
  } else if (const auto bat_next =
    FailsafeMonitor::evaluateBattery(received_battery_, battery_percent_, state_))
  {
    if (*bat_next == MissionState::LAND) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000,
        "Critical battery (%.1f%%)! Landing immediately.", battery_percent_);
    } else {
      RCLCPP_WARN(get_logger(), "Low battery (%.1f%%)! Returning home.", battery_percent_);
    }
    setState(*bat_next);
  }

  const bool path_fresh = has_path_ && latest_path_ && !latest_path_->poses.empty() &&
    (now() - last_path_time_).seconds() < 1.5;
  const bool flow_fresh = has_flow_ && (now() - last_flow_time_).seconds() < 0.8;
  const bool grid_fresh = latest_grid_ && (now() - last_grid_time_).seconds() <= 1.5;
  const bool scan_fresh = latest_scan_ && (now() - last_scan_time_).seconds() <= 0.8;
  const bool terrain_fresh = has_terrain_ && (now() - last_terrain_time_).seconds() < 1.0;
  const bool cue_fresh = has_cue_ && (now() - last_cue_time_).seconds() < 0.8;
  const double desired_agl = get_parameter("desired_agl_m").as_double();
  const double min_agl = get_parameter("min_agl_m").as_double();
  const double ahead_slope = (cue_fresh && latest_cue_.vector.z >= 0.25) ?
    latest_cue_.vector.x : 0.0;
  const double floor_ttc = (cue_fresh && latest_cue_.vector.z >= 0.25) ?
    latest_cue_.vector.y : 20.0;
  const drone_interfaces::msg::TerrainStatus * terrain_ptr =
    terrain_fresh ? &latest_terrain_ : nullptr;
  const bool flow_urgent = flow_fresh && latest_flow_.obstacle_looming &&
    latest_flow_.center_ttc < 0.90f;

  double scan_open_side = 1.0;
  const double scan_r_min = SafetyBubble::minScanFront(
    scan_fresh ? latest_scan_.get() : nullptr, 0.50, scan_open_side);
  const double brake_d = get_parameter("min_scan_brake_dist").as_double();
  const bool scan_urgent = (scan_r_min <= brake_d);

  bool stalled = false;
  if (state_ == MissionState::FLY_TO_WAYPOINT || state_ == MissionState::RETURN_HOME ||
    state_ == MissionState::AVOID_OBSTACLE)
  {
    stalled = failsafe_monitor_.checkStall(now().seconds(), current_x_, current_y_, prev_cmd_wz_);
  } else {
    failsafe_monitor_.resetProgress();
  }

  bool just_entered_avoid = false;
  handleEmergencyAvoid(
    flow_fresh, flow_urgent, scan_urgent, scan_r_min, scan_open_side,
    path_fresh, stalled, just_entered_avoid);

  switch (state_) {
    case MissionState::TAKEOFF: {
      const double error_z = params.takeoff_alt - current_z_;
      cmd.twist.linear.z = std::clamp(params.kp * error_z, -params.max_speed, params.max_speed);
      if (std::abs(error_z) < 0.15) {
        RCLCPP_INFO(get_logger(), "Reached %.1fm! Switching to FLY_TO_WAYPOINT.", params.takeoff_alt);
        setState(MissionState::FLY_TO_WAYPOINT);
      }
      break;
    }
    case MissionState::FLY_TO_WAYPOINT: {
      if (current_wp_idx_ >= waypoints_.size()) {
        setState(MissionState::RETURN_HOME);
      } else {
        const Waypoint & goal = waypoints_[current_wp_idx_];
        const double dist_to_goal = std::hypot(goal.x - current_x_, goal.y - current_y_);
        if (!has_wp_progress_ || wp_progress_idx_ != current_wp_idx_) {
          wp_progress_idx_ = current_wp_idx_;
          wp_best_goal_dist_ = dist_to_goal;
          wp_progress_time_ = now();
          has_wp_progress_ = true;
        } else if (dist_to_goal + 0.35 < wp_best_goal_dist_) {
          wp_best_goal_dist_ = dist_to_goal;
          wp_progress_time_ = now();
        } else if (dist_to_goal <= 2.5 && (now() - wp_progress_time_).seconds() >= 14.0) {
          RCLCPP_WARN(get_logger(),
            "Waypoint %zu stalled near goal (dist=%.2fm for 14s); advancing mission.",
            current_wp_idx_, dist_to_goal);
          wp_avoid_count_ = 0;
          has_wp_progress_ = false;
          failsafe_monitor_.resetProgress();
          current_wp_idx_++;
          if (current_wp_idx_ >= waypoints_.size()) {
            setState(MissionState::RETURN_HOME);
          }
          break;
        }

        Waypoint effective_goal = goal;
        if (path_fresh) {
          const auto & last_p = latest_path_->poses.back().pose.position;
          const double d_snap = std::hypot(last_p.x - goal.x, last_p.y - goal.y);
          if (d_snap <= 3.2 && d_snap > 0.35) {
            effective_goal = {last_p.x, last_p.y, goal.z};
          }
        }
        Waypoint carrot = PursuitController::selectLookahead(
          path_fresh ? latest_path_.get() : nullptr,
          grid_fresh ? latest_grid_.get() : nullptr,
          current_x_, current_y_, goal, params.lookahead_dist);
        carrot.z = TerrainFollower::computeTargetWorldZ(
          carrot.z, current_z_, terrain_ptr, ahead_slope, prev_cmd_vx_, desired_agl, min_agl);
        effective_goal.z = std::max(effective_goal.z, carrot.z);
        if (PursuitController::flyToward(
            carrot, effective_goal, current_x_, current_y_, current_z_, current_yaw_,
            params.waypoint_tolerance, params, cmd))
        {
          hover_start_time_ = now();
          wp_avoid_count_ = 0;
          has_wp_progress_ = false;
          RCLCPP_INFO(get_logger(),
            "Reached waypoint %zu (%.1f, %.1f, %.1f) at yaw %.2f rad. Hovering...",
            current_wp_idx_, effective_goal.x, effective_goal.y, effective_goal.z, current_yaw_);
          setState(MissionState::HOVER);
        }
      }
      break;
    }
    case MissionState::HOVER: {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
        "Hovering at (%.2f, %.2f, %.2f), yaw: %.2f rad...",
        current_x_, current_y_, current_z_, current_yaw_);
      const double elapsed = (now() - hover_start_time_).seconds();
      if (elapsed >= params.hover_duration * 0.5 && elapsed < params.hover_duration) {
        const Waypoint & next_wp = (current_wp_idx_ + 1 < waypoints_.size()) ?
          waypoints_[current_wp_idx_ + 1] : home_;
        const double dx = next_wp.x - current_x_, dy = next_wp.y - current_y_;
        if (std::hypot(dx, dy) > 0.5) {
          const double yaw_err = angles::shortest_angular_distance(current_yaw_, std::atan2(dy, dx));
          cmd.twist.angular.z = std::clamp(
            params.kp_yaw * yaw_err, -params.max_yaw_rate, params.max_yaw_rate);
        }
      }
      if (elapsed >= params.hover_duration) {
        current_wp_idx_++;
        wp_avoid_count_ = 0;
        has_wp_progress_ = false;
        if (current_wp_idx_ >= waypoints_.size()) {
          RCLCPP_INFO(get_logger(), "All waypoints complete! Returning home.");
          setState(MissionState::RETURN_HOME);
        } else {
          setState(MissionState::FLY_TO_WAYPOINT);
        }
      }
      break;
    }
    case MissionState::AVOID_OBSTACLE: {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
        "Avoiding obstacle toward (%.1f, %.1f, %.1f)...",
        avoid_target_.x, avoid_target_.y, avoid_target_.z);
      const double avoid_elapsed = (now() - avoid_enter_time_).seconds();
      if (!just_entered_avoid && (stalled || avoid_elapsed > 2.2)) {
        RCLCPP_WARN(get_logger(), "Avoidance %s; yielding back to A* path.",
          stalled ? "stalled" : "timed out");
        last_avoid_time_ = now();
        has_avoided_ = true;
        has_avoid_target_ = false;
        avoid_from_stall_ = false;
        failsafe_monitor_.resetProgress();
        setState(resume_state_);
      } else if (avoid_from_stall_ && avoid_elapsed < 0.95) {
        cmd.twist.linear.x = -0.85;
        cmd.twist.linear.y = 0.40 * avoid_steer_sign_;
        cmd.twist.linear.z = (current_z_ < 3.2) ? 0.25 : 0.0;
        cmd.twist.angular.z = 0.45 * avoid_steer_sign_;
      } else if (has_avoid_target_) {
        if (PursuitController::flyToward(
            avoid_target_, avoid_target_, current_x_, current_y_, current_z_, current_yaw_,
            params.waypoint_tolerance, params, cmd))
        {
          RCLCPP_INFO(get_logger(), "Reached avoidance waypoint! Resuming mission.");
          last_avoid_time_ = now();
          has_avoided_ = true;
          has_avoid_target_ = false;
          avoid_from_stall_ = false;
          failsafe_monitor_.resetProgress();
          setState(resume_state_);
        }
      } else if (!obstacle_detected_ && !collision_warning_ && !flow_urgent) {
        last_avoid_time_ = now();
        has_avoided_ = true;
        avoid_from_stall_ = false;
        failsafe_monitor_.resetProgress();
        setState(resume_state_);
      }
      break;
    }
    case MissionState::RETURN_HOME: {
      Waypoint carrot = PursuitController::selectLookahead(
        path_fresh ? latest_path_.get() : nullptr,
        grid_fresh ? latest_grid_.get() : nullptr,
        current_x_, current_y_, home_, params.lookahead_dist);
      carrot.z = TerrainFollower::computeTargetWorldZ(
        carrot.z, current_z_, terrain_ptr, ahead_slope, prev_cmd_vx_, desired_agl, min_agl);
      if (PursuitController::flyToward(
          carrot, home_, current_x_, current_y_, current_z_, current_yaw_,
          params.home_tolerance, params, cmd))
      {
        RCLCPP_INFO(get_logger(), "Reached home (%.1f, %.1f, %.1f). Switching to LAND.",
          home_.x, home_.y, home_.z);
        setState(MissionState::LAND);
      }
      break;
    }
    case MissionState::LAND: {
      const double error_z = 0.0 - current_z_;
      if (has_landing_target_ && (now() - last_landing_target_time_).seconds() < 0.8) {
        cmd.twist.linear.x = std::clamp(0.8 * landing_target_.point.x, -0.6, 0.6);
        cmd.twist.linear.y = std::clamp(0.8 * landing_target_.point.y, -0.6, 0.6);
      }
      const double max_descent = (terrain_ptr && !terrain_ptr->safe_to_land &&
        terrain_ptr->agl_m > 0.6f && !has_landing_target_) ? -0.40 : -params.max_speed;
      cmd.twist.linear.z = std::clamp(params.kp * error_z, max_descent, -0.25);
      if (failsafe_land_) {
        current_z_ += cmd.twist.linear.z * 0.05;
      }
      if (fcu_land_detected_ || current_z_ < 0.12) {
        failsafe_land_ = false;
        RCLCPP_INFO(get_logger(), "Landed! Mission Complete.");
        geometry_msgs::msg::TwistStamped stop;
        stop.header = cmd.header;
        cmd_pub_->publish(stop);
        timer_->cancel();
        return;
      }
      break;
    }
  }

  if (state_ == MissionState::FLY_TO_WAYPOINT || state_ == MissionState::RETURN_HOME ||
    state_ == MissionState::AVOID_OBSTACLE)
  {
    SafetyBubble::apply(
      cmd, grid_fresh ? latest_grid_.get() : nullptr,
      scan_fresh ? latest_scan_.get() : nullptr,
      latest_flow_, flow_fresh, current_x_, current_y_, current_yaw_,
      readSafetyConfig(params.max_speed));
    TerrainFollower::enforceFloorGuard(cmd, terrain_ptr, floor_ttc, min_agl, params.max_speed);
  }

  const double max_dv = std::max(params.max_accel, params.max_speed * 2.5) * 0.05;
  cmd.twist.linear.x = PursuitController::slewStep(cmd.twist.linear.x, max_dv, prev_cmd_vx_);
  cmd.twist.linear.y = PursuitController::slewStep(cmd.twist.linear.y, max_dv, prev_cmd_vy_);
  cmd.twist.linear.z = PursuitController::slewStep(cmd.twist.linear.z, max_dv, prev_cmd_vz_);
  prev_cmd_wz_ = cmd.twist.angular.z;
  cmd_pub_->publish(cmd);
  diag_->tick();
}

}  // namespace isdc_autonomy

RCLCPP_COMPONENTS_REGISTER_NODE(isdc_autonomy::MissionControllerNode)
