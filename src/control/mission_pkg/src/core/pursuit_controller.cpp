// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#include "isdc_autonomy/pursuit_controller.hpp"

#include <algorithm>
#include <cmath>

#include <Eigen/Geometry>

#include "angles/angles.h"
#include "drone_common/grid_utils.hpp"

namespace isdc_autonomy
{

Waypoint PursuitController::selectLookahead(
  const nav_msgs::msg::Path * path,
  const nav_msgs::msg::OccupancyGrid * grid,
  double cx,
  double cy,
  const Waypoint & goal,
  double lookahead_dist)
{
  if (path == nullptr || path->poses.empty()) {
    return goal;
  }
  const auto & poses = path->poses;
  const auto & last_p = poses.back().pose.position;
  if (std::hypot(last_p.x - goal.x, last_p.y - goal.y) > 3.2) {
    return goal;
  }

  const int local_cost = (grid != nullptr) ?
    static_cast<int>(drone_common::sampleGridCost(*grid, cx, cy, -1)) : -1;
  const double active_lookahead = (local_cost >= 40) ?
    std::min(lookahead_dist, 0.85) : lookahead_dist;

  size_t closest_idx = 0;
  double best_d = std::hypot(poses[0].pose.position.x - cx, poses[0].pose.position.y - cy);
  for (size_t i = 1; i < poses.size(); ++i) {
    const double d = std::hypot(poses[i].pose.position.x - cx, poses[i].pose.position.y - cy);
    if (d < best_d) {
      best_d = d;
      closest_idx = i;
    }
  }

  for (size_t i = closest_idx + 1; i < poses.size(); ++i) {
    const double d = std::hypot(poses[i].pose.position.x - cx, poses[i].pose.position.y - cy);
    if (d >= active_lookahead) {
      return {poses[i].pose.position.x, poses[i].pose.position.y, goal.z};
    }
  }
  return {last_p.x, last_p.y, goal.z};
}

bool PursuitController::flyToward(
  const Waypoint & carrot,
  const Waypoint & final_goal,
  double cx,
  double cy,
  double cz,
  double cyaw,
  double tolerance,
  const ControllerParams & params,
  geometry_msgs::msg::TwistStamped & cmd)
{
  const double cx_err = carrot.x - cx;
  const double cy_err = carrot.y - cy;
  const double cz_err = final_goal.z - cz;
  const double carrot_dist = std::hypot(cx_err, cy_err);

  cmd.twist.linear.z = std::clamp(params.kp * cz_err, -params.max_speed, params.max_speed);

  const Eigen::Vector2d body_err =
    Eigen::Rotation2Dd(-cyaw) * Eigen::Vector2d(cx_err, cy_err);
  const double body_ex = body_err.x();
  const double body_ey = body_err.y();

  if (carrot_dist > 0.3) {
    const double target_yaw = std::atan2(cy_err, cx_err);
    const double yaw_error = angles::shortest_angular_distance(cyaw, target_yaw);
    cmd.twist.angular.z = std::clamp(
      params.kp_yaw * yaw_error, -params.max_yaw_rate, params.max_yaw_rate);

    const double abs_yaw = std::abs(yaw_error);
    double vx = params.kp * body_ex;
    double vy = params.kp * body_ey;
    if (abs_yaw > 0.42) {
      const double h_norm = std::hypot(vx, vy);
      constexpr double kCap = 0.14;
      if (h_norm > kCap && h_norm > 1e-4) {
        vx *= (kCap / h_norm);
        vy *= (kCap / h_norm);
      }
    } else {
      const double align_scale = std::clamp(std::cos(yaw_error * 1.15), 0.30, 1.0);
      vx *= align_scale;
      vy *= align_scale;
      const double h_norm = std::hypot(vx, vy);
      if (h_norm > params.max_speed) {
        vx *= (params.max_speed / h_norm);
        vy *= (params.max_speed / h_norm);
      }
    }
    cmd.twist.linear.x = vx;
    cmd.twist.linear.y = vy;
  } else {
    cmd.twist.angular.z = 0.0;
    cmd.twist.linear.x = std::clamp(params.kp * body_ex, -params.max_speed, params.max_speed);
    cmd.twist.linear.y = std::clamp(params.kp * body_ey, -params.max_speed, params.max_speed);
  }

  return std::hypot(final_goal.x - cx, final_goal.y - cy) < tolerance &&
         std::abs(final_goal.z - cz) < tolerance;
}

double PursuitController::slewStep(double target, double max_dv, double & prev)
{
  const double delta = std::clamp(target - prev, -max_dv, max_dv);
  prev += delta;
  return prev;
}

}  // namespace isdc_autonomy
