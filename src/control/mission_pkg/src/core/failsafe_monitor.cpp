// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#include "isdc_autonomy/failsafe_monitor.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include <Eigen/Geometry>

#include "drone_common/grid_utils.hpp"

namespace isdc_autonomy
{

FailsafeLevel FailsafeMonitor::evaluateWatchdog(
  double odom_age_sec,
  const ControllerParams & params)
{
  if (odom_age_sec < params.freeze_timeout) {
    return FailsafeLevel::NONE;
  }
  if (odom_age_sec < params.hover_timeout) {
    return FailsafeLevel::FREEZE;
  }
  if (odom_age_sec < params.emergency_timeout) {
    return FailsafeLevel::HOVER;
  }
  return FailsafeLevel::EMERGENCY_LAND;
}

std::optional<MissionState> FailsafeMonitor::evaluateBattery(
  bool received_battery,
  double battery_percent,
  MissionState current_state)
{
  if (!received_battery || current_state == MissionState::LAND) {
    return std::nullopt;
  }
  if (battery_percent < 15.0) {
    return MissionState::LAND;
  }
  if (battery_percent < 30.0 && current_state != MissionState::RETURN_HOME) {
    return MissionState::RETURN_HOME;
  }
  return std::nullopt;
}

bool FailsafeMonitor::checkStall(double now_sec, double cx, double cy, double prev_cmd_wz)
{
  const double stall_limit = (std::abs(prev_cmd_wz) > 0.45) ? 3.2 : 1.4;
  if (!has_progress_anchor_) {
    progress_x_ = cx;
    progress_y_ = cy;
    last_progress_sec_ = now_sec;
    has_progress_anchor_ = true;
    return false;
  }
  if (std::hypot(cx - progress_x_, cy - progress_y_) > 0.22) {
    progress_x_ = cx;
    progress_y_ = cy;
    last_progress_sec_ = now_sec;
    return false;
  }
  return (now_sec - last_progress_sec_) > stall_limit;
}

void FailsafeMonitor::resetProgress()
{
  has_progress_anchor_ = false;
}

Waypoint FailsafeMonitor::chooseAvoidTarget(
  const nav_msgs::msg::OccupancyGrid * grid,
  double cx,
  double cy,
  double cz,
  double cyaw,
  bool avoid_from_stall,
  double avoid_steer_sign,
  const geometry_msgs::msg::Point & avoidance_offset)
{
  double ox = avoid_from_stall ? -0.9 : avoidance_offset.x;
  double oy = avoidance_offset.y;
  if (oy == 0.0 && avoidance_offset.z == 0.0) {
    oy = 1.2 * avoid_steer_sign;
  }
  const double h_step = std::hypot(ox, oy);
  if (h_step > 1.5) {
    const double scale = 1.5 / h_step;
    ox *= scale;
    oy *= scale;
  }

  const Eigen::Rotation2Dd body_to_world(cyaw);
  const std::pair<double, double> cands[4] = {
    {ox, oy},
    {0.0, 1.35 * avoid_steer_sign},
    {0.0, -1.35 * avoid_steer_sign},
    {-0.95, 0.45 * avoid_steer_sign}
  };
  const Eigen::Vector2d init_w = body_to_world * Eigen::Vector2d(ox, oy);
  double best_wx = cx + init_w.x();
  double best_wy = cy + init_w.y();
  int best_c = 101;
  for (const auto & cand : cands) {
    const Eigen::Vector2d w_off = body_to_world * Eigen::Vector2d(cand.first, cand.second);
    const double wx = cx + w_off.x();
    const double wy = cy + w_off.y();
    const int c = (grid != nullptr) ?
      static_cast<int>(drone_common::sampleGridCost(*grid, wx, wy, -1)) : -1;
    if (c < 0) {
      best_wx = wx;
      best_wy = wy;
      break;
    }
    if (c < best_c) {
      best_c = c;
      best_wx = wx;
      best_wy = wy;
    }
  }
  return {best_wx, best_wy, std::clamp(cz + avoidance_offset.z, 1.5, 3.2)};
}

}  // namespace isdc_autonomy
