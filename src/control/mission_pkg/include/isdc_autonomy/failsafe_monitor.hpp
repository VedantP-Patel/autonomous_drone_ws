// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#ifndef ISDC_AUTONOMY__FAILSAFE_MONITOR_HPP_
#define ISDC_AUTONOMY__FAILSAFE_MONITOR_HPP_

#include <optional>

#include "geometry_msgs/msg/point.hpp"
#include "isdc_autonomy/mission_types.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"

namespace isdc_autonomy
{

/// Pure-C++ watchdog, battery priority check, stall detector, and safe escape-point scorer.
class FailsafeMonitor
{
public:
  static FailsafeLevel evaluateWatchdog(double odom_age_sec, const ControllerParams & params);

  static std::optional<MissionState> evaluateBattery(
    bool received_battery,
    double battery_percent,
    MissionState current_state);

  bool checkStall(double now_sec, double cx, double cy, double prev_cmd_wz);
  void resetProgress();

  static Waypoint chooseAvoidTarget(
    const nav_msgs::msg::OccupancyGrid * grid,
    double cx,
    double cy,
    double cz,
    double cyaw,
    bool avoid_from_stall,
    double avoid_steer_sign,
    const geometry_msgs::msg::Point & avoidance_offset);

private:
  double progress_x_ = 0.0;
  double progress_y_ = 0.0;
  double last_progress_sec_ = 0.0;
  bool has_progress_anchor_ = false;
};

}  // namespace isdc_autonomy

#endif  // ISDC_AUTONOMY__FAILSAFE_MONITOR_HPP_
