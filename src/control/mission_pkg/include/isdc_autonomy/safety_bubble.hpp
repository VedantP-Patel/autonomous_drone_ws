// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#ifndef ISDC_AUTONOMY__SAFETY_BUBBLE_HPP_
#define ISDC_AUTONOMY__SAFETY_BUBBLE_HPP_

#include "drone_interfaces/msg/flow_status.hpp"
#include "drone_interfaces/msg/mono_scan.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"

namespace isdc_autonomy
{

struct SafetyBubbleConfig
{
  double safety_bubble_cost = 40.0;
  double safety_repulsion_gain = 1.00;
  double min_scan_brake_dist = 0.85;
  double min_scan_slow_dist = 1.65;
  double max_speed = 1.5;
};

/// Pure-C++ 2D ESDF gradient repulsion + forward monocular scan braking shield.
class SafetyBubble
{
public:
  static void computeEsdfRepulsion(
    const nav_msgs::msg::OccupancyGrid * grid,
    double cx,
    double cy,
    const SafetyBubbleConfig & cfg,
    double & rep_wx,
    double & rep_wy,
    int & max_cost);

  static double minScanFront(
    const drone_interfaces::msg::MonoScan * scan,
    double half_angle_rad,
    double & open_side_sign);

  static void apply(
    geometry_msgs::msg::TwistStamped & cmd,
    const nav_msgs::msg::OccupancyGrid * grid,
    const drone_interfaces::msg::MonoScan * scan,
    const drone_interfaces::msg::FlowStatus & flow,
    bool flow_fresh,
    double cx,
    double cy,
    double cyaw,
    const SafetyBubbleConfig & cfg);
};

}  // namespace isdc_autonomy

#endif  // ISDC_AUTONOMY__SAFETY_BUBBLE_HPP_
