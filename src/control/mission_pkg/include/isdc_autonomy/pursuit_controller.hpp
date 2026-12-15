// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#ifndef ISDC_AUTONOMY__PURSUIT_CONTROLLER_HPP_
#define ISDC_AUTONOMY__PURSUIT_CONTROLLER_HPP_

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "isdc_autonomy/mission_types.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"

namespace isdc_autonomy
{

/// Pure-C++ pure-pursuit carrot selector, yaw-gated FLU controller, and S-curve slew limiter.
class PursuitController
{
public:
  static Waypoint selectLookahead(
    const nav_msgs::msg::Path * path,
    const nav_msgs::msg::OccupancyGrid * grid,
    double cx,
    double cy,
    const Waypoint & goal,
    double lookahead_dist);

  static bool flyToward(
    const Waypoint & carrot,
    const Waypoint & final_goal,
    double cx,
    double cy,
    double cz,
    double cyaw,
    double tolerance,
    const ControllerParams & params,
    geometry_msgs::msg::TwistStamped & cmd);

  static double slewStep(double target, double max_dv, double & prev);
};

}  // namespace isdc_autonomy

#endif  // ISDC_AUTONOMY__PURSUIT_CONTROLLER_HPP_
