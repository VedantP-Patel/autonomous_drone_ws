// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#ifndef PLANNING_PKG__PATH_SMOOTHER_HPP_
#define PLANNING_PKG__PATH_SMOOTHER_HPP_

#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"

namespace planning_pkg
{

/// Pure-C++ line-of-sight string pulling, path scoring, and collision-safe cubic B-spline smoother.
class PathSmoother
{
public:
  static bool lineOfSightFree(
    const nav_msgs::msg::OccupancyGrid & grid,
    const geometry_msgs::msg::Point & a,
    const geometry_msgs::msg::Point & b,
    int max_allowed_cost);

  static double pathScore(
    const nav_msgs::msg::OccupancyGrid & grid,
    const std::vector<geometry_msgs::msg::Point> & pts);

  static std::vector<geometry_msgs::msg::Point> smoothBspline(
    const nav_msgs::msg::OccupancyGrid & grid,
    const std::vector<geometry_msgs::msg::Point> & poly,
    int lethal);

  static std::vector<geometry_msgs::msg::Point> shortcutAndSmooth(
    const nav_msgs::msg::OccupancyGrid & grid,
    std::vector<geometry_msgs::msg::Point> raw,
    int lethal,
    int los_thresh,
    const geometry_msgs::msg::Point & goal_world,
    const geometry_msgs::msg::Point & clamped_goal,
    bool goal_snapped);
};

}  // namespace planning_pkg

#endif  // PLANNING_PKG__PATH_SMOOTHER_HPP_
