// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#ifndef PLANNING_PKG__PATH_SMOOTHER_HPP_
#define PLANNING_PKG__PATH_SMOOTHER_HPP_

#include <vector>

#include "drone_interfaces/msg/height_map_grid.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "planning_pkg/planner_interface.hpp"

namespace planning_pkg
{

/// Pure-C++ 3D line-of-sight checks, elastic ESDF centerline push, and C2 cubic B-spline smoother.
class PathSmoother
{
public:
  static bool lineOfSightFree(
    const nav_msgs::msg::OccupancyGrid & grid,
    const geometry_msgs::msg::Point & a,
    const geometry_msgs::msg::Point & b,
    int max_allowed_cost);

  static bool lineOfSightFree3D(
    const nav_msgs::msg::OccupancyGrid & grid,
    const drone_interfaces::msg::HeightMapGrid * height_map,
    const geometry_msgs::msg::Point & a,
    const geometry_msgs::msg::Point & b,
    int max_allowed_cost,
    const PlannerConfig & cfg);

  static double pathScore(
    const nav_msgs::msg::OccupancyGrid & grid,
    const std::vector<geometry_msgs::msg::Point> & pts);

  /// EGO-style iterative ESDF gradient push centering interior vertices away from walls.
  static void elasticRelax(
    const nav_msgs::msg::OccupancyGrid & grid,
    const drone_interfaces::msg::HeightMapGrid * height_map,
    std::vector<geometry_msgs::msg::Point> & pts,
    const PlannerConfig & cfg);

  static std::vector<geometry_msgs::msg::Point> smoothBspline(
    const nav_msgs::msg::OccupancyGrid & grid,
    const std::vector<geometry_msgs::msg::Point> & poly,
    int safe_cost,
    const drone_interfaces::msg::HeightMapGrid * height_map = nullptr,
    const PlannerConfig * cfg = nullptr);

  static std::vector<geometry_msgs::msg::Point> shortcutAndSmooth(
    const nav_msgs::msg::OccupancyGrid & grid,
    std::vector<geometry_msgs::msg::Point> raw,
    int lethal,
    int los_thresh,
    const geometry_msgs::msg::Point & goal_world,
    const geometry_msgs::msg::Point & clamped_goal,
    bool goal_snapped,
    const drone_interfaces::msg::HeightMapGrid * height_map = nullptr,
    const PlannerConfig * cfg = nullptr);
};

}  // namespace planning_pkg

#endif  // PLANNING_PKG__PATH_SMOOTHER_HPP_
