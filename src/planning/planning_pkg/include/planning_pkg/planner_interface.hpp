// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#ifndef PLANNING_PKG__PLANNER_INTERFACE_HPP_
#define PLANNING_PKG__PLANNER_INTERFACE_HPP_

#include <string>
#include <vector>

#include "drone_interfaces/msg/height_map_grid.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"

namespace planning_pkg
{

/// Tunable cost, climb & smoothing thresholds for IGlobalPlanner plugins.
struct PlannerConfig
{
  int lethal_cost_threshold = 95;
  int los_cost_threshold = 35;
  double esdf_weight = 0.28;
  double esdf_quad_weight = 36.0;
  double climb_weight = 4.5;
  double max_climb_agl = 6.0;
  double desired_agl = 2.5;
  double min_agl = 1.1;
  double vertical_clearance = 1.25;
};

/// Abstract plugin interface for global corridor planners (pluginlib).
class IGlobalPlanner
{
public:
  virtual ~IGlobalPlanner() = default;

  virtual void configure(const PlannerConfig & config) = 0;

  virtual bool makePlan(
    const nav_msgs::msg::OccupancyGrid & grid,
    const geometry_msgs::msg::Point & start,
    const geometry_msgs::msg::Point & goal,
    std::vector<geometry_msgs::msg::Point> & out_path) = 0;

  /// Optional 2.5D planning overload using synchronized terrain & obstacle top elevations.
  virtual bool makePlanWithHeight(
    const nav_msgs::msg::OccupancyGrid & grid,
    const drone_interfaces::msg::HeightMapGrid * /*height_map*/,
    const geometry_msgs::msg::Point & start,
    const geometry_msgs::msg::Point & goal,
    std::vector<geometry_msgs::msg::Point> & out_path)
  {
    return makePlan(grid, start, goal, out_path);
  }

  virtual std::string name() const = 0;
};

}  // namespace planning_pkg

#endif  // PLANNING_PKG__PLANNER_INTERFACE_HPP_
