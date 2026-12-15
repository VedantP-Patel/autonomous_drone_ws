// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#ifndef PLANNING_PKG__PLANNER_INTERFACE_HPP_
#define PLANNING_PKG__PLANNER_INTERFACE_HPP_

#include <string>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"

namespace planning_pkg
{

/// Tunable cost & smoothing thresholds for IGlobalPlanner plugins.
struct PlannerConfig
{
  int lethal_cost_threshold = 95;
  int los_cost_threshold = 58;
  double esdf_weight = 0.18;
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

  virtual std::string name() const = 0;
};

}  // namespace planning_pkg

#endif  // PLANNING_PKG__PLANNER_INTERFACE_HPP_
