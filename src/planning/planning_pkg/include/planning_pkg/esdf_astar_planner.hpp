// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#ifndef PLANNING_PKG__ESDF_ASTAR_PLANNER_HPP_
#define PLANNING_PKG__ESDF_ASTAR_PLANNER_HPP_

#include <string>
#include <vector>

#include "planning_pkg/planner_interface.hpp"
#include "planning_pkg/search_arena.hpp"

namespace planning_pkg
{

/// 8-connected quadratic-ESDF 2.5D A* + elastic B-spline planner plugin.
class EsdfAStarPlanner : public IGlobalPlanner
{
public:
  void configure(const PlannerConfig & config) override;

  bool makePlan(
    const nav_msgs::msg::OccupancyGrid & grid,
    const geometry_msgs::msg::Point & start,
    const geometry_msgs::msg::Point & goal,
    std::vector<geometry_msgs::msg::Point> & out_path) override;

  bool makePlanWithHeight(
    const nav_msgs::msg::OccupancyGrid & grid,
    const drone_interfaces::msg::HeightMapGrid * height_map,
    const geometry_msgs::msg::Point & start,
    const geometry_msgs::msg::Point & goal,
    std::vector<geometry_msgs::msg::Point> & out_path) override;

  std::string name() const override {return "EsdfAStarPlanner";}

private:
  PlannerConfig config_;
  PlannerSearchArena arena_;
};

}  // namespace planning_pkg

#endif  // PLANNING_PKG__ESDF_ASTAR_PLANNER_HPP_
