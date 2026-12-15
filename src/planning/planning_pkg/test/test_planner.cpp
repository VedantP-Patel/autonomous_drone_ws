// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <cmath>

#include "drone_common/grid_utils.hpp"
#include "planning_pkg/esdf_astar_planner.hpp"

TEST(PlannerCoreTest, EsdfAStarRoutesSafelyAroundLethalWall)
{
  nav_msgs::msg::OccupancyGrid grid;
  grid.info.resolution = 0.5f;
  grid.info.width = 20;
  grid.info.height = 20;
  grid.info.origin.position.x = -5.0;
  grid.info.origin.position.y = -5.0;
  grid.data.assign(400, 0);

  // Place a vertical lethal obstacle wall across x = 0.0, y in [-2.5, +2.0]
  for (int gy = 5; gy <= 14; ++gy) {
    grid.data[static_cast<size_t>(gy) * 20 + 10] = 100;
    grid.data[static_cast<size_t>(gy) * 20 + 9] = 97;
    grid.data[static_cast<size_t>(gy) * 20 + 11] = 97;
  }

  planning_pkg::EsdfAStarPlanner planner;
  planning_pkg::PlannerConfig cfg;
  cfg.lethal_cost_threshold = 95;
  cfg.los_cost_threshold = 58;
  cfg.esdf_weight = 0.18;
  planner.configure(cfg);

  geometry_msgs::msg::Point start, goal;
  start.x = -3.0; start.y = 0.0; start.z = 2.0;
  goal.x = 3.0; goal.y = 0.0; goal.z = 2.0;

  std::vector<geometry_msgs::msg::Point> path;
  ASSERT_TRUE(planner.makePlan(grid, start, goal, path));
  ASSERT_GE(path.size(), 3u);
  EXPECT_NEAR(path.front().x, start.x, 1e-4);
  EXPECT_NEAR(path.back().x, goal.x, 1e-4);

  // Confirm zero path waypoints enter lethal buffer (>= 95)
  for (const auto & pt : path) {
    EXPECT_LT(drone_common::sampleGridCost(grid, pt.x, pt.y, 0), 95);
  }
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
