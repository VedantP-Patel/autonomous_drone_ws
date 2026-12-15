// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <cmath>

#include "drone_common/grid_utils.hpp"
#include "planning_pkg/esdf_astar_planner.hpp"
#include "planning_pkg/lazy_theta_star_planner.hpp"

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

TEST(PlannerCoreTest, LazyThetaStarSmoothsAnyAngleAndClimbsOverLowBarrier)
{
  nav_msgs::msg::OccupancyGrid grid;
  grid.info.resolution = 0.5f;
  grid.info.width = 24;
  grid.info.height = 24;
  grid.info.origin.position.x = -6.0;
  grid.info.origin.position.y = -6.0;
  grid.data.assign(576, 0);

  drone_interfaces::msg::HeightMapGrid hm;
  hm.info = grid.info;
  hm.terrain_z.assign(576, 0.0f);
  hm.obstacle_top_z.assign(576, 0.0f);

  // Edge-to-edge low 2.0m barrier across x = 0.0 -> forces vertical climb over top
  for (int gy = 0; gy < 24; ++gy) {
    for (int gx = 11; gx <= 12; ++gx) {
      const size_t idx = static_cast<size_t>(gy) * 24 + static_cast<size_t>(gx);
      grid.data[idx] = 100;
      hm.obstacle_top_z[idx] = 2.0f;
    }
  }

  planning_pkg::LazyThetaStarPlanner planner;
  planning_pkg::PlannerConfig cfg;
  cfg.lethal_cost_threshold = 95;
  cfg.los_cost_threshold = 35;
  cfg.max_climb_agl = 6.0;
  cfg.vertical_clearance = 1.25;
  planner.configure(cfg);

  geometry_msgs::msg::Point start, goal;
  start.x = -4.0; start.y = 0.0; start.z = 2.5;
  goal.x = 4.0; goal.y = 0.0; goal.z = 2.5;

  std::vector<geometry_msgs::msg::Point> path;
  ASSERT_TRUE(planner.makePlanWithHeight(grid, &hm, start, goal, path));
  ASSERT_GE(path.size(), 3u);

  double max_z = 0.0;
  for (const auto & pt : path) {
    max_z = std::max(max_z, pt.z);
  }
  // Must climb safely above 2.0m barrier + vertical_clearance (>= 3.2m)
  EXPECT_GE(max_z, 3.2);
}

TEST(PlannerCoreTest, LazyThetaStarBypassesTallWallHorizontally)
{
  nav_msgs::msg::OccupancyGrid grid;
  grid.info.resolution = 0.5f;
  grid.info.width = 24;
  grid.info.height = 24;
  grid.info.origin.position.x = -6.0;
  grid.info.origin.position.y = -6.0;
  grid.data.assign(576, 0);

  drone_interfaces::msg::HeightMapGrid hm;
  hm.info = grid.info;
  hm.terrain_z.assign(576, 0.0f);
  hm.obstacle_top_z.assign(576, 0.0f);

  // Tall 10.0m building (> max_climb_agl=6.0m) -> must bypass laterally around
  for (int gy = 4; gy <= 19; ++gy) {
    for (int gx = 11; gx <= 12; ++gx) {
      const size_t idx = static_cast<size_t>(gy) * 24 + static_cast<size_t>(gx);
      grid.data[idx] = 100;
      hm.obstacle_top_z[idx] = 10.0f;
    }
  }

  planning_pkg::LazyThetaStarPlanner planner;
  planning_pkg::PlannerConfig cfg;
  planner.configure(cfg);

  geometry_msgs::msg::Point start, goal;
  start.x = -4.0; start.y = 0.0; start.z = 2.5;
  goal.x = 4.0; goal.y = 0.0; goal.z = 2.5;

  std::vector<geometry_msgs::msg::Point> path;
  ASSERT_TRUE(planner.makePlanWithHeight(grid, &hm, start, goal, path));
  for (const auto & pt : path) {
    EXPECT_LT(drone_common::sampleGridCost(grid, pt.x, pt.y, 0), 95);
    EXPECT_NEAR(pt.z, 2.5, 0.2);
  }
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
