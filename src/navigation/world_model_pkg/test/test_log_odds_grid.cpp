// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include "drone_common/grid_utils.hpp"
#include "world_model_pkg/log_odds_grid.hpp"

TEST(WorldModelGridTest, RaycastAccumulatesHitsClearsFreeAndInflatesEsdf)
{
  world_model_pkg::LogOddsGrid grid(40);
  world_model_pkg::GridConfig cfg;
  cfg.grid_size = 40;
  cfg.resolution = 0.25;
  cfg.world_fixed = true;
  cfg.robot_radius = 0.50;
  cfg.inflation_radius = 1.25;
  cfg.log_odds_hit = 0.50f;
  cfg.log_odds_thresh = 0.80f;

  drone_interfaces::msg::MonoScan scan;
  scan.angle_min = -0.05f;
  scan.angle_increment = 0.1f;
  scan.range_max = 8.0f;
  scan.ranges = {3.125f};
  scan.valid = {true};
  scan.obstacle_tops_z = {2.1f};

  // Integrate two consistent hits at (3.125, 0.0) along +X (passes threshold 0.80 -> occupied)
  grid.integrateScan(scan, cfg, 0.0, 0.0, 0.0, 0.0, 0.0, true);
  grid.integrateScan(scan, cfg, 0.0, 0.0, 0.0, 0.0, 0.0, true);

  drone_interfaces::msg::TerrainStatus terrain;
  terrain.agl_m = 2.0f;
  terrain.terrain_z_m = 1.2f;
  terrain.under_belly_clearance_m = 2.0f;
  grid.integrateDownwardTerrain(terrain, cfg, 0.0, 0.0, 0.0, 3.2, true);

  nav_msgs::msg::OccupancyGrid occ;
  visualization_msgs::msg::Marker mk;
  drone_interfaces::msg::HeightMapGrid hm;
  builtin_interfaces::msg::Time stamp;
  grid.buildGridAndMarkers(cfg, 0.0, 0.0, true, nullptr, stamp, occ, mk, &hm);

  // Corridor near origin is free; hit cell at 3.125m is occupied (100); 0.5m ahead is inflated
  EXPECT_EQ(drone_common::sampleGridCost(occ, 0.5, 0.0, 0), 0);
  EXPECT_EQ(drone_common::sampleGridCost(occ, 3.125, 0.125, 0), 100);
  EXPECT_GT(drone_common::sampleGridCost(occ, 2.5, 0.0, 0), 50);
  EXPECT_NEAR(drone_common::sampleFloatGrid(hm.info, hm.obstacle_top_z, 3.125, 0.125, 0.0f), 2.1f, 0.15f);
  EXPECT_GT(drone_common::sampleFloatGrid(hm.info, hm.terrain_z, 0.0, 0.0, 0.0f), 0.3f);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
