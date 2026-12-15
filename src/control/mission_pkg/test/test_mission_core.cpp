// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <cmath>

#include "isdc_autonomy/failsafe_monitor.hpp"
#include "isdc_autonomy/pursuit_controller.hpp"
#include "isdc_autonomy/safety_bubble.hpp"
#include "isdc_autonomy/terrain_follower.hpp"

TEST(MissionCoreTest, WatchdogAndBatteryPriorityHierarchy)
{
  isdc_autonomy::ControllerParams p;
  EXPECT_EQ(isdc_autonomy::FailsafeMonitor::evaluateWatchdog(0.1, p), isdc_autonomy::FailsafeLevel::NONE);
  EXPECT_EQ(isdc_autonomy::FailsafeMonitor::evaluateWatchdog(0.7, p), isdc_autonomy::FailsafeLevel::FREEZE);
  EXPECT_EQ(isdc_autonomy::FailsafeMonitor::evaluateWatchdog(1.5, p), isdc_autonomy::FailsafeLevel::HOVER);
  EXPECT_EQ(isdc_autonomy::FailsafeMonitor::evaluateWatchdog(3.5, p), isdc_autonomy::FailsafeLevel::EMERGENCY_LAND);

  const auto rtl = isdc_autonomy::FailsafeMonitor::evaluateBattery(
    true, 25.0, isdc_autonomy::MissionState::FLY_TO_WAYPOINT);
  ASSERT_TRUE(rtl.has_value());
  EXPECT_EQ(*rtl, isdc_autonomy::MissionState::RETURN_HOME);

  const auto land = isdc_autonomy::FailsafeMonitor::evaluateBattery(
    true, 10.0, isdc_autonomy::MissionState::AVOID_OBSTACLE);
  ASSERT_TRUE(land.has_value());
  EXPECT_EQ(*land, isdc_autonomy::MissionState::LAND);
}

TEST(MissionCoreTest, SafetyBubbleRepelsAndScanBrakes)
{
  nav_msgs::msg::OccupancyGrid grid;
  grid.info.resolution = 0.5f;
  grid.info.width = 10;
  grid.info.height = 10;
  grid.info.origin.position.x = -2.5;
  grid.info.origin.position.y = -2.5;
  grid.data.assign(100, 0);
  // High cost right ahead at (+0.5, 0.0)
  grid.data[5 * 10 + 6] = 95;
  grid.data[5 * 10 + 5] = 80;

  drone_interfaces::msg::MonoScan scan;
  scan.angle_min = -0.5f;
  scan.angle_increment = 0.1f;
  scan.range_max = 8.0f;
  scan.ranges.assign(10, 0.5f);  // Obstacle 0.5m ahead (< 0.75m brake threshold)
  scan.valid.assign(10, true);

  geometry_msgs::msg::TwistStamped cmd;
  cmd.twist.linear.x = 1.2;
  drone_interfaces::msg::FlowStatus flow;
  isdc_autonomy::SafetyBubbleConfig cfg;
  isdc_autonomy::SafetyBubble::apply(cmd, &grid, &scan, flow, false, 0.0, 0.0, 0.0, cfg);
  EXPECT_LE(cmd.twist.linear.x, 0.0);
}

TEST(MissionCoreTest, PursuitControllerYawGateAndConvergence)
{
  isdc_autonomy::ControllerParams params;
  isdc_autonomy::Waypoint goal{5.0, 0.0, 2.0};
  geometry_msgs::msg::TwistStamped cmd;

  // Facing +90 deg away from goal -> forward speed clamped near 0.14 while rotating
  EXPECT_FALSE(
    isdc_autonomy::PursuitController::flyToward(goal, goal, 0.0, 0.0, 2.0, 1.57, 0.35, params, cmd));
  EXPECT_LT(std::hypot(cmd.twist.linear.x, cmd.twist.linear.y), 0.2);

  // Within tolerance at goal -> returns reached=true
  EXPECT_TRUE(
    isdc_autonomy::PursuitController::flyToward(goal, goal, 4.9, 0.0, 2.0, 0.0, 0.35, params, cmd));
}

TEST(MissionCoreTest, TerrainFollowerHoldsRoofAndGuardsMinAgl)
{
  drone_interfaces::msg::TerrainStatus terrain;
  terrain.agl_m = 2.6f;
  terrain.terrain_z_m = 1.5f;
  terrain.under_belly_clearance_m = 0.8f;  // Rooftop directly beneath drone belly
  terrain.confidence = 0.8f;

  // Target world Z must reflect raised hill (1.5 + 2.5 = 4.0) and belly roof safety
  const double z_cmd = isdc_autonomy::TerrainFollower::computeTargetWorldZ(
    2.5, 4.0, &terrain, 0.20, 1.5, 2.5, 1.0);
  EXPECT_GE(z_cmd, 4.0);

  // Enforces floor guard
  // Wait: keep existing TerrainFollower test intact, also verify clamped long-range lookahead
  nav_msgs::msg::Path clamped_path;
  geometry_msgs::msg::PoseStamped ps0, ps1, ps2;
  ps0.pose.position.x = -32.0; ps0.pose.position.y = -30.0; ps0.pose.position.z = 2.5;
  ps1.pose.position.x = -16.0; ps1.pose.position.y = -14.0; ps1.pose.position.z = 2.5;
  ps2.pose.position.x = -20.0; ps2.pose.position.y = 8.0; ps2.pose.position.z = 2.5;
  clamped_path.poses = {ps0, ps1, ps2};
  const isdc_autonomy::Waypoint long_goal{-33.0, 32.0, 2.5};
  const auto carrot = isdc_autonomy::PursuitController::selectLookahead(
    &clamped_path, nullptr, -32.0, -30.0, long_goal, 1.85);
  EXPECT_NEAR(carrot.x, -16.0, 1e-6);
  EXPECT_NEAR(carrot.y, -14.0, 1e-6);

  // Enforce climb if AGL dips below min_agl
  terrain.agl_m = 0.55f;
  geometry_msgs::msg::TwistStamped cmd;
  cmd.twist.linear.x = 1.5;
  cmd.twist.linear.z = -0.3;
  isdc_autonomy::TerrainFollower::enforceFloorGuard(cmd, &terrain, 0.8, 1.0, 2.5);
  EXPECT_GT(cmd.twist.linear.z, 0.25);
  EXPECT_LT(cmd.twist.linear.x, 1.5);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
