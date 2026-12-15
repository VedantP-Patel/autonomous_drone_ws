// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <cmath>

#include "isdc_autonomy/failsafe_monitor.hpp"
#include "isdc_autonomy/pursuit_controller.hpp"
#include "isdc_autonomy/safety_bubble.hpp"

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

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
