// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include "tracking_pkg/track_manager.hpp"

TEST(TrackerCoreTest, MaintainsTrackIdEstimatesVelocityAndPrunesStale)
{
  tracking_pkg::TrackManager mgr;

  drone_interfaces::msg::Detections f1;
  drone_interfaces::msg::Detection d1;
  d1.label = "person";
  d1.confidence = 0.9f;
  d1.x = 100; d1.y = 150; d1.width = 40; d1.height = 80;
  d1.center_x = 120.0f; d1.center_y = 190.0f;
  f1.detections.push_back(d1);

  const auto out1 = mgr.update(f1, 1.0);
  ASSERT_EQ(out1.objects.size(), 1u);
  const int id1 = out1.objects[0].track_id;

  // Frame 2 shifted +20 px right after 0.2s -> keeps same track_id and non-zero +vx
  drone_interfaces::msg::Detections f2;
  d1.x = 120; d1.center_x = 140.0f;
  f2.detections.push_back(d1);
  const auto out2 = mgr.update(f2, 1.2);
  ASSERT_EQ(out2.objects.size(), 1u);
  EXPECT_EQ(out2.objects[0].track_id, id1);
  EXPECT_GT(out2.objects[0].velocity_x, 0.0f);

  // Frame 3 after max_track_age expires -> stale pruned, new ID assigned
  drone_interfaces::msg::Detections f3;
  f3.detections.push_back(d1);
  const auto out3 = mgr.update(f3, 4.0, 90.0, 1.5);
  ASSERT_EQ(out3.objects.size(), 1u);
  EXPECT_NE(out3.objects[0].track_id, id1);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
