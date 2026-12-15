// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include "opencv2/imgproc.hpp"
#include "rclcpp/logging.hpp"

#include "vision_pkg/floor_seam_detector.hpp"
#include "vision_pkg/gazebo_color_detector.hpp"
#include "vision_pkg/mono_scan_builder.hpp"

TEST(VisionCoreTest, GazeboColorAndCadWallDetectionExcludesSky)
{
  cv::Mat bgr(480, 640, CV_8UC3, cv::Scalar(160, 160, 160));  // Floor baseline
  // Draw bright overcast sky at top (S=0, V=240 -> excluded)
  cv::rectangle(bgr, cv::Rect(0, 0, 640, 210), cv::Scalar(240, 240, 240), cv::FILLED);
  // Draw shaded gray CAD wall column spanning horizon y=240..400
  cv::rectangle(bgr, cv::Rect(260, 160, 110, 230), cv::Scalar(80, 86, 80), cv::FILLED);

  vision_pkg::GazeboColorDetector detector;
  vision_pkg::DetectorConfig cfg;
  detector.configure(cfg, rclcpp::get_logger("test_vision"));

  vision_pkg::DetectorContext ctx;
  ctx.horizon_y = 240;
  ctx.min_contour_area = 400.0;
  ctx.detect_walls = true;

  drone_interfaces::msg::Detections dets;
  builtin_interfaces::msg::Time stamp;
  detector.detect(bgr, ctx, stamp, dets);

  ASSERT_FALSE(dets.detections.empty());
  EXPECT_EQ(dets.detections.front().label, "wall");
  EXPECT_GE(dets.detections.front().y, 150);
}

TEST(VisionCoreTest, FloorSeamDetectorFindsDarkObstacleAndBuildsMonoScan)
{
  // Uniform bright floor + sky top + textured dark corridor wall crossing horizon
  cv::Mat bgr(480, 640, CV_8UC3, cv::Scalar(175, 175, 175));
  cv::rectangle(bgr, cv::Rect(0, 0, 640, 220), cv::Scalar(245, 245, 245), cv::FILLED);
  // Draw a closer dark corridor wall spanning y=120..420 (~6.2m ground contact inside 8m max_scan_range)
  cv::rectangle(bgr, cv::Rect(220, 120, 160, 300), cv::Scalar(45, 45, 50), cv::FILLED);

  vision_pkg::FloorSeamDetector detector;
  vision_pkg::DetectorConfig cfg;
  detector.configure(cfg, rclcpp::get_logger("test_floor_seam"));

  vision_pkg::DetectorContext ctx;
  ctx.horizon_y = 240;
  ctx.drone_z = 2.0;
  ctx.has_odom = true;
  ctx.now_sec = 1.0;

  drone_interfaces::msg::Detections dets;
  builtin_interfaces::msg::Time stamp;
  detector.detect(bgr, ctx, stamp, dets);
  ASSERT_FALSE(dets.detections.empty());

  vision_pkg::MonoScanBuilder scan_builder;
  vision_pkg::MonoScanConfig scan_cfg;
  image_geometry::PinholeCameraModel cam;
  const auto scan = scan_builder.buildScan(
    bgr, dets, scan_cfg, cam, false, 0.0, 2.0, true, 240, nullptr, stamp);

  EXPECT_EQ(scan.ranges.size(), 24u);
  bool saw_close_ray = false;
  for (float r : scan.ranges) {
    if (r < 7.8f) {
      saw_close_ray = true;
    }
  }
  EXPECT_TRUE(saw_close_ray);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
