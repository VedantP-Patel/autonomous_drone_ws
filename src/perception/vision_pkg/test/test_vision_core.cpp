// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include "opencv2/imgproc.hpp"
#include "rclcpp/logging.hpp"

#include "vision_pkg/floor_seam_detector.hpp"
#include "vision_pkg/gazebo_color_detector.hpp"
#include "vision_pkg/mono_scan_builder.hpp"
#include "vision_pkg/optical_flow_estimators.hpp"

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
    bgr, dets, scan_cfg, cam, false, 0.0, 2.0, 2.0, 0.0, true, 240, nullptr, stamp);

  EXPECT_EQ(scan.ranges.size(), 24u);
  EXPECT_EQ(scan.obstacle_tops_z.size(), 24u);
  bool saw_close_ray = false;
  for (float r : scan.ranges) {
    if (r < 7.8f) {
      saw_close_ray = true;
    }
  }
  EXPECT_TRUE(saw_close_ray);
}

TEST(VisionCoreTest, OpticalFlowAglAndSlopeEstimation)
{
  vision_pkg::OpticalFlowAglEstimator agl_est;
  // Flying forward 2.0 m/s over a 2.5m-AGL surface with fy=277px, dt=0.05s -> flow = 277*2*0.05/2.5 = 11.08px
  // Add gentle uphill pitch (front closer -> faster flow in upper rows)
  std::vector<vision_pkg::FlowSample> samples;
  for (int i = 0; i < 8; ++i) {
    const double x = 80.0 + (i % 4) * 50.0;
    const double y = (i < 4) ? 60.0 : 180.0;
    const double dv = (y < 120.0) ? 13.5 : 9.2;  // front closer -> uphill ahead
    samples.push_back({x, y, 0.0, dv});
  }
  vision_pkg::DownwardAglOutput agl_out;
  for (int step = 0; step < 6; ++step) {
    agl_out = agl_est.update(
      samples, 2.0, 0.0, 3.0, 0.05, 277.0, 277.0, 320.0, 240.0, false, 0.0, false, 0.0);
  }
  EXPECT_GT(agl_out.agl_m, 1.8);
  EXPECT_LT(agl_out.agl_m, 3.2);
  EXPECT_GT(agl_out.slope_pitch_rad, 0.15);

  const auto slope_out = vision_pkg::FrontFlowSlopeAnalyzer::analyze(
    {0.8, 0.9, 0.85, 0.88}, {0.4, 0.4, 0.4, 0.4}, true, true);
  EXPECT_GT(slope_out.ahead_pitch_rad, 0.1);
  EXPECT_TRUE(slope_out.rising_ground_ahead);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
