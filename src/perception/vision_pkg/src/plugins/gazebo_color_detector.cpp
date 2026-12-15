// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#include "vision_pkg/gazebo_color_detector.hpp"

#include <algorithm>
#include <vector>

#include "opencv2/imgproc.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace vision_pkg
{

bool GazeboColorDetector::configure(
  const DetectorConfig & config,
  const rclcpp::Logger & /*logger*/)
{
  config_ = config;
  return true;
}

void GazeboColorDetector::detect(
  const cv::Mat & bgr,
  const DetectorContext & ctx,
  const builtin_interfaces::msg::Time & stamp,
  drone_interfaces::msg::Detections & out)
{
  if (bgr.empty()) {
    return;
  }
  cv::Mat hsv;
  cv::cvtColor(bgr, hsv, cv::COLOR_BGR2HSV);

  detectColorContours(
    hsv, "person", cv::Scalar(16, 110, 90), cv::Scalar(34, 255, 255), ctx, 0.90f, stamp, out);
  detectColorContours(
    hsv, "pillar", cv::Scalar(0, 120, 80), cv::Scalar(10, 255, 255), ctx, 0.85f, stamp, out);
  detectColorContours(
    hsv, "pillar", cv::Scalar(95, 110, 80), cv::Scalar(125, 255, 255), ctx, 0.85f, stamp, out);
  detectColorContours(
    hsv, "pillar", cv::Scalar(40, 90, 70), cv::Scalar(82, 255, 255), ctx, 0.85f, stamp, out);

  if (ctx.detect_walls) {
    detectCadWalls(hsv, ctx.horizon_y, stamp, out);
  }
}

void GazeboColorDetector::detectColorContours(
  const cv::Mat & hsv,
  const std::string & label,
  const cv::Scalar & lower,
  const cv::Scalar & upper,
  const DetectorContext & ctx,
  float conf,
  const builtin_interfaces::msg::Time & stamp,
  drone_interfaces::msg::Detections & out)
{
  cv::Mat mask;
  cv::inRange(hsv, lower, upper, mask);
  cv::erode(mask, mask, cv::Mat(), cv::Point(-1, -1), 1);
  cv::dilate(mask, mask, cv::Mat(), cv::Point(-1, -1), 2);

  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
  for (const auto & contour : contours) {
    if (cv::contourArea(contour) < ctx.min_contour_area) {
      continue;
    }
    const cv::Rect box = cv::boundingRect(contour);
    if (box.width < ctx.min_box_width || box.height < ctx.min_box_height) {
      continue;
    }
    addDetection(out, label, conf, box.x, box.y, box.width, box.height, stamp);
  }
}

void GazeboColorDetector::detectCadWalls(
  const cv::Mat & hsv,
  int horizon_y,
  const builtin_interfaces::msg::Time & stamp,
  drone_interfaces::msg::Detections & out)
{
  // Segment shaded & sunlit Part2.STL walls (S>=2, V<=212 excludes sky; notch sunlit floor).
  cv::Mat mask, sky_mask, floor_notch;
  cv::inRange(hsv, cv::Scalar(0, 2, 24), cv::Scalar(180, 78, 212), mask);
  cv::inRange(hsv, cv::Scalar(0, 0, 214), cv::Scalar(180, 3, 255), sky_mask);
  mask.setTo(0, sky_mask);
  if (horizon_y + 10 < mask.rows) {
    cv::Mat lower = hsv(cv::Rect(0, horizon_y + 10, hsv.cols, hsv.rows - (horizon_y + 10)));
    cv::inRange(lower, cv::Scalar(0, 0, 154), cv::Scalar(180, 36, 174), floor_notch);
    cv::Mat mask_lower = mask(
      cv::Rect(0, horizon_y + 10, mask.cols, mask.rows - (horizon_y + 10)));
    mask_lower.setTo(0, floor_notch);
  }
  cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, cv::Mat(), cv::Point(-1, -1), 2);

  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

  for (const auto & contour : contours) {
    if (cv::contourArea(contour) < 1800.0) {
      continue;
    }
    const cv::Rect box = cv::boundingRect(contour);
    if (box.y >= horizon_y || (box.y + box.height) <= horizon_y + 22 || box.height < 80) {
      continue;
    }

    constexpr int kSliceW = 64;
    for (int sx = box.x; sx < box.x + box.width; sx += kSliceW) {
      const int w = std::min(kSliceW, (box.x + box.width) - sx);
      if (w < 18) {
        continue;
      }
      cv::Mat col_roi = mask(cv::Rect(sx, box.y, w, box.height));
      std::vector<std::vector<cv::Point>> slice_contours;
      cv::findContours(col_roi, slice_contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
      for (const auto & sc : slice_contours) {
        if (cv::contourArea(sc) < 700.0) {
          continue;
        }
        const cv::Rect col_box = cv::boundingRect(sc);
        if (col_box.width <= 0 || col_box.height <= 0) {
          continue;
        }
        const int abs_top = box.y + col_box.y;
        const int abs_bot = abs_top + col_box.height;
        const bool full_span = (abs_top <= 8 && abs_bot >= hsv.rows - 8);
        const bool close_tall =
          (abs_bot >= hsv.rows - 14 && col_box.height >= static_cast<int>(hsv.rows * 0.52));
        if (!full_span && !close_tall &&
          (col_box.height < 80 || abs_top >= horizon_y - 15 || abs_bot <= horizon_y + 22))
        {
          continue;
        }
        addDetection(
          out, "wall", 0.85f, sx + col_box.x, abs_top, col_box.width, col_box.height, stamp);
      }
    }
  }
}

}  // namespace vision_pkg

PLUGINLIB_EXPORT_CLASS(vision_pkg::GazeboColorDetector, vision_pkg::IDetector)
