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
  cv::cvtColor(bgr, hsv_buf_, cv::COLOR_BGR2HSV);

  detectColorContours(
    hsv_buf_, "person", cv::Scalar(16, 110, 90), cv::Scalar(34, 255, 255), ctx, 0.90f, stamp, out);
  detectColorContours(
    hsv_buf_, "pillar", cv::Scalar(0, 120, 80), cv::Scalar(10, 255, 255), ctx, 0.85f, stamp, out);
  detectColorContours(
    hsv_buf_, "pillar", cv::Scalar(95, 110, 80), cv::Scalar(125, 255, 255), ctx, 0.85f, stamp, out);
  detectColorContours(
    hsv_buf_, "pillar", cv::Scalar(40, 90, 70), cv::Scalar(82, 255, 255), ctx, 0.85f, stamp, out);

  if (ctx.detect_walls) {
    detectCadWalls(hsv_buf_, ctx.horizon_y, stamp, out);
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
  cv::inRange(hsv, lower, upper, mask_buf_);
  cv::erode(mask_buf_, mask_buf_, cv::Mat(), cv::Point(-1, -1), 1);
  cv::dilate(mask_buf_, mask_buf_, cv::Mat(), cv::Point(-1, -1), 2);

  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(mask_buf_, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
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
  // Segment shaded & sunlit Part2.STL / arena7575.STL walls (S>=2, V<=212 excludes sky; notch sunlit floor).
  cv::inRange(hsv, cv::Scalar(0, 2, 24), cv::Scalar(180, 78, 212), mask_buf_);
  cv::inRange(hsv, cv::Scalar(0, 0, 214), cv::Scalar(180, 3, 255), sky_mask_buf_);
  mask_buf_.setTo(0, sky_mask_buf_);
  if (horizon_y + 10 < mask_buf_.rows) {
    cv::Mat lower = hsv(cv::Rect(0, horizon_y + 10, hsv.cols, hsv.rows - (horizon_y + 10)));
    cv::inRange(lower, cv::Scalar(0, 0, 154), cv::Scalar(180, 36, 174), floor_notch_buf_);
    cv::Mat mask_lower = mask_buf_(
      cv::Rect(0, horizon_y + 10, mask_buf_.cols, mask_buf_.rows - (horizon_y + 10)));
    mask_lower.setTo(0, floor_notch_buf_);
  }
  cv::morphologyEx(mask_buf_, mask_buf_, cv::MORPH_CLOSE, cv::Mat(), cv::Point(-1, -1), 2);

  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(mask_buf_, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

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
      cv::Mat col_roi = mask_buf_(cv::Rect(sx, box.y, w, box.height));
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
