// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#include "vision_pkg/floor_seam_detector.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include "opencv2/imgproc.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace vision_pkg
{

bool FloorSeamDetector::configure(
  const DetectorConfig & /*config*/,
  const rclcpp::Logger & /*logger*/)
{
  has_floor_ref_ = false;
  return true;
}

void FloorSeamDetector::detect(
  const cv::Mat & bgr,
  const DetectorContext & ctx,
  const builtin_interfaces::msg::Time & stamp,
  drone_interfaces::msg::Detections & out)
{
  if (bgr.empty() || !ctx.has_odom || ctx.drone_z <= 0.45 || bgr.rows < 120) {
    return;
  }

  cv::cvtColor(bgr, hsv_buf_, cv::COLOR_BGR2HSV);

  // 1. Sample bottom corridor floor patch [0.80H..0.95H, 0.25W..0.75W].
  const int r0 = static_cast<int>(hsv_buf_.rows * 0.80);
  const int r1 = static_cast<int>(hsv_buf_.rows * 0.95);
  const int c0 = static_cast<int>(hsv_buf_.cols * 0.25);
  const int c1 = static_cast<int>(hsv_buf_.cols * 0.75);
  fs_.clear();
  fv_.clear();
  for (int r = r0; r < r1; r += 4) {
    const cv::Vec3b * row = hsv_buf_.ptr<cv::Vec3b>(r);
    for (int c = c0; c < c1; c += 6) {
      fs_.push_back(row[c][1]);
      fv_.push_back(row[c][2]);
    }
  }
  if (fs_.size() < 40) {
    return;
  }
  std::nth_element(fs_.begin(), fs_.begin() + fs_.size() / 2, fs_.end());
  std::nth_element(fv_.begin(), fv_.begin() + fv_.size() / 2, fv_.end());
  const int floor_s = fs_[fs_.size() / 2];
  const int floor_v = fv_[fv_.size() / 2];

  v_devs_.clear();
  for (int v : fv_) {
    v_devs_.push_back(std::abs(v - floor_v));
  }
  std::nth_element(v_devs_.begin(), v_devs_.begin() + v_devs_.size() / 2, v_devs_.end());
  const int v_mad = v_devs_[v_devs_.size() / 2];

  int ref_s = floor_s;
  int ref_v = floor_v;
  int ref_mad = v_mad;
  const bool floor_ref_valid = has_floor_ref_ && (ctx.now_sec - last_floor_ref_sec_) < 5.0;
  if (v_mad <= 28) {
    const bool shifted =
      floor_ref_valid &&
      (std::abs(floor_v - last_floor_v_) > 28 || std::abs(floor_s - last_floor_s_) > 40);
    if (shifted) {
      ref_s = last_floor_s_;
      ref_v = last_floor_v_;
      ref_mad = std::max(last_floor_mad_, 18);
    } else {
      last_floor_s_ = floor_s;
      last_floor_v_ = floor_v;
      last_floor_mad_ = v_mad;
      last_floor_ref_sec_ = ctx.now_sec;
      has_floor_ref_ = true;
    }
  } else if (floor_ref_valid) {
    ref_s = last_floor_s_;
    ref_v = last_floor_v_;
    ref_mad = std::max(last_floor_mad_, 18);
  } else {
    return;
  }

  // 2. Scan vertical structure columns + horizontal floor-seam Sobel gradient cue.
  cv::extractChannel(hsv_buf_, v_chan_buf_, 2);
  cv::Sobel(v_chan_buf_, sobel_y_buf_, CV_16S, 0, 1, 3);
  const cv::Mat & hsv = hsv_buf_;
  const cv::Mat & sobel_y = sobel_y_buf_;

  const int dv_thresh = std::max(30, 3 * ref_mad + 12);
  const int min_bot = std::min(hsv.rows - 2, ctx.horizon_y + 24);
  const int max_top = std::max(2, ctx.horizon_y - 18);
  constexpr int kSliceW = 40;

  for (int sx = 0; sx + kSliceW <= hsv.cols; sx += kSliceW) {
    const int sample_x = sx + kSliceW / 2;
    int above_non_sky = 0;
    int gap_rows = 0;
    int first_top = -1;
    int last_obstacle_y = -1;
    int strong_seam_y = -1;
    int max_seam_grad = 0;

    for (int r = min_bot; r < hsv.rows - 4; ++r) {
      const int g = std::abs(static_cast<int>(sobel_y.at<int16_t>(r, sample_x)));
      if (g > max_seam_grad) {
        max_seam_grad = g;
        strong_seam_y = r;
      }
    }

    for (int y = 8; y < hsv.rows - 4; y += 3) {
      const cv::Vec3b px = hsv.at<cv::Vec3b>(y, sample_x);
      const bool is_sky = (px[2] >= 205 && px[1] <= 8);
      const bool matches_floor =
        (std::abs(px[2] - ref_v) <= dv_thresh) && (std::abs(px[1] - ref_s) <= 38);

      if (!is_sky && !matches_floor) {
        gap_rows = 0;
        if (y < max_top) {
          above_non_sky++;
        }
        if (first_top < 0 && y < max_top) {
          first_top = y;
        }
        if (first_top >= 0) {
          last_obstacle_y = y;
        }
      } else if (first_top >= 0) {
        gap_rows++;
        if (gap_rows >= 8) {
          break;
        }
      }
    }

    if (first_top >= 0 && above_non_sky >= 6 &&
      last_obstacle_y < min_bot && strong_seam_y >= min_bot &&
      max_seam_grad >= 65 && (strong_seam_y - last_obstacle_y) <= 28)
    {
      last_obstacle_y = strong_seam_y;
    }

    if (first_top >= 0 && above_non_sky >= 6 && last_obstacle_y >= min_bot) {
      const int box_h = last_obstacle_y - first_top;
      if (box_h >= 70) {
        addDetection(out, "wall", 0.78f, sx, first_top, kSliceW, box_h, stamp);
      }
    }
  }
}

}  // namespace vision_pkg

PLUGINLIB_EXPORT_CLASS(vision_pkg::FloorSeamDetector, vision_pkg::IDetector)
