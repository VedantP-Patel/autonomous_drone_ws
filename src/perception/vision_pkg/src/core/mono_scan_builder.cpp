// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#include "vision_pkg/mono_scan_builder.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <vector>

#include "drone_common/monocular_ipm.hpp"
#include "opencv2/imgproc.hpp"
#include "rclcpp/logging.hpp"

namespace vision_pkg
{

void MonoScanBuilder::loadDepthModel(
  const std::string & model_path,
  const rclcpp::Logger & logger)
{
  has_depth_dnn_ = false;
  if (model_path.empty() || !std::filesystem::exists(model_path) ||
    std::filesystem::file_size(model_path) <= 1024)
  {
    return;
  }
  try {
    depth_net_ = cv::dnn::readNetFromONNX(model_path);
    depth_net_.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
    depth_net_.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);
    has_depth_dnn_ = !depth_net_.empty();
    if (has_depth_dnn_) {
      RCLCPP_INFO(logger, "Loaded ONNX depth model: %s", model_path.c_str());
    }
  } catch (const std::exception & e) {
    RCLCPP_WARN(logger, "Failed loading ONNX depth model (%s)", e.what());
    has_depth_dnn_ = false;
  }
}

drone_interfaces::msg::MonoScan MonoScanBuilder::buildScan(
  const cv::Mat & bgr,
  const drone_interfaces::msg::Detections & detections,
  const MonoScanConfig & cfg,
  const image_geometry::PinholeCameraModel & cam,
  bool use_cam,
  double pitch_rad,
  double drone_agl,
  double cam_world_z,
  double ground_pitch_rad,
  bool has_odom,
  int horizon_y,
  const drone_interfaces::msg::MonoScan * flow_scan,
  const builtin_interfaces::msg::Time & stamp)
{
  const double fx = use_cam ? cam.fx() : (bgr.cols / (2.0 * std::tan(cfg.hfov_rad * 0.5)));
  const double fy = use_cam ? cam.fy() : fx;
  const double cx = use_cam ? cam.cx() : (bgr.cols * 0.5);
  const double cy = use_cam ? cam.cy() : (bgr.rows * 0.5);
  const image_geometry::PinholeCameraModel * cam_ptr = use_cam ? &cam : nullptr;

  const int num_rays = std::clamp(cfg.num_scan_rays, 8, 64);
  const double max_range = cfg.max_scan_range;
  const double angle_min = -cfg.hfov_rad * 0.5;
  const double angle_inc = cfg.hfov_rad / static_cast<double>(num_rays);

  cv::Mat gray_tmp;
  cv::cvtColor(bgr, gray_tmp, cv::COLOR_BGR2GRAY);
  cv::Scalar mean_px, std_px;
  cv::meanStdDev(gray_tmp, mean_px, std_px);
  const bool scene_active = (std_px[0] > 2.5);

  drone_interfaces::msg::MonoScan scan;
  scan.header.stamp = stamp;
  scan.header.frame_id = "base_link";
  scan.angle_min = static_cast<float>(angle_min);
  scan.angle_increment = static_cast<float>(angle_inc);
  scan.range_max = static_cast<float>(max_range);
  scan.ranges.assign(static_cast<size_t>(num_rays), static_cast<float>(max_range));
  scan.valid.assign(static_cast<size_t>(num_rays), scene_active);
  scan.obstacle_tops_z.assign(static_cast<size_t>(num_rays), 0.0f);
  scan.terrain_pitch_rad = static_cast<float>(ground_pitch_rad);

  int clipped_wall_px = 0;
  for (const auto & det : detections.detections) {
    if (det.label == "wall" && (det.y + det.height) >= bgr.rows - 14 &&
      det.height >= static_cast<int>(bgr.rows * 0.52))
    {
      clipped_wall_px += det.width;
    }
  }
  const bool wide_blocking_wall = (clipped_wall_px >= static_cast<int>(bgr.cols * 0.45));

  for (const auto & det : detections.detections) {
    if (det.height <= 0 || det.width <= 0) {
      continue;
    }
    double est_range = max_range;
    const double y_bot = static_cast<double>(det.y + det.height);

    if (det.label == "wall") {
      if (y_bot >= bgr.rows - 14) {
        const double wall_close = 700.0 / static_cast<double>(std::max(1, det.height));
        const double clipped_bound = drone_common::clippedWallDistance(
          y_bot, det.height, 700.0, has_odom ? drone_agl : 0.0, pitch_rad,
          cx, cy, fy, 0.55, max_range, cam_ptr);
        est_range = (wide_blocking_wall && det.y <= 8) ?
          std::min(clipped_bound, 0.95) :
          std::min(clipped_bound, std::clamp(wall_close * 1.35, 1.45, 2.2));
      } else if (has_odom && drone_agl > 0.45) {
        est_range = drone_common::floorContactDistance(
          y_bot, static_cast<double>(horizon_y), drone_agl, pitch_rad,
          cx, cy, fy, 0.35, max_range, cam_ptr, ground_pitch_rad);
      } else {
        est_range = 700.0 / static_cast<double>(det.height);
      }
    } else {
      const double k = (det.label == "pillar") ? 1040.0 : 500.0;
      est_range = std::max(0.35, k / static_cast<double>(det.height));
      if (has_odom && drone_agl > 0.45 && y_bot > horizon_y + 20 && y_bot < bgr.rows - 8) {
        const double ground_d = drone_common::floorContactDistance(
          y_bot, static_cast<double>(horizon_y), drone_agl, pitch_rad,
          cx, cy, fy, 0.35, max_range, cam_ptr, ground_pitch_rad);
        if (ground_d < max_range - 0.1) {
          est_range = 0.5 * est_range + 0.5 * ground_d;
        }
      }
    }

    if (est_range >= max_range - 0.15) {
      continue;
    }
    const double obs_top_z = has_odom
      ? drone_common::estimateObstacleTopZ(
          static_cast<double>(det.y), cam_world_z, est_range, pitch_rad, cx, cy, fy, cam_ptr)
      : 99.0;
    const double left_az = std::atan((cx - static_cast<double>(det.x)) / fx);
    const double right_az = std::atan((cx - static_cast<double>(det.x + det.width)) / fx);
    const int k_min = std::clamp(
      static_cast<int>(std::floor((right_az - angle_min) / angle_inc)), 0, num_rays - 1);
    const int k_max = std::clamp(
      static_cast<int>(std::floor((left_az - angle_min) / angle_inc)), 0, num_rays - 1);
    for (int ray = k_min; ray <= k_max; ++ray) {
      scan.valid[static_cast<size_t>(ray)] = true;
      scan.ranges[static_cast<size_t>(ray)] = std::min(
        scan.ranges[static_cast<size_t>(ray)],
        static_cast<float>(std::clamp(est_range, 0.35, max_range)));
      scan.obstacle_tops_z[static_cast<size_t>(ray)] = std::max(
        scan.obstacle_tops_z[static_cast<size_t>(ray)],
        static_cast<float>(obs_top_z));
    }
  }

  if (flow_scan != nullptr && static_cast<int>(flow_scan->ranges.size()) == num_rays) {
    for (int ray = 0; ray < num_rays; ++ray) {
      if (flow_scan->valid[static_cast<size_t>(ray)]) {
        scan.valid[static_cast<size_t>(ray)] = true;
        scan.ranges[static_cast<size_t>(ray)] = std::min(
          scan.ranges[static_cast<size_t>(ray)], flow_scan->ranges[static_cast<size_t>(ray)]);
        if (flow_scan->ranges[static_cast<size_t>(ray)] < max_range - 0.15f &&
            scan.obstacle_tops_z[static_cast<size_t>(ray)] <= 0.1f)
        {
          scan.obstacle_tops_z[static_cast<size_t>(ray)] =
            static_cast<float>(has_odom ? (cam_world_z + 2.5) : 99.0);
        }
      }
    }
  }

  if (has_depth_dnn_) {
    const int dsz = std::clamp(cfg.depth_input_size, 128, 384);
    cv::Mat d_blob;
    cv::dnn::blobFromImage(bgr, d_blob, 1.0 / 255.0, cv::Size(dsz, dsz), cv::Scalar(), true, false);
    depth_net_.setInput(d_blob);
    cv::Mat d_out = depth_net_.forward();
    if (!d_out.empty()) {
      const cv::Mat inv_depth(
        d_out.size[d_out.dims - 2], d_out.size[d_out.dims - 1], CV_32F, d_out.ptr<float>());
      const int r0 = inv_depth.rows / 3;
      const int r1 = (2 * inv_depth.rows) / 3;
      std::vector<float> band_inv(static_cast<size_t>(num_rays), 0.0f);
      std::vector<double> scale_samples;
      for (int ray = 0; ray < num_rays; ++ray) {
        const double az = angle_min + (ray + 0.5) * angle_inc;
        const double ratio = 0.5 - std::tan(az) / (2.0 * std::tan(cfg.hfov_rad * 0.5));
        const int u = std::clamp(
          static_cast<int>(std::round(ratio * inv_depth.cols)), 0, inv_depth.cols - 1);
        float max_inv = 0.0f;
        for (int r = r0; r < r1; ++r) {
          max_inv = std::max(max_inv, inv_depth.at<float>(r, u));
        }
        band_inv[static_cast<size_t>(ray)] = max_inv;
        if (max_inv > 1e-3f && scan.valid[static_cast<size_t>(ray)] &&
          scan.ranges[static_cast<size_t>(ray)] < max_range - 0.5f)
        {
          scale_samples.push_back(static_cast<double>(scan.ranges[static_cast<size_t>(ray)]) * max_inv);
        }
      }
      if (scale_samples.size() >= 3) {
        const size_t mid = scale_samples.size() / 2;
        std::nth_element(scale_samples.begin(), scale_samples.begin() + mid, scale_samples.end());
        depth_scale_ = 0.25 * std::clamp(scale_samples[mid], 0.5, 25.0) + 0.75 * depth_scale_;
      }
      for (int ray = 0; ray < num_rays; ++ray) {
        if (band_inv[static_cast<size_t>(ray)] > 1e-3f) {
          const float z_dnn = static_cast<float>(
            std::clamp(depth_scale_ / band_inv[static_cast<size_t>(ray)], 0.4, max_range));
          scan.valid[static_cast<size_t>(ray)] = true;
          scan.ranges[static_cast<size_t>(ray)] = std::min(scan.ranges[static_cast<size_t>(ray)], z_dnn);
        }
      }
    }
  }
  return scan;
}

}  // namespace vision_pkg
