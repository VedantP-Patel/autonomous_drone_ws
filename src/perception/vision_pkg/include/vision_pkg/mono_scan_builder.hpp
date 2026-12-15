// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#ifndef VISION_PKG__MONO_SCAN_BUILDER_HPP_
#define VISION_PKG__MONO_SCAN_BUILDER_HPP_

#include <string>

#include "image_geometry/pinhole_camera_model.hpp"
#include "opencv2/core.hpp"
#include "opencv2/dnn.hpp"
#include "rclcpp/logger.hpp"

#include "builtin_interfaces/msg/time.hpp"
#include "drone_interfaces/msg/detections.hpp"
#include "drone_interfaces/msg/mono_scan.hpp"

namespace vision_pkg
{

/// Configuration for 24-ray monocular pseudo-LiDAR range synthesis.
struct MonoScanConfig
{
  double hfov_rad = 1.047;
  int num_scan_rays = 24;
  double max_scan_range = 8.0;
  int depth_input_size = 192;
};

/// Synthesizes 2D metric /mono_scan + per-ray roof elevations by fusing IPM rays, flow rays, and optional ONNX depth.
class MonoScanBuilder
{
public:
  void loadDepthModel(const std::string & model_path, const rclcpp::Logger & logger);

  bool hasDepthModel() const {return has_depth_dnn_;}

  drone_interfaces::msg::MonoScan buildScan(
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
    const builtin_interfaces::msg::Time & stamp);

private:
  cv::dnn::Net depth_net_;
  bool has_depth_dnn_ = false;
  double depth_scale_ = 3.5;
};

}  // namespace vision_pkg

#endif  // VISION_PKG__MONO_SCAN_BUILDER_HPP_
