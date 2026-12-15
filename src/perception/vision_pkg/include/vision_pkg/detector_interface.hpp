// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#ifndef VISION_PKG__DETECTOR_INTERFACE_HPP_
#define VISION_PKG__DETECTOR_INTERFACE_HPP_

#include <string>

#include "opencv2/core.hpp"
#include "rclcpp/logger.hpp"

#include "builtin_interfaces/msg/time.hpp"
#include "drone_interfaces/msg/detection.hpp"
#include "drone_interfaces/msg/detections.hpp"

namespace vision_pkg
{

/// Static configuration parameters passed when configuring an IDetector plugin.
struct DetectorConfig
{
  std::string model_path;
  double confidence_threshold = 0.45;
  double min_contour_area = 500.0;
  int min_box_width = 12;
  int min_box_height = 24;
  bool detect_walls = true;
};

/// Dynamic per-frame runtime context passed into IDetector::detect().
struct DetectorContext
{
  int horizon_y = 240;
  double drone_z = 2.0;
  bool has_odom = false;
  double now_sec = 0.0;
  double confidence_threshold = 0.45;
  double min_contour_area = 500.0;
  int min_box_width = 12;
  int min_box_height = 24;
  bool detect_walls = true;
};

/// Abstract plugin interface for swappable obstacle detectors (pluginlib).
class IDetector
{
public:
  virtual ~IDetector() = default;

  virtual bool configure(const DetectorConfig & config, const rclcpp::Logger & logger) = 0;

  virtual void detect(
    const cv::Mat & bgr,
    const DetectorContext & ctx,
    const builtin_interfaces::msg::Time & stamp,
    drone_interfaces::msg::Detections & out) = 0;

  virtual std::string name() const = 0;

  static void addDetection(
    drone_interfaces::msg::Detections & out,
    const std::string & label,
    float conf,
    int x,
    int y,
    int width,
    int height,
    const builtin_interfaces::msg::Time & stamp)
  {
    drone_interfaces::msg::Detection det;
    det.label = label;
    det.confidence = conf;
    det.x = x;
    det.y = y;
    det.width = width;
    det.height = height;
    det.center_x = static_cast<float>(x) + static_cast<float>(width) * 0.5f;
    det.center_y = static_cast<float>(y) + static_cast<float>(height) * 0.5f;
    det.stamp = stamp;
    out.detections.push_back(det);
  }
};

}  // namespace vision_pkg

#endif  // VISION_PKG__DETECTOR_INTERFACE_HPP_
