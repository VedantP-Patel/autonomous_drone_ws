// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#ifndef VISION_PKG__GAZEBO_COLOR_DETECTOR_HPP_
#define VISION_PKG__GAZEBO_COLOR_DETECTOR_HPP_

#include <string>

#include "opencv2/core.hpp"
#include "vision_pkg/detector_interface.hpp"

namespace vision_pkg
{

/// HSV contour detector for Gazebo colored pillars/person and gray Part2.STL CAD walls.
class GazeboColorDetector : public IDetector
{
public:
  bool configure(const DetectorConfig & config, const rclcpp::Logger & logger) override;

  void detect(
    const cv::Mat & bgr,
    const DetectorContext & ctx,
    const builtin_interfaces::msg::Time & stamp,
    drone_interfaces::msg::Detections & out) override;

  std::string name() const override {return "GazeboColorDetector";}

private:
  void detectColorContours(
    const cv::Mat & hsv,
    const std::string & label,
    const cv::Scalar & lower,
    const cv::Scalar & upper,
    const DetectorContext & ctx,
    float conf,
    const builtin_interfaces::msg::Time & stamp,
    drone_interfaces::msg::Detections & out);

  void detectCadWalls(
    const cv::Mat & hsv,
    int horizon_y,
    const builtin_interfaces::msg::Time & stamp,
    drone_interfaces::msg::Detections & out);

  DetectorConfig config_;
  cv::Mat hsv_buf_;
  cv::Mat mask_buf_;
  cv::Mat sky_mask_buf_;
  cv::Mat floor_notch_buf_;
};

}  // namespace vision_pkg

#endif  // VISION_PKG__GAZEBO_COLOR_DETECTOR_HPP_
