// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#ifndef VISION_PKG__FLOOR_SEAM_DETECTOR_HPP_
#define VISION_PKG__FLOOR_SEAM_DETECTOR_HPP_

#include <string>

#include "vision_pkg/detector_interface.hpp"

namespace vision_pkg
{

/// Color-agnostic MAD + Sobel floor-seam detector for real-world carpet/tile/concrete environments.
class FloorSeamDetector : public IDetector
{
public:
  bool configure(const DetectorConfig & config, const rclcpp::Logger & logger) override;

  void detect(
    const cv::Mat & bgr,
    const DetectorContext & ctx,
    const builtin_interfaces::msg::Time & stamp,
    drone_interfaces::msg::Detections & out) override;

  std::string name() const override {return "FloorSeamDetector";}

private:
  int last_floor_s_ = 0;
  int last_floor_v_ = 128;
  int last_floor_mad_ = 15;
  double last_floor_ref_sec_ = -10.0;
  bool has_floor_ref_ = false;
};

}  // namespace vision_pkg

#endif  // VISION_PKG__FLOOR_SEAM_DETECTOR_HPP_
