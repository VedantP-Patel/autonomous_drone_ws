// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#ifndef VISION_PKG__FLOOR_SEAM_DETECTOR_HPP_
#define VISION_PKG__FLOOR_SEAM_DETECTOR_HPP_

#include <string>
#include <vector>

#include "opencv2/core.hpp"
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
  cv::Mat hsv_buf_;
  cv::Mat v_chan_buf_;
  cv::Mat sobel_y_buf_;
  std::vector<int> fs_;
  std::vector<int> fv_;
  std::vector<int> v_devs_;
};

}  // namespace vision_pkg

#endif  // VISION_PKG__FLOOR_SEAM_DETECTOR_HPP_
