// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#ifndef VISION_PKG__YOLO_ONNX_DETECTOR_HPP_
#define VISION_PKG__YOLO_ONNX_DETECTOR_HPP_

#include <string>

#include "opencv2/dnn.hpp"
#include "vision_pkg/detector_interface.hpp"

namespace vision_pkg
{

/// OpenCV DNN YOLO11n ONNX detector (320x320 input + NMS) for Raspberry Pi 4B / real hardware.
class YoloOnnxDetector : public IDetector
{
public:
  bool configure(const DetectorConfig & config, const rclcpp::Logger & logger) override;

  void detect(
    const cv::Mat & bgr,
    const DetectorContext & ctx,
    const builtin_interfaces::msg::Time & stamp,
    drone_interfaces::msg::Detections & out) override;

  std::string name() const override {return "YoloOnnxDetector";}

private:
  cv::dnn::Net net_;
  bool loaded_ = false;
};

}  // namespace vision_pkg

#endif  // VISION_PKG__YOLO_ONNX_DETECTOR_HPP_
