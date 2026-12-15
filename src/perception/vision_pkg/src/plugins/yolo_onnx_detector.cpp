// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#include "vision_pkg/yolo_onnx_detector.hpp"

#include <algorithm>
#include <filesystem>
#include <vector>

#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/logging.hpp"

namespace vision_pkg
{

bool YoloOnnxDetector::configure(const DetectorConfig & config, const rclcpp::Logger & logger)
{
  loaded_ = false;
  if (config.model_path.empty() || !std::filesystem::exists(config.model_path) ||
    std::filesystem::file_size(config.model_path) <= 1024)
  {
    RCLCPP_WARN(logger, "YOLO ONNX model path invalid/empty: '%s'", config.model_path.c_str());
    return false;
  }
  try {
    net_ = cv::dnn::readNetFromONNX(config.model_path);
    net_.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
    net_.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);
    loaded_ = !net_.empty();
    RCLCPP_INFO(logger, "Loaded ONNX detector model: %s", config.model_path.c_str());
  } catch (const std::exception & e) {
    RCLCPP_WARN(logger, "Failed loading ONNX model (%s)", e.what());
    loaded_ = false;
  }
  return loaded_;
}

void YoloOnnxDetector::detect(
  const cv::Mat & bgr,
  const DetectorContext & ctx,
  const builtin_interfaces::msg::Time & stamp,
  drone_interfaces::msg::Detections & out)
{
  if (!loaded_ || bgr.empty()) {
    return;
  }
  cv::Mat blob;
  cv::dnn::blobFromImage(bgr, blob, 1.0 / 255.0, cv::Size(320, 320), cv::Scalar(), true, false);
  net_.setInput(blob);
  std::vector<cv::Mat> outputs;
  net_.forward(outputs);
  if (outputs.empty()) {
    return;
  }

  cv::Mat output = outputs[0];
  if (output.dims == 3) {
    output = output.reshape(1, output.size[1]);
    cv::transpose(output, output);
  }
  const float sx = static_cast<float>(bgr.cols) / 320.0f;
  const float sy = static_cast<float>(bgr.rows) / 320.0f;
  std::vector<cv::Rect> boxes;
  std::vector<float> scores;
  std::vector<int> class_ids;

  for (int r = 0; r < output.rows; ++r) {
    const float * row = output.ptr<float>(r);
    int best_cls = -1;
    float best_score = 0.0f;
    for (int c = 4; c < output.cols; ++c) {
      if (row[c] > best_score) {
        best_score = row[c];
        best_cls = c - 4;
      }
    }
    if (best_score < ctx.confidence_threshold || best_cls < 0) {
      continue;
    }
    const float cx = row[0] * sx;
    const float cy = row[1] * sy;
    const float w = row[2] * sx;
    const float h = row[3] * sy;
    boxes.emplace_back(
      static_cast<int>(cx - 0.5f * w),
      static_cast<int>(cy - 0.5f * h),
      static_cast<int>(w),
      static_cast<int>(h));
    scores.push_back(best_score);
    class_ids.push_back(best_cls);
  }

  std::vector<int> keep;
  cv::dnn::NMSBoxes(boxes, scores, static_cast<float>(ctx.confidence_threshold), 0.45f, keep);
  for (int idx : keep) {
    addDetection(
      out,
      (class_ids[idx] == 0) ? "person" : "pillar",
      scores[idx],
      std::max(0, boxes[idx].x),
      std::max(0, boxes[idx].y),
      boxes[idx].width,
      boxes[idx].height,
      stamp);
  }
}

}  // namespace vision_pkg

PLUGINLIB_EXPORT_CLASS(vision_pkg::YoloOnnxDetector, vision_pkg::IDetector)
