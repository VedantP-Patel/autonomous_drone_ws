#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "cv_bridge/cv_bridge.hpp"
#include "opencv2/dnn.hpp"
#include "opencv2/imgproc.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "drone_interfaces/msg/detection.hpp"
#include "drone_interfaces/msg/detections.hpp"

class DetectorNode : public rclcpp::Node {
public:
  DetectorNode() : Node("detector_node"), last_detection_time_(this->now()) {
    this->declare_parameter("detection_fps", 5.0);
    this->declare_parameter("image_topic", "/camera/front/image_raw");
    this->declare_parameter("model_path", "");
    this->declare_parameter("confidence_threshold", 0.45);
    this->declare_parameter("min_contour_area", 600.0);
    this->declare_parameter("min_box_width", 12);
    this->declare_parameter("min_box_height", 28);
    this->declare_parameter("detect_walls", true);

    const std::string model_path = this->get_parameter("model_path").as_string();
    if (!model_path.empty() && std::filesystem::exists(model_path) &&
        std::filesystem::file_size(model_path) > 1024)
    {
      try {
        net_ = cv::dnn::readNetFromONNX(model_path);
        net_.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
        net_.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);
        has_dnn_ = !net_.empty();
        RCLCPP_INFO(this->get_logger(), "Loaded ONNX detector model: %s", model_path.c_str());
      } catch (const std::exception & e) {
        RCLCPP_WARN(this->get_logger(), "Failed loading ONNX (%s), using OpenCV detector", e.what());
      }
    }

    const std::string topic = this->get_parameter("image_topic").as_string();
    sub_ = this->create_subscription<sensor_msgs::msg::Image>(
      topic, rclcpp::SensorDataQoS(),
      std::bind(&DetectorNode::image_callback, this, std::placeholders::_1));

    pub_ = this->create_publisher<drone_interfaces::msg::Detections>("/detections", 10);

    RCLCPP_INFO(
      this->get_logger(), "DetectorNode started on %s (%s mode)",
      topic.c_str(), has_dnn_ ? "ONNX-DNN 320x320" : "OpenCV HSV/Contour");
  }

private:
  void detect_color_contours(
    const cv::Mat & bgr,
    const std::string & label,
    const cv::Scalar & lower,
    const cv::Scalar & upper,
    double min_area,
    float conf,
    const builtin_interfaces::msg::Time & stamp,
    drone_interfaces::msg::Detections & out)
  {
    cv::Mat hsv, mask;
    cv::cvtColor(bgr, hsv, cv::COLOR_BGR2HSV);
    cv::inRange(hsv, lower, upper, mask);
    cv::erode(mask, mask, cv::Mat(), cv::Point(-1, -1), 1);
    cv::dilate(mask, mask, cv::Mat(), cv::Point(-1, -1), 2);

    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    for (const auto & contour : contours) {
      const double area = cv::contourArea(contour);
      if (area < min_area) {
        continue;
      }
      const cv::Rect box = cv::boundingRect(contour);
      if (box.width < this->get_parameter("min_box_width").as_int() ||
          box.height < this->get_parameter("min_box_height").as_int())
      {
        continue;
      }
      drone_interfaces::msg::Detection det;
      det.label = label;
      det.confidence = conf;
      det.x = box.x;
      det.y = box.y;
      det.width = box.width;
      det.height = box.height;
      det.center_x = static_cast<float>(box.x + box.width * 0.5f);
      det.center_y = static_cast<float>(box.y + box.height * 0.5f);
      det.stamp = stamp;
      out.detections.push_back(det);
    }
  }

  void detect_cad_walls(
    const cv::Mat & bgr,
    const builtin_interfaces::msg::Time & stamp,
    drone_interfaces::msg::Detections & out)
  {
    // Segment neutral-grey shaded CAD walls crossing the horizon line
    cv::Mat hsv, mask;
    cv::cvtColor(bgr, hsv, cv::COLOR_BGR2HSV);
    cv::inRange(hsv, cv::Scalar(0, 0, 45), cv::Scalar(180, 68, 152), mask);
    cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, cv::Mat(), cv::Point(-1, -1), 2);

    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    const int horizon_y = bgr.rows / 2;

    for (const auto & contour : contours) {
      if (cv::contourArea(contour) < 2000.0) {
        continue;
      }
      const cv::Rect box = cv::boundingRect(contour);
      // Must rise above and extend across horizon to filter out floor/sky
      if (box.y >= horizon_y - 10 || (box.y + box.height) <= horizon_y + 10 || box.height < 70) {
        continue;
      }
      // Split wide walls into vertical slices so world_model maps the full wall width
      const int slice_w = 80;
      for (int sx = box.x; sx < box.x + box.width; sx += slice_w) {
        const int w = std::min(slice_w, (box.x + box.width) - sx);
        if (w < 20) continue;
        // Measure actual foreground column height inside this horizontal slice
        cv::Mat col_roi = mask(cv::Rect(sx, box.y, w, box.height));
        std::vector<cv::Point> pts;
        cv::findNonZero(col_roi, pts);
        if (pts.size() < 800) continue;
        const cv::Rect col_box = cv::boundingRect(pts);
        if (col_box.height < 80) continue;

        drone_interfaces::msg::Detection det;
        det.label = "wall";
        det.confidence = 0.85f;
        det.x = sx + col_box.x;
        det.y = box.y + col_box.y;
        det.width = col_box.width;
        det.height = col_box.height;
        det.center_x = static_cast<float>(det.x + det.width * 0.5f);
        det.center_y = static_cast<float>(det.y + det.height * 0.5f);
        det.stamp = stamp;
        out.detections.push_back(det);
      }
    }
  }

  void run_yolo_onnx(
    const cv::Mat & bgr,
    double conf_thresh,
    const builtin_interfaces::msg::Time & stamp,
    drone_interfaces::msg::Detections & out)
  {
    // Raspberry Pi 4B friendly 320x320 input blob
    cv::Mat blob;
    cv::dnn::blobFromImage(bgr, blob, 1.0 / 255.0, cv::Size(320, 320), cv::Scalar(), true, false);
    net_.setInput(blob);
    std::vector<cv::Mat> outputs;
    net_.forward(outputs);
    if (outputs.empty()) {
      return;
    }

    // YOLOv8/YOLO11 ONNX shape: [1, 4 + num_classes, num_boxes]
    cv::Mat output = outputs[0];
    if (output.dims == 3) {
      output = output.reshape(1, output.size[1]);  // (4 + C) x N
      cv::transpose(output, output);               // N x (4 + C)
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
      if (best_score < conf_thresh || best_cls < 0) {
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
    cv::dnn::NMSBoxes(boxes, scores, static_cast<float>(conf_thresh), 0.45f, keep);
    for (int idx : keep) {
      drone_interfaces::msg::Detection det;
      det.label = (class_ids[idx] == 0) ? "person" : "pillar";
      det.confidence = scores[idx];
      det.x = std::max(0, boxes[idx].x);
      det.y = std::max(0, boxes[idx].y);
      det.width = boxes[idx].width;
      det.height = boxes[idx].height;
      det.center_x = static_cast<float>(det.x + det.width * 0.5f);
      det.center_y = static_cast<float>(det.y + det.height * 0.5f);
      det.stamp = stamp;
      out.detections.push_back(det);
    }
  }

  void image_callback(const sensor_msgs::msg::Image::SharedPtr msg) {
    const double fps = this->get_parameter("detection_fps").as_double();
    const double min_period = (fps > 0.0) ? (1.0 / fps) : 0.2;
    const auto now = this->now();
    if ((now - last_detection_time_).seconds() < min_period) {
      return;
    }
    last_detection_time_ = now;

    cv_bridge::CvImageConstPtr cv_ptr;
    try {
      cv_ptr = cv_bridge::toCvShare(msg, "bgr8");
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "cv_bridge error: %s", e.what());
      return;
    }

    const auto stamp = (msg->header.stamp.sec == 0 && msg->header.stamp.nanosec == 0)
      ? rclcpp::Time(now).operator builtin_interfaces::msg::Time()
      : msg->header.stamp;

    drone_interfaces::msg::Detections detections_msg;
    if (has_dnn_) {
      run_yolo_onnx(cv_ptr->image, this->get_parameter("confidence_threshold").as_double(), stamp, detections_msg);
    } else {
      const double min_area = this->get_parameter("min_contour_area").as_double();
      // Yellow/amber moving person in Gazebo arena
      detect_color_contours(
        cv_ptr->image, "person", cv::Scalar(16, 110, 90), cv::Scalar(34, 255, 255),
        min_area, 0.90f, stamp, detections_msg);
      // Red / Blue / Green arena pillars
      detect_color_contours(
        cv_ptr->image, "pillar", cv::Scalar(0, 120, 80), cv::Scalar(10, 255, 255),
        min_area, 0.85f, stamp, detections_msg);
      detect_color_contours(
        cv_ptr->image, "pillar", cv::Scalar(95, 110, 80), cv::Scalar(125, 255, 255),
        min_area, 0.85f, stamp, detections_msg);
      detect_color_contours(
        cv_ptr->image, "pillar", cv::Scalar(40, 90, 70), cv::Scalar(82, 255, 255),
        min_area, 0.85f, stamp, detections_msg);
      if (this->get_parameter("detect_walls").as_bool()) {
        detect_cad_walls(cv_ptr->image, stamp, detections_msg);
      }
    }

    int32_t next_id = 1;
    for (auto & det : detections_msg.detections) {
      det.id = next_id++;
    }
    pub_->publish(detections_msg);
  }

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_;
  rclcpp::Publisher<drone_interfaces::msg::Detections>::SharedPtr pub_;
  rclcpp::Time last_detection_time_;
  cv::dnn::Net net_;
  bool has_dnn_ = false;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DetectorNode>());
  rclcpp::shutdown();
  return 0;
}
