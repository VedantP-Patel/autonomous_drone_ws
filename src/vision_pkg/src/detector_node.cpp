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
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "drone_interfaces/msg/detection.hpp"
#include "drone_interfaces/msg/detections.hpp"
#include "drone_interfaces/msg/mono_scan.hpp"

class DetectorNode : public rclcpp::Node {
public:
  DetectorNode()
  : Node("detector_node"),
    last_detection_time_(0, 0, RCL_ROS_TIME),
    last_flow_scan_time_(0, 0, RCL_ROS_TIME)
  {
    this->declare_parameter("detection_fps", 10.0);
    this->declare_parameter("image_topic", "/camera/front/image_raw");
    this->declare_parameter("model_path", "");
    this->declare_parameter("depth_model_path", "");
    this->declare_parameter("depth_input_size", 192);
    this->declare_parameter("confidence_threshold", 0.45);
    this->declare_parameter("min_contour_area", 500.0);
    this->declare_parameter("min_box_width", 12);
    this->declare_parameter("min_box_height", 24);
    this->declare_parameter("gazebo_color_mode", true);
    this->declare_parameter("detect_walls", true);
    this->declare_parameter("hfov_rad", 1.047);
    this->declare_parameter("num_scan_rays", 24);
    this->declare_parameter("max_scan_range", 8.0);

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

    const std::string depth_path = this->get_parameter("depth_model_path").as_string();
    if (!depth_path.empty() && std::filesystem::exists(depth_path) &&
        std::filesystem::file_size(depth_path) > 1024)
    {
      try {
        depth_net_ = cv::dnn::readNetFromONNX(depth_path);
        depth_net_.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
        depth_net_.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);
        has_depth_dnn_ = !depth_net_.empty();
        RCLCPP_INFO(this->get_logger(), "Loaded ONNX monocular depth model: %s", depth_path.c_str());
      } catch (const std::exception & e) {
        RCLCPP_WARN(this->get_logger(), "Failed loading depth ONNX (%s), using geometry+flow scan", e.what());
      }
    }

    auto sensor_qos = rclcpp::SensorDataQoS();
    const std::string topic = this->get_parameter("image_topic").as_string();
    sub_ = this->create_subscription<sensor_msgs::msg::Image>(
      topic, sensor_qos,
      std::bind(&DetectorNode::image_callback, this, std::placeholders::_1));

    imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
      "/imu/data", sensor_qos, [this](const sensor_msgs::msg::Imu & msg) {
        const auto & q = msg.orientation;
        const double sinp = 2.0 * (q.w * q.y - q.z * q.x);
        pitch_rad_ = (std::abs(sinp) >= 1.0)
          ? std::copysign(1.5707963, sinp)
          : std::asin(sinp);
        has_imu_ = true;
      });

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", sensor_qos, [this](const nav_msgs::msg::Odometry & msg) {
        drone_z_ = std::max(0.0, msg.pose.pose.position.z);
        has_odom_ = true;
      });

    flow_scan_sub_ = this->create_subscription<drone_interfaces::msg::MonoScan>(
      "/flow_mono_scan", 10, [this](const drone_interfaces::msg::MonoScan::SharedPtr msg) {
        latest_flow_scan_ = msg;
        last_flow_scan_time_ = this->now();
      });

    pub_ = this->create_publisher<drone_interfaces::msg::Detections>("/detections", 10);
    scan_pub_ = this->create_publisher<drone_interfaces::msg::MonoScan>("/mono_scan", 10);

    const bool gz_mode = this->get_parameter("gazebo_color_mode").as_bool();
    RCLCPP_INFO(
      this->get_logger(),
      "DetectorNode started on %s (%s + 24-ray /mono_scan%s%s)",
      topic.c_str(),
      has_dnn_ ? "ONNX-DNN 320x320" : (gz_mode ? "Gazebo Multi-Cue" : "Real-World Flow/ONNX Only"),
      has_depth_dnn_ ? " + Depth-ONNX" : "",
      (!gz_mode && !has_dnn_ && !has_depth_dnn_) ? " [WARN: no ONNX loaded, relying on /flow_mono_scan]" : "");
  }

private:
  void detect_color_contours(
    const cv::Mat & hsv,
    const std::string & label,
    const cv::Scalar & lower,
    const cv::Scalar & upper,
    double min_area,
    float conf,
    const builtin_interfaces::msg::Time & stamp,
    drone_interfaces::msg::Detections & out)
  {
    cv::Mat mask;
    cv::inRange(hsv, lower, upper, mask);
    cv::erode(mask, mask, cv::Mat(), cv::Point(-1, -1), 1);
    cv::dilate(mask, mask, cv::Mat(), cv::Point(-1, -1), 2);

    const int min_w = static_cast<int>(this->get_parameter("min_box_width").as_int());
    const int min_h = static_cast<int>(this->get_parameter("min_box_height").as_int());

    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    for (const auto & contour : contours) {
      if (cv::contourArea(contour) < min_area) {
        continue;
      }
      const cv::Rect box = cv::boundingRect(contour);
      if (box.width < min_w || box.height < min_h) {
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
    const cv::Mat & hsv,
    int horizon_y,
    const builtin_interfaces::msg::Time & stamp,
    drone_interfaces::msg::Detections & out)
  {
    // Segment shaded & sunlit Part2.STL walls (S>=6 rejects S=0 sky V=218; notch flat sunlit floor V=156..172 below horizon)
    cv::Mat mask, floor_notch;
    cv::inRange(hsv, cv::Scalar(0, 6, 28), cv::Scalar(180, 78, 204), mask);
    if (horizon_y + 10 < mask.rows) {
      cv::Mat lower = hsv(cv::Rect(0, horizon_y + 10, hsv.cols, hsv.rows - (horizon_y + 10)));
      cv::inRange(lower, cv::Scalar(0, 0, 156), cv::Scalar(180, 35, 172), floor_notch);
      cv::Mat mask_lower = mask(cv::Rect(0, horizon_y + 10, mask.cols, mask.rows - (horizon_y + 10)));
      mask_lower.setTo(0, floor_notch);
    }
    cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, cv::Mat(), cv::Point(-1, -1), 2);

    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    for (const auto & contour : contours) {
      if (cv::contourArea(contour) < 1800.0) {
        continue;
      }
      const cv::Rect box = cv::boundingRect(contour);
      // Must rise well above horizon and cross below horizon to filter out pure floor/ceiling patches
      if (box.y >= horizon_y - 20 || (box.y + box.height) <= horizon_y + 10 || box.height < 70) {
        continue;
      }

      const int slice_w = 64;
      for (int sx = box.x; sx < box.x + box.width; sx += slice_w) {
        const int w = std::min(slice_w, (box.x + box.width) - sx);
        if (w < 18) continue;
        cv::Mat col_roi = mask(cv::Rect(sx, box.y, w, box.height));
        std::vector<cv::Point> pts;
        cv::findNonZero(col_roi, pts);
        if (pts.size() < 700) continue;
        const cv::Rect col_box = cv::boundingRect(pts);
        const int abs_top = box.y + col_box.y;
        const int abs_bot = abs_top + col_box.height;
        if (col_box.height < 75 || abs_top >= horizon_y - 15 || abs_bot <= horizon_y + 10) {
          continue;
        }

        drone_interfaces::msg::Detection det;
        det.label = "wall";
        det.confidence = 0.85f;
        det.x = sx + col_box.x;
        det.y = abs_top;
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

  void publish_mono_scan(
    const cv::Mat & bgr,
    const drone_interfaces::msg::Detections & detections,
    int horizon_y,
    double fx,
    double fy,
    const builtin_interfaces::msg::Time & stamp)
  {
    const double hfov = this->get_parameter("hfov_rad").as_double();
    const int num_rays = std::clamp(static_cast<int>(this->get_parameter("num_scan_rays").as_int()), 8, 64);
    const double max_range = this->get_parameter("max_scan_range").as_double();
    const double angle_min = -hfov * 0.5;
    const double angle_inc = hfov / static_cast<double>(num_rays);
    const double cx = bgr.cols * 0.5;
    const double cy = bgr.rows * 0.5;

    // Check image has real scene contrast before clearing free-space rays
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

    // 1) Project semantic + wall detections into horizontal scan bins using ground-plane + pinhole depth
    for (const auto & det : detections.detections) {
      if (det.height <= 0 || det.width <= 0) continue;

      const double k = (det.label == "wall") ? 700.0 : ((det.label == "pillar") ? 1040.0 : 500.0);
      double est_range = (det.label == "wall" && det.height >= 440)
        ? std::clamp(700.0 / (static_cast<double>(det.height) * 1.45), 0.45, 1.15)
        : std::max(0.35, k / static_cast<double>(det.height));

      const double y_bot = static_cast<double>(det.y + det.height);
      if (has_odom_ && drone_z_ > 0.45 && y_bot > horizon_y + 12 && y_bot < bgr.rows - 8) {
        const double depress = pitch_rad_ + std::atan((y_bot - cy) / fy);
        if (depress > 0.08) {
          const double ground_d = std::clamp(drone_z_ / std::tan(depress), 0.35, max_range);
          est_range = std::min(est_range, 0.5 * est_range + 0.5 * ground_d);
        }
      }

      const double left_az = std::atan((cx - static_cast<double>(det.x)) / fx);
      const double right_az = std::atan((cx - static_cast<double>(det.x + det.width)) / fx);
      const int k_min = std::clamp(static_cast<int>(std::floor((right_az - angle_min) / angle_inc)), 0, num_rays - 1);
      const int k_max = std::clamp(static_cast<int>(std::floor((left_az - angle_min) / angle_inc)), 0, num_rays - 1);
      for (int ray = k_min; ray <= k_max; ++ray) {
        scan.valid[static_cast<size_t>(ray)] = true;
        scan.ranges[static_cast<size_t>(ray)] = std::min(
          scan.ranges[static_cast<size_t>(ray)],
          static_cast<float>(std::clamp(est_range, 0.35, max_range)));
      }
    }

    // 2) Fuse optical-flow motion stereo rays (catches non-colored/textured real walls)
    const rclcpp::Time now = this->now();
    if (latest_flow_scan_ && (now - last_flow_scan_time_).seconds() < 0.6 &&
        static_cast<int>(latest_flow_scan_->ranges.size()) == num_rays)
    {
      for (int ray = 0; ray < num_rays; ++ray) {
        if (latest_flow_scan_->valid[static_cast<size_t>(ray)]) {
          scan.valid[static_cast<size_t>(ray)] = true;
          const float r_flow = latest_flow_scan_->ranges[static_cast<size_t>(ray)];
          if (r_flow < scan.ranges[static_cast<size_t>(ray)]) {
            scan.ranges[static_cast<size_t>(ray)] = r_flow;
          }
        }
      }
    }

    // 3) Optional ONNX monocular depth network calibrated online against metric scan cues
    if (has_depth_dnn_) {
      const int dsz = std::clamp(static_cast<int>(this->get_parameter("depth_input_size").as_int()), 128, 384);
      cv::Mat d_blob;
      cv::dnn::blobFromImage(bgr, d_blob, 1.0 / 255.0, cv::Size(dsz, dsz), cv::Scalar(), true, false);
      depth_net_.setInput(d_blob);
      cv::Mat d_out = depth_net_.forward();
      if (!d_out.empty()) {
        const cv::Mat inv_depth(d_out.size[d_out.dims - 2], d_out.size[d_out.dims - 1], CV_32F, d_out.ptr<float>());
        const int r0 = inv_depth.rows / 3;
        const int r1 = (2 * inv_depth.rows) / 3;
        std::vector<float> band_inv(static_cast<size_t>(num_rays), 0.0f);
        std::vector<double> scale_samples;
        for (int ray = 0; ray < num_rays; ++ray) {
          const double az = angle_min + (ray + 0.5) * angle_inc;
          const int u = std::clamp(
            static_cast<int>(std::round((0.5 - std::tan(az) / (2.0 * std::tan(hfov * 0.5))) * inv_depth.cols)),
            0, inv_depth.cols - 1);
          float max_inv = 0.0f;
          for (int r = r0; r < r1; ++r) {
            max_inv = std::max(max_inv, inv_depth.at<float>(r, u));
          }
          band_inv[static_cast<size_t>(ray)] = max_inv;
          if (max_inv > 1e-3f && scan.valid[static_cast<size_t>(ray)] && scan.ranges[static_cast<size_t>(ray)] < max_range - 0.5f) {
            scale_samples.push_back(static_cast<double>(scan.ranges[static_cast<size_t>(ray)]) * max_inv);
          }
        }
        if (scale_samples.size() >= 3) {
          std::nth_element(scale_samples.begin(), scale_samples.begin() + scale_samples.size() / 2, scale_samples.end());
          const double med_scale = std::clamp(scale_samples[scale_samples.size() / 2], 0.5, 25.0);
          depth_scale_ = 0.25 * med_scale + 0.75 * depth_scale_;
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

    scan_pub_->publish(scan);
  }

  void image_callback(const sensor_msgs::msg::Image::SharedPtr msg) {
    const double fps = this->get_parameter("detection_fps").as_double();
    const double min_period = (fps > 0.0) ? (1.0 / fps) : 0.1;
    const auto now = this->now();
    if (last_detection_time_.nanoseconds() > 0 && (now - last_detection_time_).seconds() < min_period) {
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

    const double hfov = this->get_parameter("hfov_rad").as_double();
    const double fx = cv_ptr->image.cols / (2.0 * std::tan(hfov * 0.5));
    const double fy = fx;
    const int horizon_y = std::clamp(
      static_cast<int>(std::round(cv_ptr->image.rows * 0.5 - fy * std::tan(pitch_rad_))),
      40, std::max(41, cv_ptr->image.rows - 40));

    drone_interfaces::msg::Detections detections_msg;
    if (has_dnn_) {
      run_yolo_onnx(cv_ptr->image, this->get_parameter("confidence_threshold").as_double(), stamp, detections_msg);
    } else if (this->get_parameter("gazebo_color_mode").as_bool()) {
      cv::Mat hsv;
      cv::cvtColor(cv_ptr->image, hsv, cv::COLOR_BGR2HSV);
      const double min_area = this->get_parameter("min_contour_area").as_double();
      detect_color_contours(
        hsv, "person", cv::Scalar(16, 110, 90), cv::Scalar(34, 255, 255),
        min_area, 0.90f, stamp, detections_msg);
      detect_color_contours(
        hsv, "pillar", cv::Scalar(0, 120, 80), cv::Scalar(10, 255, 255),
        min_area, 0.85f, stamp, detections_msg);
      detect_color_contours(
        hsv, "pillar", cv::Scalar(95, 110, 80), cv::Scalar(125, 255, 255),
        min_area, 0.85f, stamp, detections_msg);
      detect_color_contours(
        hsv, "pillar", cv::Scalar(40, 90, 70), cv::Scalar(82, 255, 255),
        min_area, 0.85f, stamp, detections_msg);
      if (this->get_parameter("detect_walls").as_bool()) {
        detect_cad_walls(hsv, horizon_y, stamp, detections_msg);
      }
    }

    int32_t next_id = 1;
    for (auto & det : detections_msg.detections) {
      det.id = next_id++;
    }
    pub_->publish(detections_msg);
    publish_mono_scan(cv_ptr->image, detections_msg, horizon_y, fx, fy, stamp);
  }

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<drone_interfaces::msg::MonoScan>::SharedPtr flow_scan_sub_;
  rclcpp::Publisher<drone_interfaces::msg::Detections>::SharedPtr pub_;
  rclcpp::Publisher<drone_interfaces::msg::MonoScan>::SharedPtr scan_pub_;

  drone_interfaces::msg::MonoScan::SharedPtr latest_flow_scan_;
  rclcpp::Time last_detection_time_;
  rclcpp::Time last_flow_scan_time_;
  cv::dnn::Net net_;
  cv::dnn::Net depth_net_;
  bool has_dnn_ = false;
  bool has_depth_dnn_ = false;
  bool has_imu_ = false;
  bool has_odom_ = false;
  double pitch_rad_ = 0.0;
  double drone_z_ = 2.0;
  double depth_scale_ = 3.5;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DetectorNode>());
  rclcpp::shutdown();
  return 0;
}
