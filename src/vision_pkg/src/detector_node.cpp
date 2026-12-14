#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <filesystem>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "cv_bridge/cv_bridge.hpp"
#include "opencv2/calib3d.hpp"
#include "opencv2/dnn.hpp"
#include "opencv2/imgproc.hpp"
#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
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
    last_flow_scan_time_(0, 0, RCL_ROS_TIME),
    last_floor_ref_time_(0, 0, RCL_ROS_TIME)
  {
    this->declare_parameter("detection_fps", 10.0);
    this->declare_parameter("image_topic", "/camera/front/image_raw");
    this->declare_parameter("camera_info_topic", "/camera/front/camera_info");
    this->declare_parameter("model_path", "");
    this->declare_parameter("depth_model_path", "");
    this->declare_parameter("depth_input_size", 192);
    this->declare_parameter("confidence_threshold", 0.45);
    this->declare_parameter("min_contour_area", 500.0);
    this->declare_parameter("min_box_width", 12);
    this->declare_parameter("min_box_height", 24);
    this->declare_parameter("gazebo_color_mode", true);
    this->declare_parameter("detect_walls", true);
    this->declare_parameter("adaptive_floor_seam", true);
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
        RCLCPP_WARN(this->get_logger(), "Failed loading ONNX (%s), falling back", e.what());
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
    const std::string info_topic = this->get_parameter("camera_info_topic").as_string();

    sub_ = this->create_subscription<sensor_msgs::msg::Image>(
      topic, sensor_qos,
      std::bind(&DetectorNode::image_callback, this, std::placeholders::_1));

    cam_info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
      info_topic, sensor_qos,
      std::bind(&DetectorNode::cam_info_callback, this, std::placeholders::_1));

    imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
      "/imu/data", sensor_qos, [this](const sensor_msgs::msg::Imu & msg) {
        const auto & q = msg.orientation;
        const double sinp = 2.0 * (q.w * q.y - q.z * q.x);
        const double p = (std::abs(sinp) >= 1.0)
          ? std::copysign(1.5707963, sinp)
          : std::asin(sinp);
        std::lock_guard<std::mutex> lock(state_mutex_);
        pitch_rad_ = p;
        has_imu_ = true;
      });

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", sensor_qos, [this](const nav_msgs::msg::Odometry & msg) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        drone_z_ = std::max(0.0, msg.pose.pose.position.z);
        has_odom_ = true;
      });

    flow_scan_sub_ = this->create_subscription<drone_interfaces::msg::MonoScan>(
      "/flow_mono_scan", 10, [this](const drone_interfaces::msg::MonoScan::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        latest_flow_scan_ = msg;
        last_flow_scan_time_ = this->now();
      });

    pub_ = this->create_publisher<drone_interfaces::msg::Detections>("/detections", 10);
    scan_pub_ = this->create_publisher<drone_interfaces::msg::MonoScan>("/mono_scan", 10);

    worker_thread_ = std::thread(&DetectorNode::worker_loop, this);

    const bool gz_mode = this->get_parameter("gazebo_color_mode").as_bool();
    RCLCPP_INFO(
      this->get_logger(),
      "DetectorNode started on %s (%s + Async Worker + Floor-Seam IPM + 24-ray /mono_scan%s)",
      topic.c_str(),
      has_dnn_ ? "ONNX-DNN 320x320" : (gz_mode ? "Gazebo + Real-Floor" : "Real-World Adaptive + Flow"),
      has_depth_dnn_ ? " + Depth-ONNX" : "");
  }

  ~DetectorNode() override {
    {
      std::lock_guard<std::mutex> lock(worker_mutex_);
      stop_worker_ = true;
    }
    worker_cv_.notify_all();
    if (worker_thread_.joinable()) {
      worker_thread_.join();
    }
  }

private:
  void cam_info_callback(const sensor_msgs::msg::CameraInfo::SharedPtr msg) {
    if (msg->k[0] <= 1.0 || msg->k[4] <= 1.0 || msg->width == 0 || msg->height == 0) {
      return;
    }
    std::lock_guard<std::mutex> lock(state_mutex_);
    cam_fx_ = msg->k[0];
    cam_fy_ = msg->k[4];
    cam_cx_ = msg->k[2];
    cam_cy_ = msg->k[5];
    has_cam_info_ = true;

    bool has_dist = false;
    for (double d : msg->d) {
      if (std::abs(d) > 1e-6) {
        has_dist = true;
        break;
      }
    }
    if (has_dist && (!has_undistort_ || undist_w_ != static_cast<int>(msg->width) || undist_h_ != static_cast<int>(msg->height))) {
      cv::Mat K = (cv::Mat_<double>(3, 3) << msg->k[0], 0.0, msg->k[2], 0.0, msg->k[4], msg->k[5], 0.0, 0.0, 1.0);
      cv::Mat D(1, static_cast<int>(msg->d.size()), CV_64F);
      for (size_t i = 0; i < msg->d.size(); ++i) {
        D.at<double>(0, static_cast<int>(i)) = msg->d[i];
      }
      cv::initUndistortRectifyMap(
        K, D, cv::Mat(), K, cv::Size(static_cast<int>(msg->width), static_cast<int>(msg->height)),
        CV_16SC2, map1_, map2_);
      undist_w_ = static_cast<int>(msg->width);
      undist_h_ = static_cast<int>(msg->height);
      has_undistort_ = true;
    }
  }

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
    // Segment shaded & sunlit Part2.STL walls (S>=2, V<=212 excludes S=0..1 V>=214 sky; notch flat sunlit floor)
    cv::Mat mask, sky_mask, floor_notch;
    cv::inRange(hsv, cv::Scalar(0, 2, 24), cv::Scalar(180, 78, 212), mask);
    cv::inRange(hsv, cv::Scalar(0, 0, 214), cv::Scalar(180, 3, 255), sky_mask);
    mask.setTo(0, sky_mask);
    if (horizon_y + 10 < mask.rows) {
      cv::Mat lower = hsv(cv::Rect(0, horizon_y + 10, hsv.cols, hsv.rows - (horizon_y + 10)));
      cv::inRange(lower, cv::Scalar(0, 0, 154), cv::Scalar(180, 36, 174), floor_notch);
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
      if (box.y >= horizon_y || (box.y + box.height) <= horizon_y + 22 || box.height < 80) {
        continue;
      }

      const int slice_w = 64;
      for (int sx = box.x; sx < box.x + box.width; sx += slice_w) {
        const int w = std::min(slice_w, (box.x + box.width) - sx);
        if (w < 18) continue;
        cv::Mat col_roi = mask(cv::Rect(sx, box.y, w, box.height));
        std::vector<std::vector<cv::Point>> slice_contours;
        cv::findContours(col_roi, slice_contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
        for (const auto & sc : slice_contours) {
          const double area = cv::contourArea(sc);
          if (area < 700.0) continue;
          const cv::Rect col_box = cv::boundingRect(sc);
          if (col_box.width <= 0 || col_box.height <= 0) continue;
          const int abs_top = box.y + col_box.y;
          const int abs_bot = abs_top + col_box.height;
          const bool full_span = (abs_top <= 8 && abs_bot >= hsv.rows - 8);
          const bool close_tall_wall = (abs_bot >= hsv.rows - 14 && col_box.height >= static_cast<int>(hsv.rows * 0.52));
          if (!full_span && !close_tall_wall && (col_box.height < 80 || abs_top >= horizon_y - 15 || abs_bot <= horizon_y + 22)) {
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
  }

  // Color-agnostic real-world floor-seam detector (works on carpet, grass, tile, drywall, concrete, STL)
  void detect_floor_seam_obstacles(
    const cv::Mat & hsv,
    int horizon_y,
    const builtin_interfaces::msg::Time & stamp,
    drone_interfaces::msg::Detections & out)
  {
    if (!has_odom_ || drone_z_ <= 0.45 || hsv.rows < 120) {
      return;
    }

    // 1. Sample bottom corridor floor patch [0.80H..0.95H, 0.25W..0.75W]
    const int r0 = static_cast<int>(hsv.rows * 0.80);
    const int r1 = static_cast<int>(hsv.rows * 0.95);
    const int c0 = static_cast<int>(hsv.cols * 0.25);
    const int c1 = static_cast<int>(hsv.cols * 0.75);
    std::vector<int> fs, fv;
    fs.reserve(300);
    fv.reserve(300);
    for (int r = r0; r < r1; r += 4) {
      const cv::Vec3b * row = hsv.ptr<cv::Vec3b>(r);
      for (int c = c0; c < c1; c += 6) {
        fs.push_back(row[c][1]);
        fv.push_back(row[c][2]);
      }
    }
    if (fs.size() < 40) {
      return;
    }
    std::nth_element(fs.begin(), fs.begin() + fs.size() / 2, fs.end());
    std::nth_element(fv.begin(), fv.begin() + fv.size() / 2, fv.end());
    const int floor_s = fs[fs.size() / 2];
    const int floor_v = fv[fv.size() / 2];

    std::vector<int> v_devs;
    v_devs.reserve(fv.size());
    for (int v : fv) {
      v_devs.push_back(std::abs(v - floor_v));
    }
    std::nth_element(v_devs.begin(), v_devs.begin() + v_devs.size() / 2, v_devs.end());
    const int v_mad = v_devs[v_devs.size() / 2];

    const auto now = this->now();
    int ref_s = floor_s;
    int ref_v = floor_v;
    int ref_mad = v_mad;
    // Detect whether a close uniform wall has entered the bottom floor strip (compare vs validated baseline)
    const bool floor_ref_valid = has_floor_ref_ && (now - last_floor_ref_time_).seconds() < 5.0;
    if (v_mad <= 28) {
      if (floor_ref_valid && (std::abs(floor_v - last_floor_v_) > 28 || std::abs(floor_s - last_floor_s_) > 40)) {
        // Bottom strip shifted abruptly (likely occluded by a close uniform obstacle): retain baseline
        ref_s = last_floor_s_;
        ref_v = last_floor_v_;
        ref_mad = std::max(last_floor_mad_, 18);
      } else {
        last_floor_s_ = floor_s;
        last_floor_v_ = floor_v;
        last_floor_mad_ = v_mad;
        last_floor_ref_time_ = now;
        has_floor_ref_ = true;
      }
    } else if (floor_ref_valid) {
      ref_s = last_floor_s_;
      ref_v = last_floor_v_;
      ref_mad = std::max(last_floor_mad_, 18);
    } else {
      return;
    }

    // 2. Compute horizontal floor-seam Sobel gradient cue + scan vertical structure columns
    cv::Mat v_chan, sobel_y;
    cv::extractChannel(hsv, v_chan, 2);
    cv::Sobel(v_chan, sobel_y, CV_16S, 0, 1, 3);

    const int dv_thresh = std::max(30, 3 * ref_mad + 12);
    const int min_bot = std::min(hsv.rows - 2, horizon_y + 24);
    const int max_top = std::max(2, horizon_y - 18);
    constexpr int slice_w = 40;

    for (int sx = 0; sx + slice_w <= hsv.cols; sx += slice_w) {
      const int sample_x = sx + slice_w / 2;
      int above_non_sky = 0;
      int gap_rows = 0;
      int first_top = -1;
      int last_obstacle_y = -1;
      int strong_seam_y = -1;
      int max_seam_grad = 0;

      for (int r = min_bot; r < hsv.rows - 4; ++r) {
        const int g = std::abs(static_cast<int>(sobel_y.at<int16_t>(r, sample_x)));
        if (g > max_seam_grad) {
          max_seam_grad = g;
          strong_seam_y = r;
        }
      }

      for (int y = 8; y < hsv.rows - 4; y += 3) {
        const cv::Vec3b px = hsv.at<cv::Vec3b>(y, sample_x);
        const int s = px[1];
        const int v = px[2];
        const bool is_sky = (v >= 205 && s <= 8);
        const bool matches_floor = (std::abs(v - ref_v) <= dv_thresh) && (std::abs(s - ref_s) <= 38);

        if (!is_sky && !matches_floor) {
          gap_rows = 0;
          if (y < max_top) {
            above_non_sky++;
          }
          if (first_top < 0 && y < max_top) {
            first_top = y;
          }
          if (first_top >= 0) {
            last_obstacle_y = y;
          }
        } else if (first_top >= 0) {
          gap_rows++;
          if (gap_rows >= 8) {
            // Stop at actual floor seam instead of bridging across open floor to bottom noise
            break;
          }
        }
      }

      if (first_top >= 0 && above_non_sky >= 6 &&
          last_obstacle_y < min_bot && strong_seam_y >= min_bot && max_seam_grad >= 65 &&
          (strong_seam_y - last_obstacle_y) <= 28)
      {
        last_obstacle_y = strong_seam_y;
      }

      if (first_top >= 0 && above_non_sky >= 6 && last_obstacle_y >= min_bot) {
        const int box_h = last_obstacle_y - first_top;
        if (box_h < 70) continue;

        drone_interfaces::msg::Detection det;
        det.label = "wall";
        det.confidence = 0.78f;
        det.x = sx;
        det.y = first_top;
        det.width = slice_w;
        det.height = box_h;
        det.center_x = static_cast<float>(sx + slice_w * 0.5f);
        det.center_y = static_cast<float>(first_top + box_h * 0.5f);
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
    double cx,
    double cy,
    const builtin_interfaces::msg::Time & stamp)
  {
    const double hfov = this->get_parameter("hfov_rad").as_double();
    const int num_rays = std::clamp(static_cast<int>(this->get_parameter("num_scan_rays").as_int()), 8, 64);
    const double max_range = this->get_parameter("max_scan_range").as_double();
    const double angle_min = -hfov * 0.5;
    const double angle_inc = hfov / static_cast<double>(num_rays);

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

    // Count total bottom-clipped wall pixels across horizontal FOV to tell 1m face-on walls from 2-3m side walls
    int clipped_wall_px = 0;
    for (const auto & det : detections.detections) {
      if (det.label == "wall" && (det.y + det.height) >= bgr.rows - 14 && det.height >= static_cast<int>(bgr.rows * 0.52)) {
        clipped_wall_px += det.width;
      }
    }
    const bool wide_blocking_wall = (clipped_wall_px >= static_cast<int>(bgr.cols * 0.45));

    // 1) Project semantic + wall detections into 24 rays using exact floor-contact IPM for walls
    for (const auto & det : detections.detections) {
      if (det.height <= 0 || det.width <= 0) continue;

      double est_range = max_range;
      const double y_bot = static_cast<double>(det.y + det.height);

      if (det.label == "wall") {
        if (y_bot >= bgr.rows - 14) {
          // Floor contact lies BELOW camera VFOV: z / tan(depress_bot) is an UPPER bound
          const double depress_bot = pitch_rad_ + std::atan((y_bot - cy) / fy);
          const double fov_bound = (has_odom_ && drone_z_ > 0.45 && depress_bot > 0.055)
            ? std::clamp(drone_z_ / std::tan(depress_bot), 0.55, max_range)
            : max_range;
          if (wide_blocking_wall && det.y <= 8) {
            est_range = std::min(fov_bound, 0.95);
          } else {
            const double wall_close = 700.0 / static_cast<double>(std::max(1, det.height));
            est_range = std::min(fov_bound, std::clamp(wall_close * 1.35, 1.45, 2.2));
          }
        } else if (has_odom_ && drone_z_ > 0.45) {
          if (y_bot <= horizon_y + 24) {
            continue;  // Distant background wall (>12m); keep ray open to clear corridor
          }
          const double depress = pitch_rad_ + std::atan((y_bot - cy) / fy);
          if (depress <= 0.055) {
            continue;
          }
          est_range = drone_z_ / std::tan(depress);
          if (est_range >= max_range - 0.15) {
            continue;
          }
        } else {
          est_range = 700.0 / static_cast<double>(det.height);
        }
      } else {
        const double k = (det.label == "pillar") ? 1040.0 : 500.0;
        est_range = std::max(0.35, k / static_cast<double>(det.height));
        if (has_odom_ && drone_z_ > 0.45 && y_bot > horizon_y + 20 && y_bot < bgr.rows - 8) {
          const double depress = pitch_rad_ + std::atan((y_bot - cy) / fy);
          if (depress > 0.08) {
            const double ground_d = std::clamp(drone_z_ / std::tan(depress), 0.35, max_range);
            est_range = 0.5 * est_range + 0.5 * ground_d;
          }
        }
      }

      if (est_range >= max_range - 0.15) {
        continue;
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

    // 2) Fuse optical-flow motion stereo rays (real-world texture fallback)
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

    {
      std::lock_guard<std::mutex> lock(worker_mutex_);
      pending_frame_ = cv_ptr->image.clone();
      pending_stamp_ = stamp;
      has_pending_frame_ = true;
    }
    worker_cv_.notify_one();
  }

  void worker_loop() {
    while (true) {
      cv::Mat frame;
      builtin_interfaces::msg::Time stamp;
      {
        std::unique_lock<std::mutex> lock(worker_mutex_);
        worker_cv_.wait(lock, [this]() {
          return stop_worker_ || has_pending_frame_;
        });
        if (stop_worker_) {
          break;
        }
        frame = std::move(pending_frame_);
        stamp = pending_stamp_;
        has_pending_frame_ = false;
      }
      if (!frame.empty()) {
        process_frame(frame, stamp);
      }
    }
  }

  void process_frame(cv::Mat frame, const builtin_interfaces::msg::Time & stamp) {
    bool use_undistort = false;
    int u_w = 0, u_h = 0;
    cv::Mat m1, m2;
    bool use_cam = false;
    double fx = 554.3, fy = 554.3, cx = 320.0, cy = 240.0;
    double pitch_snapshot = 0.0;
    double z_snapshot = 2.0;
    bool odom_snapshot = false;
    drone_interfaces::msg::MonoScan::SharedPtr flow_scan_snapshot;
    rclcpp::Time flow_scan_time_snapshot(0, 0, RCL_ROS_TIME);

    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      use_undistort = has_undistort_;
      u_w = undist_w_;
      u_h = undist_h_;
      if (use_undistort) {
        m1 = map1_;
        m2 = map2_;
      }
      use_cam = has_cam_info_;
      fx = cam_fx_;
      fy = cam_fy_;
      cx = cam_cx_;
      cy = cam_cy_;
      pitch_snapshot = pitch_rad_;
      z_snapshot = drone_z_;
      odom_snapshot = has_odom_;
      flow_scan_snapshot = latest_flow_scan_;
      flow_scan_time_snapshot = last_flow_scan_time_;
    }

    has_odom_ = odom_snapshot;
    drone_z_ = z_snapshot;
    latest_flow_scan_ = flow_scan_snapshot;
    last_flow_scan_time_ = flow_scan_time_snapshot;

    if (use_undistort && frame.cols == u_w && frame.rows == u_h) {
      cv::Mat undist;
      cv::remap(frame, undist, m1, m2, cv::INTER_LINEAR);
      frame = undist;
    }

    const double hfov = this->get_parameter("hfov_rad").as_double();
    if (!use_cam) {
      fx = frame.cols / (2.0 * std::tan(hfov * 0.5));
      fy = fx;
      cx = frame.cols * 0.5;
      cy = frame.rows * 0.5;
    }
    const int horizon_y = std::clamp(
      static_cast<int>(std::round(cy - fy * std::tan(pitch_snapshot))),
      40, std::max(41, frame.rows - 40));

    drone_interfaces::msg::Detections detections_msg;
    if (has_dnn_) {
      run_yolo_onnx(frame, this->get_parameter("confidence_threshold").as_double(), stamp, detections_msg);
    } else if (this->get_parameter("gazebo_color_mode").as_bool()) {
      cv::Mat hsv;
      cv::cvtColor(frame, hsv, cv::COLOR_BGR2HSV);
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
    } else if (this->get_parameter("adaptive_floor_seam").as_bool()) {
      cv::Mat hsv;
      cv::cvtColor(frame, hsv, cv::COLOR_BGR2HSV);
      detect_floor_seam_obstacles(hsv, horizon_y, stamp, detections_msg);
    }

    int32_t next_id = 1;
    for (auto & det : detections_msg.detections) {
      det.id = next_id++;
    }
    pub_->publish(detections_msg);
    publish_mono_scan(frame, detections_msg, horizon_y, fx, fy, cx, cy, stamp);
  }

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr cam_info_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<drone_interfaces::msg::MonoScan>::SharedPtr flow_scan_sub_;
  rclcpp::Publisher<drone_interfaces::msg::Detections>::SharedPtr pub_;
  rclcpp::Publisher<drone_interfaces::msg::MonoScan>::SharedPtr scan_pub_;

  drone_interfaces::msg::MonoScan::SharedPtr latest_flow_scan_;
  rclcpp::Time last_detection_time_;
  rclcpp::Time last_flow_scan_time_;
  rclcpp::Time last_floor_ref_time_;
  int last_floor_s_ = 0;
  int last_floor_v_ = 128;
  int last_floor_mad_ = 15;
  bool has_floor_ref_ = false;
  cv::dnn::Net net_;
  cv::dnn::Net depth_net_;
  cv::Mat map1_, map2_;
  int undist_w_ = 0, undist_h_ = 0;
  bool has_undistort_ = false;
  bool has_cam_info_ = false;
  double cam_fx_ = 554.3, cam_fy_ = 554.3, cam_cx_ = 320.0, cam_cy_ = 240.0;
  bool has_dnn_ = false;
  bool has_depth_dnn_ = false;
  bool has_imu_ = false;
  bool has_odom_ = false;
  double pitch_rad_ = 0.0;
  double drone_z_ = 2.0;
  double depth_scale_ = 3.5;

  std::mutex state_mutex_;
  std::mutex worker_mutex_;
  std::condition_variable worker_cv_;
  std::thread worker_thread_;
  cv::Mat pending_frame_;
  builtin_interfaces::msg::Time pending_stamp_;
  bool has_pending_frame_ = false;
  bool stop_worker_ = false;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DetectorNode>());
  rclcpp::shutdown();
  return 0;
}
