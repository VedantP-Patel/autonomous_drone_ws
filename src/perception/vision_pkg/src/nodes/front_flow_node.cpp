#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <vector>

#include <Eigen/Geometry>

#include "angles/angles.h"
#include "cv_bridge/cv_bridge.hpp"
#include "image_geometry/pinhole_camera_model.hpp"
#include "opencv2/core/utility.hpp"
#include "opencv2/imgproc.hpp"
#include "opencv2/video/tracking.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "tf2/LinearMath/Matrix3x3.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "drone_interfaces/msg/flow_status.hpp"
#include "drone_interfaces/msg/mono_scan.hpp"
#include "drone_interfaces/msg/terrain_status.hpp"
#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "vision_pkg/optical_flow_estimators.hpp"

namespace {
double median_of(std::vector<double> & vals, double fallback) {
  if (vals.empty()) {
    return fallback;
  }
  const size_t mid = vals.size() / 2;
  std::nth_element(vals.begin(), vals.begin() + mid, vals.end());
  return vals[mid];
}
}  // namespace

namespace vision_pkg
{

class FrontFlowNode : public rclcpp::Node {
public:
  explicit FrontFlowNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("front_flow_node", rclcpp::NodeOptions(options).use_intra_process_comms(true)) {
    this->declare_parameter("image_topic", "/camera/front/image_raw");
    this->declare_parameter("camera_info_topic", "/camera/front/camera_info");
    this->declare_parameter("hfov_rad", 1.047);
    this->declare_parameter("ttc_warning_sec", 2.0);
    this->declare_parameter("max_corners", 110);
    this->declare_parameter("num_scan_rays", 24);
    this->declare_parameter("max_scan_range", 8.0);
    this->declare_parameter("flow_fps", 20.0);
    this->declare_parameter("cv_num_threads", 1);

    cv::setNumThreads(std::clamp(static_cast<int>(this->get_parameter("cv_num_threads").as_int()), 1, 8));

    auto sensor_qos = rclcpp::SensorDataQoS();
    const std::string topic = this->get_parameter("image_topic").as_string();

    image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
      topic, sensor_qos,
      std::bind(&FrontFlowNode::image_callback, this, std::placeholders::_1));

    cam_info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
      this->get_parameter("camera_info_topic").as_string(), sensor_qos,
      [this](const sensor_msgs::msg::CameraInfo & msg) {
        if (msg.k[0] > 1.0 && msg.width > 0 && msg.height > 0) {
          const double sx = 320.0 / static_cast<double>(msg.width);
          const double sy = 240.0 / static_cast<double>(msg.height);
          sensor_msgs::msg::CameraInfo ci = msg;
          ci.width = 320;
          ci.height = 240;
          ci.k[0] *= sx; ci.k[2] *= sx; ci.k[4] *= sy; ci.k[5] *= sy;
          ci.p = {ci.k[0], 0.0, ci.k[2], 0.0, 0.0, ci.k[4], ci.k[5], 0.0, 0.0, 0.0, 1.0, 0.0};
          cam_model_.fromCameraInfo(ci);
        }
      });

    imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
      "/imu/data", sensor_qos, [this](const sensor_msgs::msg::Imu & msg) {
        gyro_x_ = msg.angular_velocity.x;
        gyro_y_ = msg.angular_velocity.y;
        gyro_z_ = msg.angular_velocity.z;
        tf2::Quaternion q;
        tf2::fromMsg(msg.orientation, q);
        double r = 0.0, p = 0.0, y = 0.0;
        tf2::Matrix3x3(q).getRPY(r, p, y);
        pitch_rad_ = p;
        has_imu_ = true;
      });

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", sensor_qos, [this](const nav_msgs::msg::Odometry & msg) {
        const double yaw = tf2::getYaw(msg.pose.pose.orientation);

        const rclcpp::Time stamp(msg.header.stamp);
        if (has_odom_pos_) {
          const double dt = (stamp - last_odom_stamp_).seconds();
          if (dt > 0.005 && dt < 1.0) {
            const double vx_fd = (msg.pose.pose.position.x - prev_ox_) / dt;
            const double vy_fd = (msg.pose.pose.position.y - prev_oy_) / dt;
            const double vz_fd = (msg.pose.pose.position.z - prev_oz_) / dt;

            const double vx_w = (std::abs(msg.twist.twist.linear.x) > 0.01 ||
                                 std::abs(msg.twist.twist.linear.y) > 0.01)
              ? msg.twist.twist.linear.x : vx_fd;
            const double vy_w = (std::abs(msg.twist.twist.linear.x) > 0.01 ||
                                 std::abs(msg.twist.twist.linear.y) > 0.01)
              ? msg.twist.twist.linear.y : vy_fd;
            const double vz_w = (std::abs(msg.twist.twist.linear.z) > 0.01)
              ? msg.twist.twist.linear.z : vz_fd;

            // Body FLU velocities
            const Eigen::Vector2d v_body = Eigen::Rotation2Dd(-yaw) * Eigen::Vector2d(vx_w, vy_w);
            v_fwd_ = v_body.x();
            v_left_ = v_body.y();
            v_up_ = vz_w;

            if (!has_imu_) {
              gyro_z_ = angles::shortest_angular_distance(prev_yaw_, yaw) / dt;
            }
          }
        }
        prev_ox_ = msg.pose.pose.position.x;
        prev_oy_ = msg.pose.pose.position.y;
        prev_oz_ = msg.pose.pose.position.z;
        prev_yaw_ = yaw;
        last_odom_stamp_ = stamp;
        has_odom_pos_ = true;
      });

    terrain_sub_ = this->create_subscription<drone_interfaces::msg::TerrainStatus>(
      "/terrain_agl", 10, [this](const drone_interfaces::msg::TerrainStatus & msg) {
        if (std::isfinite(msg.agl_m) && msg.agl_m > 0.2f) {
          agl_m_ = msg.agl_m;
          has_agl_ = true;
        }
      });

    flow_pub_ = this->create_publisher<drone_interfaces::msg::FlowStatus>("/flow_status", 10);
    scan_pub_ = this->create_publisher<drone_interfaces::msg::MonoScan>("/flow_mono_scan", 10);
    terrain_cue_pub_ = this->create_publisher<geometry_msgs::msg::Vector3Stamped>("/front_terrain_cue", 10);
    RCLCPP_INFO(this->get_logger(), "FrontFlowNode started (3-axis derotation, dynamic FOE, 24-ray motion-stereo + floor slope) on %s", topic.c_str());
  }

private:
  void image_callback(const sensor_msgs::msg::Image::SharedPtr msg) {
    const rclcpp::Time stamp = (msg->header.stamp.sec == 0 && msg->header.stamp.nanosec == 0)
      ? this->now()
      : rclcpp::Time(msg->header.stamp);

    // Rate-gate BEFORE cv::resize / cv_bridge to avoid wasting CPU on dropped frames
    if (!prev_pyr_.empty()) {
      const double dt_raw = (stamp - last_stamp_).seconds();
      const double max_fps = this->get_parameter("flow_fps").as_double();
      const double min_dt = (max_fps > 0.0) ? (1.0 / max_fps) : 0.015;
      if (dt_raw >= 0.0 && dt_raw < min_dt * 0.92) {
        return;
      }
    }

    cv_bridge::CvImageConstPtr cv_ptr;
    try {
      cv_ptr = cv_bridge::toCvShare(msg, "mono8");
    } catch (const cv_bridge::Exception &) {
      try {
        cv_ptr = cv_bridge::toCvCopy(msg, "mono8");
      } catch (const cv_bridge::Exception & e) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "cv_bridge error: %s", e.what());
        return;
      }
    }

    if (cv_ptr->image.cols != 320 || cv_ptr->image.rows != 240) {
      cv::resize(cv_ptr->image, curr_gray_buf_, cv::Size(320, 240), 0, 0, cv::INTER_AREA);
    } else {
      cv_ptr->image.copyTo(curr_gray_buf_);
    }

    static const cv::Size kFlowWin(15, 15);
    constexpr int kMaxLevel = 2;

    if (prev_pyr_.empty()) {
      cv::buildOpticalFlowPyramid(curr_gray_buf_, prev_pyr_, kFlowWin, kMaxLevel, true);
      std::swap(prev_gray_buf_, curr_gray_buf_);
      last_stamp_ = stamp;
      return;
    }

    const double dt = (stamp - last_stamp_).seconds();
    if (dt < 0.0) {
      cv::buildOpticalFlowPyramid(curr_gray_buf_, prev_pyr_, kFlowWin, kMaxLevel, true);
      std::swap(prev_gray_buf_, curr_gray_buf_);
      last_stamp_ = stamp;
      return;
    }

    const cv::Rect center_rect(80, 60, 160, 120);
    const cv::Mat center_crop = curr_gray_buf_(center_rect);
    const cv::Mat top_band = center_crop(cv::Rect(0, 0, 160, 50));
    const cv::Mat bot_band = center_crop(cv::Rect(0, 70, 160, 50));
    cv::Scalar c_mean, c_std, t_mean, t_std, b_mean, b_std;
    cv::meanStdDev(center_crop, c_mean, c_std);
    cv::meanStdDev(top_band, t_mean, t_std);
    cv::meanStdDev(bot_band, b_mean, b_std);
    cv::Scalar lap_mean, lap_std;
    cv::Laplacian(center_crop, lap_buf_, CV_32F);
    cv::meanStdDev(lap_buf_, lap_mean, lap_std);
    const double lap_var = lap_std[0] * lap_std[0];

    const int max_corners = std::clamp(static_cast<int>(this->get_parameter("max_corners").as_int()), 20, 220);
    prev_pts_buf_.clear();
    cv::goodFeaturesToTrack(prev_gray_buf_, prev_pts_buf_, max_corners, 0.01, 10.0);

    int center_pts = 0;
    for (const auto & pt : prev_pts_buf_) {
      if (center_rect.contains(cv::Point(static_cast<int>(pt.x), static_cast<int>(pt.y)))) {
        center_pts++;
      }
    }
    // Only flag uniform blank close walls (mid-tone, vertically uniform across horizon, not sky/open floor)
    const bool texture_dropout =
      (c_mean[0] > 28.0 && c_mean[0] < 192.0) &&
      (std::abs(t_mean[0] - b_mean[0]) < 20.0) &&
      (!has_imu_ || pitch_rad_ > -0.25) &&
      (v_fwd_ > 0.25) &&
      (center_pts < 6) &&
      (lap_var < 18.0);

    const double hfov = this->get_parameter("hfov_rad").as_double();
    const int num_rays = std::clamp(static_cast<int>(this->get_parameter("num_scan_rays").as_int()), 8, 64);
    const double max_range = this->get_parameter("max_scan_range").as_double();
    const double angle_min = -hfov * 0.5;
    const double angle_inc = hfov / static_cast<double>(num_rays);

    if (prev_pts_buf_.size() < 8) {
      auto out = std::make_unique<drone_interfaces::msg::FlowStatus>();
      out->left_ttc = 20.0f;
      out->center_ttc = 20.0f;
      out->right_ttc = 20.0f;
      out->steer_bias = 0.0f;
      out->center_distance_est = 12.0f;
      out->obstacle_looming = false;
      out->texture_dropout = texture_dropout;
      out->stamp = stamp;
      flow_pub_->publish(std::move(out));

      auto scan = std::make_unique<drone_interfaces::msg::MonoScan>();
      scan->header.stamp = stamp;
      scan->header.frame_id = "base_link";
      scan->angle_min = static_cast<float>(angle_min);
      scan->angle_increment = static_cast<float>(angle_inc);
      scan->range_max = static_cast<float>(max_range);
      scan->ranges.assign(static_cast<size_t>(num_rays), static_cast<float>(max_range));
      scan->valid.assign(static_cast<size_t>(num_rays), false);
      scan_pub_->publish(std::move(scan));

      cv::buildOpticalFlowPyramid(curr_gray_buf_, prev_pyr_, kFlowWin, kMaxLevel, true);
      std::swap(prev_gray_buf_, curr_gray_buf_);
      last_stamp_ = stamp;
      return;
    }

    // Build next pyramid once & reuse prev_pyr_ from prior frame (zero-alloc swap)
    cv::buildOpticalFlowPyramid(curr_gray_buf_, next_pyr_, kFlowWin, kMaxLevel, true);
    next_pts_buf_.clear();
    status_buf_.clear();
    err_buf_.clear();
    cv::calcOpticalFlowPyrLK(
      prev_pyr_, next_pyr_, prev_pts_buf_, next_pts_buf_, status_buf_, err_buf_,
      kFlowWin, kMaxLevel);

    const bool has_cam = cam_model_.initialized() && cam_model_.fx() > 1.0;
    const double fx = has_cam ? cam_model_.fx() : (320.0 / (2.0 * std::tan(hfov * 0.5)));
    const double fy = has_cam ? cam_model_.fy() : fx;
    const double cx = has_cam ? cam_model_.cx() : 160.0;
    const double cy = has_cam ? cam_model_.cy() : 120.0;

    // ROS camera optical rates from body FLU IMU rates:
    // optical X = -Y_flu, optical Y = -Z_flu, optical Z = +X_flu
    const double omega_x = -gyro_y_;
    const double omega_y = -gyro_z_;
    const double omega_z = gyro_x_;

    // Dynamic Focus of Expansion shifted by lateral/vertical velocity when moving forward
    const double foe_x = (v_fwd_ > 0.35)
      ? std::clamp(cx - fx * (v_left_ / v_fwd_), 40.0, 280.0)
      : cx;
    const double foe_y = (v_fwd_ > 0.35)
      ? std::clamp(cy - fy * (v_up_ / v_fwd_), 40.0, 200.0)
      : cy;

    bin_divs_buf_.resize(static_cast<size_t>(num_rays));
    for (auto & b : bin_divs_buf_) {
      b.clear();
    }
    left_div_.clear();
    center_div_.clear();
    right_div_.clear();
    left_mag_.clear();
    right_mag_.clear();
    ground_divs_.clear();
    ground_expected_divs_.clear();
    const double active_agl = std::max(0.5, has_agl_ ? agl_m_ : (has_odom_pos_ ? prev_oz_ : 2.0));

    for (size_t i = 0; i < prev_pts_buf_.size(); ++i) {
      if (!status_buf_[i] || err_buf_[i] > 16.0f) {
        continue;
      }
      const double xp = prev_pts_buf_[i].x - cx;
      const double yp = prev_pts_buf_[i].y - cy;

      // Exact pinhole 3-axis rotational optical flow
      const double u_rot = ((xp * yp / fx) * omega_x - (fx + (xp * xp) / fx) * omega_y + yp * omega_z) * dt;
      const double v_rot = ((fy + (yp * yp) / fy) * omega_x - (xp * yp / fy) * omega_y - xp * omega_z) * dt;

      const double du = (next_pts_buf_[i].x - prev_pts_buf_[i].x) - u_rot;
      const double dv = (next_pts_buf_[i].y - prev_pts_buf_[i].y) - v_rot;
      const double mag = std::hypot(du, dv) / dt;

      const double rx = prev_pts_buf_[i].x - foe_x;
      const double ry = prev_pts_buf_[i].y - foe_y;
      const double r2 = rx * rx + ry * ry;
      if (r2 < 324.0) {  // ignore near-FOE singularity (< 18 px)
        continue;
      }
      const double div = (du * rx + dv * ry) / (r2 * dt);  // 1 / TTC (s^-1)

      if (prev_pts_buf_[i].x < 106.0f) {
        left_mag_.push_back(mag);
        if (div > 0.0) left_div_.push_back(div);
      } else if (prev_pts_buf_[i].x > 214.0f) {
        right_mag_.push_back(mag);
        if (div > 0.0) right_div_.push_back(div);
      } else {
        if (div > 0.0) center_div_.push_back(div);
      }

      // Focus ray pseudo-scan on the obstacle horizon band (vertical rows 45..195)
      if (prev_pts_buf_[i].y >= 45.0f && prev_pts_buf_[i].y <= 195.0f) {
        const double azimuth = std::atan((cx - prev_pts_buf_[i].x) / fx);  // +left, -right
        const int bin = static_cast<int>(std::floor((azimuth - angle_min) / angle_inc));
        if (bin >= 0 && bin < num_rays) {
          bin_divs_buf_[static_cast<size_t>(bin)].push_back(div);
        }
      }
      // Track lower-FOV ground strip [0.65H..0.92H] to anticipate rising hills ahead
      if (prev_pts_buf_[i].y >= 156.0f && prev_pts_buf_[i].y <= 220.0f && yp > 8.0) {
        ground_divs_.push_back(div);
        const double expected_flat = (v_fwd_ > 0.25) ?
          (v_fwd_ * yp / (active_agl * fy)) : 0.0;
        ground_expected_divs_.push_back(expected_flat);
      }
    }

    auto div_to_ttc = [](std::vector<double> & divs) {
      if (divs.size() < 4) return 20.0;
      const double d = median_of(divs, 0.0);
      return (d > 0.05) ? std::clamp(1.0 / d, 0.2, 20.0) : 20.0;
    };

    const double l_ttc = div_to_ttc(left_div_);
    const double c_ttc = div_to_ttc(center_div_);
    const double r_ttc = div_to_ttc(right_div_);

    const double l_flow = median_of(left_mag_, 0.0);
    const double r_flow = median_of(right_mag_, 0.0);
    const double flow_sum = l_flow + r_flow;
    const double steer_bias = (flow_sum > 8.0)
      ? std::clamp((r_flow - l_flow) / flow_sum, -1.0, 1.0)
      : 0.0;

    const double ttc_warn = this->get_parameter("ttc_warning_sec").as_double();
    const bool attitude_steady =
      (std::abs(gyro_z_) < 0.60) && (std::abs(gyro_x_) < 0.28) && (std::abs(gyro_y_) < 0.28);
    const bool forward_moving = (v_fwd_ > 0.25);
    const bool looming = forward_moving && attitude_steady && (c_ttc < ttc_warn);
    const double dist_est = (forward_moving && attitude_steady && c_ttc < 10.0)
      ? std::clamp(v_fwd_ * c_ttc, 0.4, 12.0)
      : 12.0;

    auto out = std::make_unique<drone_interfaces::msg::FlowStatus>();
    out->left_ttc = static_cast<float>(l_ttc);
    out->center_ttc = static_cast<float>(c_ttc);
    out->right_ttc = static_cast<float>(r_ttc);
    out->steer_bias = static_cast<float>(steer_bias);
    out->center_distance_est = static_cast<float>(dist_est);
    out->obstacle_looming = looming;
    out->texture_dropout = texture_dropout;
    out->stamp = stamp;
    flow_pub_->publish(std::move(out));

    const auto front_slope = FrontFlowSlopeAnalyzer::analyze(
      ground_divs_, ground_expected_divs_, forward_moving, attitude_steady);
    auto cue = std::make_unique<geometry_msgs::msg::Vector3Stamped>();
    cue->header.stamp = stamp;
    cue->header.frame_id = "base_link";
    cue->vector.x = front_slope.ahead_pitch_rad;
    cue->vector.y = front_slope.floor_ttc_s;
    cue->vector.z = front_slope.confidence;
    terrain_cue_pub_->publish(std::move(cue));

    // Publish 24-ray motion-stereo scan requiring >=4 consistent corners & low IQR spread
    auto scan = std::make_unique<drone_interfaces::msg::MonoScan>();
    scan->header.stamp = stamp;
    scan->header.frame_id = "base_link";
    scan->angle_min = static_cast<float>(angle_min);
    scan->angle_increment = static_cast<float>(angle_inc);
    scan->range_max = static_cast<float>(max_range);
    scan->ranges.assign(static_cast<size_t>(num_rays), static_cast<float>(max_range));
    scan->valid.assign(static_cast<size_t>(num_rays), false);
    scan->terrain_pitch_rad = static_cast<float>(front_slope.ahead_pitch_rad);

    if (v_fwd_ > 0.30 && attitude_steady) {
      for (int k = 0; k < num_rays; ++k) {
        auto & bd = bin_divs_buf_[static_cast<size_t>(k)];
        if (bd.size() < 4) {
          continue;
        }
        std::sort(bd.begin(), bd.end());
        const double q25 = bd[bd.size() / 4];
        const double med_div = bd[bd.size() / 2];
        const double q75 = bd[(3 * bd.size()) / 4];
        if ((q75 - q25) > (0.45 * std::abs(med_div) + 0.35)) {
          continue;  // High variance/aliasing in this column; skip noisy pseudo-range
        }
        scan->valid[static_cast<size_t>(k)] = true;
        if (med_div > 0.20) {
          scan->ranges[static_cast<size_t>(k)] = static_cast<float>(
            std::clamp(v_fwd_ / med_div, 0.4, max_range));
        } else {
          scan->ranges[static_cast<size_t>(k)] = static_cast<float>(max_range);
        }
      }
    }
    scan_pub_->publish(std::move(scan));

    std::swap(prev_gray_buf_, curr_gray_buf_);
    std::swap(prev_pyr_, next_pyr_);
    last_stamp_ = stamp;
  }

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr cam_info_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<drone_interfaces::msg::TerrainStatus>::SharedPtr terrain_sub_;
  rclcpp::Publisher<drone_interfaces::msg::FlowStatus>::SharedPtr flow_pub_;
  rclcpp::Publisher<drone_interfaces::msg::MonoScan>::SharedPtr scan_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr terrain_cue_pub_;
  double agl_m_ = 2.0;
  bool has_agl_ = false;

  cv::Mat prev_gray_buf_;
  cv::Mat curr_gray_buf_;
  cv::Mat lap_buf_;
  std::vector<cv::Mat> prev_pyr_;
  std::vector<cv::Mat> next_pyr_;
  std::vector<cv::Point2f> prev_pts_buf_;
  std::vector<cv::Point2f> next_pts_buf_;
  std::vector<uchar> status_buf_;
  std::vector<float> err_buf_;
  std::vector<std::vector<double>> bin_divs_buf_;
  std::vector<double> left_div_, center_div_, right_div_;
  std::vector<double> left_mag_, right_mag_;
  std::vector<double> ground_divs_, ground_expected_divs_;
  rclcpp::Time last_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_odom_stamp_{0, 0, RCL_ROS_TIME};
  double gyro_x_ = 0.0;
  double gyro_y_ = 0.0;
  double gyro_z_ = 0.0;
  double pitch_rad_ = 0.0;
  double v_fwd_ = 0.0;
  double v_left_ = 0.0;
  double v_up_ = 0.0;
  double prev_ox_ = 0.0;
  double prev_oy_ = 0.0;
  double prev_oz_ = 0.0;
  double prev_yaw_ = 0.0;
  bool has_imu_ = false;
  bool has_odom_pos_ = false;
  image_geometry::PinholeCameraModel cam_model_;
};

}  // namespace vision_pkg

RCLCPP_COMPONENTS_REGISTER_NODE(vision_pkg::FrontFlowNode)
