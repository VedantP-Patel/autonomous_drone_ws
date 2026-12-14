#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <vector>

#include "cv_bridge/cv_bridge.hpp"
#include "opencv2/imgproc.hpp"
#include "opencv2/video/tracking.hpp"
#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "drone_interfaces/msg/flow_status.hpp"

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

class FrontFlowNode : public rclcpp::Node {
public:
  FrontFlowNode() : Node("front_flow_node") {
    this->declare_parameter("image_topic", "/camera/front/image_raw");
    this->declare_parameter("hfov_rad", 1.047);
    this->declare_parameter("ttc_warning_sec", 2.2);
    this->declare_parameter("max_corners", 90);

    auto sensor_qos = rclcpp::SensorDataQoS();
    const std::string topic = this->get_parameter("image_topic").as_string();

    image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
      topic, sensor_qos,
      std::bind(&FrontFlowNode::image_callback, this, std::placeholders::_1));

    imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
      "/imu/data", sensor_qos, [this](const sensor_msgs::msg::Imu & msg) {
        gyro_y_ = msg.angular_velocity.y;
        gyro_z_ = msg.angular_velocity.z;
        has_imu_ = true;
      });

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", sensor_qos, [this](const nav_msgs::msg::Odometry & msg) {
        const auto & q = msg.pose.pose.orientation;
        const double yaw = std::atan2(
          2.0 * (q.w * q.z + q.x * q.y),
          1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        const double vx_w = msg.twist.twist.linear.x;
        const double vy_w = msg.twist.twist.linear.y;
        // Project world velocity into body forward speed, fallback using position delta
        const rclcpp::Time stamp(msg.header.stamp);
        if (has_odom_pos_) {
          const double dt = (stamp - last_odom_stamp_).seconds();
          if (dt > 0.005 && dt < 1.0) {
            const double dx = msg.pose.pose.position.x - prev_ox_;
            const double dy = msg.pose.pose.position.y - prev_oy_;
            const double fwd_fd = (dx * std::cos(yaw) + dy * std::sin(yaw)) / dt;
            const double fwd_tw = vx_w * std::cos(yaw) + vy_w * std::sin(yaw);
            forward_speed_ = (std::abs(fwd_tw) > 0.01) ? fwd_tw : fwd_fd;
            if (!has_imu_) {
              double dyaw = yaw - prev_yaw_;
              while (dyaw > 3.141592653589793) dyaw -= 2.0 * 3.141592653589793;
              while (dyaw < -3.141592653589793) dyaw += 2.0 * 3.141592653589793;
              gyro_z_ = dyaw / dt;
            }
          }
        }
        prev_ox_ = msg.pose.pose.position.x;
        prev_oy_ = msg.pose.pose.position.y;
        prev_yaw_ = yaw;
        last_odom_stamp_ = stamp;
        has_odom_pos_ = true;
      });

    flow_pub_ = this->create_publisher<drone_interfaces::msg::FlowStatus>("/flow_status", 10);
    RCLCPP_INFO(this->get_logger(), "FrontFlowNode started (320x240 PyrLK TTC & flow balance) on %s", topic.c_str());
  }

private:
  void image_callback(const sensor_msgs::msg::Image::SharedPtr msg) {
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

    cv::Mat gray;
    if (cv_ptr->image.cols != 320 || cv_ptr->image.rows != 240) {
      cv::resize(cv_ptr->image, gray, cv::Size(320, 240), 0, 0, cv::INTER_AREA);
    } else {
      gray = cv_ptr->image;
    }

    const rclcpp::Time stamp = (msg->header.stamp.sec == 0 && msg->header.stamp.nanosec == 0)
      ? this->now()
      : rclcpp::Time(msg->header.stamp);

    if (prev_gray_.empty()) {
      prev_gray_ = gray.clone();
      last_stamp_ = stamp;
      return;
    }

    const double dt = (stamp - last_stamp_).seconds();
    if (dt < 0.015) {
      return;  // Cap at ~60 Hz so inter-frame displacement is measurable
    }

    const int max_corners = std::clamp(static_cast<int>(this->get_parameter("max_corners").as_int()), 20, 200);
    std::vector<cv::Point2f> prev_pts;
    cv::goodFeaturesToTrack(prev_gray_, prev_pts, max_corners, 0.01, 12.0);
    if (prev_pts.size() < 8) {
      prev_gray_ = gray.clone();
      last_stamp_ = stamp;
      return;
    }

    std::vector<cv::Point2f> next_pts;
    std::vector<uchar> status;
    std::vector<float> err;
    cv::calcOpticalFlowPyrLK(
      prev_gray_, gray, prev_pts, next_pts, status, err,
      cv::Size(19, 19), 3);

    const double hfov = this->get_parameter("hfov_rad").as_double();
    const double fx = 320.0 / (2.0 * std::tan(hfov * 0.5));
    const double fy = fx;
    const double du_rot = -gyro_z_ * fx * dt;
    const double dv_rot = gyro_y_ * fy * dt;

    std::vector<double> left_div, center_div, right_div;
    std::vector<double> left_mag, right_mag;

    constexpr double cx = 160.0;
    constexpr double cy = 120.0;

    for (size_t i = 0; i < prev_pts.size(); ++i) {
      if (!status[i] || err[i] > 18.0f) {
        continue;
      }
      const double rx = prev_pts[i].x - cx;
      const double ry = prev_pts[i].y - cy;
      const double r2 = rx * rx + ry * ry;
      if (r2 < 144.0) {
        continue;
      }
      const double du = (next_pts[i].x - prev_pts[i].x) - du_rot;
      const double dv = (next_pts[i].y - prev_pts[i].y) - dv_rot;
      const double mag = std::hypot(du, dv) / dt;
      const double div = (du * rx + dv * ry) / (r2 * dt);  // 1 / TTC (s^-1)

      if (prev_pts[i].x < 106.0f) {
        left_mag.push_back(mag);
        if (div > 0.0) left_div.push_back(div);
      } else if (prev_pts[i].x > 214.0f) {
        right_mag.push_back(mag);
        if (div > 0.0) right_div.push_back(div);
      } else {
        if (div > 0.0) center_div.push_back(div);
      }
    }

    auto div_to_ttc = [](std::vector<double> & divs) {
      if (divs.size() < 3) return 20.0;
      const double d = median_of(divs, 0.0);
      return (d > 0.05) ? std::clamp(1.0 / d, 0.2, 20.0) : 20.0;
    };

    const double l_ttc = div_to_ttc(left_div);
    const double c_ttc = div_to_ttc(center_div);
    const double r_ttc = div_to_ttc(right_div);

    const double l_flow = median_of(left_mag, 0.0);
    const double r_flow = median_of(right_mag, 0.0);
    const double flow_sum = l_flow + r_flow;
    const double steer_bias = (flow_sum > 8.0)
      ? std::clamp((r_flow - l_flow) / flow_sum, -1.0, 1.0)
      : 0.0;

    const double ttc_warn = this->get_parameter("ttc_warning_sec").as_double();
    const bool looming = (forward_speed_ > 0.15) && (c_ttc < ttc_warn);
    const double dist_est = (forward_speed_ > 0.15 && c_ttc < 10.0)
      ? std::clamp(forward_speed_ * c_ttc, 0.5, 12.0)
      : 12.0;

    drone_interfaces::msg::FlowStatus out;
    out.left_ttc = static_cast<float>(l_ttc);
    out.center_ttc = static_cast<float>(c_ttc);
    out.right_ttc = static_cast<float>(r_ttc);
    out.steer_bias = static_cast<float>(steer_bias);
    out.center_distance_est = static_cast<float>(dist_est);
    out.obstacle_looming = looming;
    out.stamp = stamp;
    flow_pub_->publish(out);

    prev_gray_ = gray.clone();
    last_stamp_ = stamp;
  }

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<drone_interfaces::msg::FlowStatus>::SharedPtr flow_pub_;

  cv::Mat prev_gray_;
  rclcpp::Time last_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_odom_stamp_{0, 0, RCL_ROS_TIME};
  double gyro_y_ = 0.0;
  double gyro_z_ = 0.0;
  double forward_speed_ = 0.0;
  double prev_ox_ = 0.0;
  double prev_oy_ = 0.0;
  double prev_yaw_ = 0.0;
  bool has_imu_ = false;
  bool has_odom_pos_ = false;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FrontFlowNode>());
  rclcpp::shutdown();
  return 0;
}
