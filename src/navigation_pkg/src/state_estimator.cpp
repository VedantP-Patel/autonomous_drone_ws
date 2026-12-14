#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/imu.hpp"

using namespace std::chrono_literals;

namespace {
double normalize_angle(double a) {
  constexpr double kPi = 3.14159265358979323846;
  while (a > kPi) a -= 2.0 * kPi;
  while (a < -kPi) a += 2.0 * kPi;
  return a;
}
}  // namespace

class StateEstimator : public rclcpp::Node {
public:
  StateEstimator() : Node("state_estimator") {
    this->declare_parameter("vo_vel_alpha", 0.3);

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", rclcpp::SensorDataQoS(), [this](const nav_msgs::msg::Odometry & msg) {
        x_ = msg.pose.pose.position.x;
        y_ = msg.pose.pose.position.y;
        z_ = msg.pose.pose.position.z;
        vx_ = msg.twist.twist.linear.x;
        vy_ = msg.twist.twist.linear.y;
        vz_ = msg.twist.twist.linear.z;

        const auto & q = msg.pose.pose.orientation;
        roll_ = std::atan2(
          2.0 * (q.w * q.x + q.y * q.z),
          1.0 - 2.0 * (q.x * q.x + q.y * q.y));
        const double sinp = 2.0 * (q.w * q.y - q.z * q.x);
        pitch_ = (std::abs(sinp) >= 1.0)
          ? std::copysign(1.5707963267948966, sinp)
          : std::asin(sinp);
        yaw_ = std::atan2(
          2.0 * (q.w * q.z + q.x * q.y),
          1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        has_odom_ = true;
      });

    vo_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/visual_odom", 10, [this](const nav_msgs::msg::Odometry & msg) {
        const double alpha = std::clamp(this->get_parameter("vo_vel_alpha").as_double(), 0.0, 1.0);
        if (has_odom_) {
          // Fuse horizontal velocity aid from downward optical flow without overriding global position
          vx_ = (1.0 - alpha) * vx_ + alpha * msg.twist.twist.linear.x;
          vy_ = (1.0 - alpha) * vy_ + alpha * msg.twist.twist.linear.y;
        }
      });

    imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
      "/imu/data", rclcpp::SensorDataQoS(), [this](const sensor_msgs::msg::Imu & msg) {
        const auto & q = msg.orientation;
        imu_roll_ = std::atan2(
          2.0 * (q.w * q.x + q.y * q.z),
          1.0 - 2.0 * (q.x * q.x + q.y * q.y));
        const double sinp = 2.0 * (q.w * q.y - q.z * q.x);
        imu_pitch_ = (std::abs(sinp) >= 1.0)
          ? std::copysign(1.5707963267948966, sinp)
          : std::asin(sinp);
        const double raw_yaw = std::atan2(
          2.0 * (q.w * q.z + q.x * q.y),
          1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        if (!has_imu_ && has_odom_) {
          imu_yaw_offset_ = normalize_angle(yaw_ - raw_yaw);
        }
        imu_yaw_ = normalize_angle(raw_yaw + imu_yaw_offset_);
        has_imu_ = true;
      });

    local_pose_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/local_pose", 10);
    timer_ = this->create_timer(20ms, std::bind(&StateEstimator::publish_state, this));

    RCLCPP_INFO(this->get_logger(), "StateEstimator started, publishing fused /local_pose at 50 Hz");
  }

private:
  void publish_state() {
    if (!has_odom_) {
      return;
    }

    const double active_roll = has_imu_ ? imu_roll_ : roll_;
    const double active_pitch = has_imu_ ? imu_pitch_ : pitch_;
    const double active_yaw = has_imu_ ? imu_yaw_ : yaw_;

    const double cy = std::cos(active_yaw * 0.5), sy = std::sin(active_yaw * 0.5);
    const double cp = std::cos(active_pitch * 0.5), sp = std::sin(active_pitch * 0.5);
    const double cr = std::cos(active_roll * 0.5), sr = std::sin(active_roll * 0.5);

    nav_msgs::msg::Odometry out;
    out.header.stamp = this->now();
    out.header.frame_id = "odom";
    out.child_frame_id = "base_link";
    out.pose.pose.position.x = x_;
    out.pose.pose.position.y = y_;
    out.pose.pose.position.z = z_;
    out.pose.pose.orientation.w = cr * cp * cy + sr * sp * sy;
    out.pose.pose.orientation.x = sr * cp * cy - cr * sp * sy;
    out.pose.pose.orientation.y = cr * sp * cy + sr * cp * sy;
    out.pose.pose.orientation.z = cr * cp * sy - sr * sp * cy;
    out.twist.twist.linear.x = vx_;
    out.twist.twist.linear.y = vy_;
    out.twist.twist.linear.z = vz_;

    local_pose_pub_->publish(out);
  }

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr vo_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr local_pose_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  double x_ = 0.0, y_ = 0.0, z_ = 0.0;
  double vx_ = 0.0, vy_ = 0.0, vz_ = 0.0;
  double roll_ = 0.0, pitch_ = 0.0, yaw_ = 0.0;
  double imu_roll_ = 0.0, imu_pitch_ = 0.0, imu_yaw_ = 0.0, imu_yaw_offset_ = 0.0;
  bool has_odom_ = false;
  bool has_imu_ = false;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<StateEstimator>());
  rclcpp::shutdown();
  return 0;
}
