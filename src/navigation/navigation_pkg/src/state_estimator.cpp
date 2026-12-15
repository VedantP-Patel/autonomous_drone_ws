#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "angles/angles.h"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "tf2/LinearMath/Matrix3x3.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

using namespace std::chrono_literals;

namespace navigation_pkg {

class StateEstimator : public rclcpp::Node {
public:
  explicit StateEstimator(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("state_estimator", options) {
    this->declare_parameter("vo_vel_alpha", 0.3);

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", rclcpp::SensorDataQoS(), [this](const nav_msgs::msg::Odometry & msg) {
        x_ = msg.pose.pose.position.x;
        y_ = msg.pose.pose.position.y;
        z_ = msg.pose.pose.position.z;
        vx_ = msg.twist.twist.linear.x;
        vy_ = msg.twist.twist.linear.y;
        vz_ = msg.twist.twist.linear.z;

        tf2::Quaternion q;
        tf2::fromMsg(msg.pose.pose.orientation, q);
        tf2::Matrix3x3(q).getRPY(roll_, pitch_, yaw_);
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
        tf2::Quaternion q;
        tf2::fromMsg(msg.orientation, q);
        double raw_yaw = 0.0;
        tf2::Matrix3x3(q).getRPY(imu_roll_, imu_pitch_, raw_yaw);
        if (!has_imu_ && has_odom_) {
          imu_yaw_offset_ = angles::shortest_angular_distance(raw_yaw, yaw_);
        }
        imu_yaw_ = angles::normalize_angle(raw_yaw + imu_yaw_offset_);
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

    tf2::Quaternion q_out;
    q_out.setRPY(active_roll, active_pitch, active_yaw);

    nav_msgs::msg::Odometry out;
    out.header.stamp = this->now();
    out.header.frame_id = "odom";
    out.child_frame_id = "base_link";
    out.pose.pose.position.x = x_;
    out.pose.pose.position.y = y_;
    out.pose.pose.position.z = z_;
    out.pose.pose.orientation = tf2::toMsg(q_out);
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

}  // namespace navigation_pkg

RCLCPP_COMPONENTS_REGISTER_NODE(navigation_pkg::StateEstimator)
