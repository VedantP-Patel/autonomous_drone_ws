#include <chrono>
#include <cmath>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"

using namespace std::chrono_literals;

class FailsafeTest : public rclcpp::Node {
public:
  FailsafeTest() : Node("failsafe_test"), start_time_(this->now()) {
    odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
    cmd_sub_ = this->create_subscription<geometry_msgs::msg::TwistStamped>(
      "/cmd_vel", 10, [this](const geometry_msgs::msg::TwistStamped & msg) {
        const double elapsed = (this->now() - start_time_).seconds();
        if (elapsed > 2.5 && elapsed < 5.0 &&
            std::abs(msg.twist.linear.x) < 1e-3 &&
            std::abs(msg.twist.linear.y) < 1e-3 &&
            std::abs(msg.twist.linear.z) < 1e-3 &&
            !saw_freeze_hover_)
        {
          saw_freeze_hover_ = true;
          RCLCPP_INFO(this->get_logger(), "[PASS] Watchdog FREEZE/HOVER zero-velocity observed");
        }
        if (elapsed >= 5.5 && msg.twist.linear.z < -0.1 && !saw_emergency_land_) {
          saw_emergency_land_ = true;
          RCLCPP_INFO(this->get_logger(), "[PASS] Watchdog EMERGENCY_LAND descent observed (vz=%.2f)",
            msg.twist.linear.z);
        }
      });

    timer_ = this->create_wall_timer(50ms, [this]() {
      const double elapsed = (this->now() - start_time_).seconds();
      // Publish /odom for 2 seconds, then drop it to trigger FREEZE -> HOVER -> EMERGENCY_LAND
      if (elapsed <= 2.0) {
        nav_msgs::msg::Odometry odom;
        odom.header.stamp = this->now();
        odom.header.frame_id = "odom";
        odom.pose.pose.position.z = 2.0;
        odom.pose.pose.orientation.w = 1.0;
        odom_pub_->publish(odom);
      }
    });

    RCLCPP_INFO(this->get_logger(), "FailsafeTest running: publishing /odom for 2s then dropping it");
  }

private:
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Time start_time_;
  bool saw_freeze_hover_ = false;
  bool saw_emergency_land_ = false;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FailsafeTest>());
  rclcpp::shutdown();
  return 0;
}
