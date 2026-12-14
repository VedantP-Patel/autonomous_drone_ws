#include <chrono>
#include <cmath>
#include <memory>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"

using namespace std::chrono_literals;

class FailsafeTest : public rclcpp::Node {
public:
  FailsafeTest() : Node("failsafe_test"), start_time_(this->now()) {
    this->declare_parameter("timeout_sec", 10.0);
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
        if (elapsed >= 5.1 && msg.twist.linear.z < -0.1 && !saw_emergency_land_) {
          saw_emergency_land_ = true;
          RCLCPP_INFO(this->get_logger(), "[PASS] Watchdog EMERGENCY_LAND descent observed (vz=%.2f)",
            msg.twist.linear.z);
        }
      });

    timer_ = this->create_timer(50ms, [this]() {
      const double elapsed = (this->now() - start_time_).seconds();
      if (elapsed <= 2.0) {
        nav_msgs::msg::Odometry odom;
        odom.header.stamp = this->now();
        odom.header.frame_id = "odom";
        odom.pose.pose.position.z = 2.0;
        odom.pose.pose.orientation.w = 1.0;
        odom_pub_->publish(odom);
      }
      if (saw_freeze_hover_ && saw_emergency_land_) {
        finished_ = true;
        passed_ = true;
      } else if (elapsed > this->get_parameter("timeout_sec").as_double()) {
        finished_ = true;
        passed_ = false;
      }
    });
  }

  bool is_finished() const { return finished_; }
  bool did_pass() const { return passed_; }

private:
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Time start_time_;
  bool saw_freeze_hover_ = false;
  bool saw_emergency_land_ = false;
  bool finished_ = false;
  bool passed_ = false;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<FailsafeTest>();
  while (rclcpp::ok() && !node->is_finished()) {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(20ms);
  }
  const int code = node->did_pass() ? 0 : 1;
  rclcpp::shutdown();
  return code;
}
