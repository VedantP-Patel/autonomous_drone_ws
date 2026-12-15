#include <chrono>
#include <cmath>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "sensor_msgs/msg/battery_state.hpp"

using namespace std::chrono_literals;

class MissionTest : public rclcpp::Node {
public:
  MissionTest() : Node("mission_test"), start_time_(this->now()) {
    this->declare_parameter("timeout_sec", 15.0);
    battery_pub_ = this->create_publisher<sensor_msgs::msg::BatteryState>("/battery", 10);
    cmd_sub_ = this->create_subscription<geometry_msgs::msg::TwistStamped>(
      "/cmd_vel", 10, [this](const geometry_msgs::msg::TwistStamped & msg) {
        if (msg.twist.linear.z > 0.1 && !saw_takeoff_) {
          saw_takeoff_ = true;
          RCLCPP_INFO(this->get_logger(), "[PASS] Takeoff velocity observed (vz=%.2f)", msg.twist.linear.z);
        }
        if (std::hypot(msg.twist.linear.x, msg.twist.linear.y) > 0.1 && !saw_waypoint_) {
          saw_waypoint_ = true;
          RCLCPP_INFO(this->get_logger(), "[PASS] Waypoint flight velocity observed (vx=%.2f, vy=%.2f)",
            msg.twist.linear.x, msg.twist.linear.y);
        }
      });

    timer_ = this->create_timer(200ms, [this]() {
      sensor_msgs::msg::BatteryState bat;
      bat.percentage = 1.0f;
      battery_pub_->publish(bat);

      if (saw_takeoff_ && saw_waypoint_) {
        finished_ = true;
        passed_ = true;
      } else if ((this->now() - start_time_).seconds() > this->get_parameter("timeout_sec").as_double()) {
        finished_ = true;
        passed_ = false;
      }
    });
  }

  bool is_finished() const { return finished_; }
  bool did_pass() const { return passed_; }

private:
  rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr battery_pub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Time start_time_;
  bool saw_takeoff_ = false;
  bool saw_waypoint_ = false;
  bool finished_ = false;
  bool passed_ = false;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<MissionTest>();
  while (rclcpp::ok() && !node->is_finished()) {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(20ms);
  }
  const int code = node->did_pass() ? 0 : 1;
  rclcpp::shutdown();
  return code;
}
