#include <chrono>
#include <memory>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "drone_interfaces/msg/mission_state.hpp"

using namespace std::chrono_literals;

class BatteryTest : public rclcpp::Node {
public:
  BatteryTest() : Node("battery_test"), start_time_(this->now()) {
    this->declare_parameter("timeout_sec", 14.0);
    battery_pub_ = this->create_publisher<sensor_msgs::msg::BatteryState>("/battery", 10);
    cmd_sub_ = this->create_subscription<geometry_msgs::msg::TwistStamped>(
      "/cmd_vel", 10, [this](const geometry_msgs::msg::TwistStamped & msg) {
        if (msg.twist.linear.z < -0.1 && !saw_descent_) {
          saw_descent_ = true;
          RCLCPP_INFO(this->get_logger(), "[PASS] Critical battery descent observed (vz=%.2f)", msg.twist.linear.z);
        }
      });

    state_sub_ = this->create_subscription<drone_interfaces::msg::MissionState>(
      "/mission_state", 10, [this](const drone_interfaces::msg::MissionState & msg) {
        if (msg.state == "RETURN_HOME" && !saw_rtl_) {
          saw_rtl_ = true;
          RCLCPP_INFO(this->get_logger(), "[PASS] Low battery triggered RETURN_HOME");
        }
      });

    timer_ = this->create_timer(200ms, [this]() {
      const double elapsed = (this->now() - start_time_).seconds();
      sensor_msgs::msg::BatteryState bat;
      if (elapsed < 2.0) {
        bat.percentage = 0.80f;
      } else if (elapsed < 6.0) {
        bat.percentage = 0.25f;
      } else {
        bat.percentage = 0.10f;
      }
      battery_pub_->publish(bat);

      if (saw_rtl_ && saw_descent_) {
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
  rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr battery_pub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_sub_;
  rclcpp::Subscription<drone_interfaces::msg::MissionState>::SharedPtr state_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Time start_time_;
  bool saw_rtl_ = false;
  bool saw_descent_ = false;
  bool finished_ = false;
  bool passed_ = false;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<BatteryTest>();
  while (rclcpp::ok() && !node->is_finished()) {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(20ms);
  }
  const int code = node->did_pass() ? 0 : 1;
  rclcpp::shutdown();
  return code;
}
