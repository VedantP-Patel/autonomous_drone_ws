#include <chrono>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "sensor_msgs/msg/battery_state.hpp"

using namespace std::chrono_literals;

class BatteryTest : public rclcpp::Node {
public:
  BatteryTest() : Node("battery_test"), start_time_(this->now()) {
    battery_pub_ = this->create_publisher<sensor_msgs::msg::BatteryState>("/battery", 10);
    cmd_sub_ = this->create_subscription<geometry_msgs::msg::TwistStamped>(
      "/cmd_vel", 10, [this](const geometry_msgs::msg::TwistStamped & msg) {
        if (msg.twist.linear.z < -0.1 && !saw_descent_) {
          saw_descent_ = true;
          RCLCPP_INFO(this->get_logger(), "[PASS] Critical battery descent observed (vz=%.2f)", msg.twist.linear.z);
        }
      });

    timer_ = this->create_wall_timer(200ms, [this]() {
      const double elapsed = (this->now() - start_time_).seconds();
      sensor_msgs::msg::BatteryState bat;

      if (elapsed < 3.0) {
        bat.percentage = 0.80f;  // Healthy
      } else if (elapsed < 8.0) {
        bat.percentage = 0.25f;  // < 30% -> RETURN_HOME
      } else {
        bat.percentage = 0.10f;  // < 15% -> LAND
      }

      battery_pub_->publish(bat);
    });

    RCLCPP_INFO(this->get_logger(), "BatteryTest running: 80%% -> 25%% (RTL) -> 10%% (LAND)");
  }

private:
  rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr battery_pub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Time start_time_;
  bool saw_descent_ = false;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<BatteryTest>());
  rclcpp::shutdown();
  return 0;
}
