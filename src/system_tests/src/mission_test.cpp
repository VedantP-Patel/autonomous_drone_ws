#include <chrono>
#include <functional>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "sensor_msgs/msg/battery_state.hpp"

using namespace std::chrono_literals;

class MissionTest : public rclcpp::Node {
public:
  MissionTest() : Node("mission_test") {
    battery_pub_ = this->create_publisher<sensor_msgs::msg::BatteryState>("/battery", 10);
    cmd_sub_ = this->create_subscription<geometry_msgs::msg::TwistStamped>(
      "/cmd_vel", 10, [this](const geometry_msgs::msg::TwistStamped & msg) {
        if (msg.twist.linear.z > 0.1 && !saw_takeoff_) {
          saw_takeoff_ = true;
          RCLCPP_INFO(this->get_logger(), "[PASS] Takeoff velocity observed (vz=%.2f)", msg.twist.linear.z);
        }
        if ((msg.twist.linear.x > 0.1 || msg.twist.linear.y > 0.1) && !saw_waypoint_) {
          saw_waypoint_ = true;
          RCLCPP_INFO(this->get_logger(), "[PASS] Waypoint flight velocity observed (vx=%.2f, vy=%.2f)",
            msg.twist.linear.x, msg.twist.linear.y);
        }
      });

    timer_ = this->create_wall_timer(200ms, [this]() {
      sensor_msgs::msg::BatteryState bat;
      bat.percentage = 1.0f;
      battery_pub_->publish(bat);
    });

    RCLCPP_INFO(this->get_logger(), "MissionTest running: publishing healthy battery (100%%) and monitoring /cmd_vel");
  }

private:
  rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr battery_pub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  bool saw_takeoff_ = false;
  bool saw_waypoint_ = false;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MissionTest>());
  rclcpp::shutdown();
  return 0;
}
