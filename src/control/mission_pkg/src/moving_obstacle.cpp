#include <chrono>
#include <cmath>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "sensor_msgs/msg/battery_state.hpp"

using namespace std::chrono_literals;

// Drives Gazebo moving_person actor and provides simulated /battery telemetry
// (no longer injects hardcoded oracle detections into /tracked_objects_enriched).
class MovingObstacle : public rclcpp::Node {
public:
  MovingObstacle() : Node("moving_obstacle"), start_time_(this->now()) {
    this->declare_parameter("publish_battery", true);
    this->declare_parameter("initial_battery", 0.95);

    vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/moving_person_cmd_vel", 10);
    bat_pub_ = this->create_publisher<sensor_msgs::msg::BatteryState>("/battery", 10);
    battery_level_ = this->get_parameter("initial_battery").as_double();

    timer_ = this->create_timer(100ms, std::bind(&MovingObstacle::step, this));
    RCLCPP_INFO(this->get_logger(), "Gazebo actor & simulated battery driver started (no oracle cheating)");
  }

private:
  void step() {
    const double t = (this->now() - start_time_).seconds();
    const double phase = std::fmod(t, 8.0);
    const double vy = (phase < 4.0) ? 0.8 : -0.8;

    geometry_msgs::msg::Twist cmd;
    cmd.linear.y = vy;
    vel_pub_->publish(cmd);

    if (this->get_parameter("publish_battery").as_bool()) {
      battery_level_ = std::max(0.35, battery_level_ - 0.0001);
      sensor_msgs::msg::BatteryState bat;
      bat.header.stamp = this->now();
      bat.percentage = static_cast<float>(battery_level_);
      bat.voltage = static_cast<float>(14.0 + 2.8 * battery_level_);
      bat_pub_->publish(bat);
    }
  }

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr vel_pub_;
  rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr bat_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Time start_time_;
  double battery_level_ = 0.95;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MovingObstacle>());
  rclcpp::shutdown();
  return 0;
}
