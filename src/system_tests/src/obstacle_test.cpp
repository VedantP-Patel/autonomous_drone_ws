#include <chrono>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "drone_interfaces/msg/detection.hpp"
#include "drone_interfaces/msg/detections.hpp"

using namespace std::chrono_literals;

class ObstacleTest : public rclcpp::Node {
public:
  ObstacleTest() : Node("obstacle_test"), start_time_(this->now()) {
    det_pub_ = this->create_publisher<drone_interfaces::msg::Detections>("/detections", 10);

    obstacle_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      "/obstacle_detected", 10, [this](const std_msgs::msg::Bool & msg) {
        if (msg.data && !saw_obstacle_) {
          saw_obstacle_ = true;
          RCLCPP_INFO(this->get_logger(), "[PASS] /obstacle_detected = true");
        } else if (!msg.data && saw_obstacle_ && !saw_clear_) {
          saw_clear_ = true;
          RCLCPP_INFO(this->get_logger(), "[PASS] /obstacle_detected cleared = false");
        }
      });

    behavior_sub_ = this->create_subscription<std_msgs::msg::String>(
      "/behavior_command", 10, [this](const std_msgs::msg::String & msg) {
        if ((msg.data == "AVOID_LEFT" || msg.data == "AVOID_RIGHT") && !saw_avoid_behavior_) {
          saw_avoid_behavior_ = true;
          RCLCPP_INFO(this->get_logger(), "[PASS] BehaviorManager selected %s", msg.data.c_str());
        }
      });

    timer_ = this->create_wall_timer(200ms, [this]() {
      const double elapsed = (this->now() - start_time_).seconds();
      drone_interfaces::msg::Detections msg;

      // Publish approaching person from t=1s to t=6s, then clear
      if (elapsed >= 1.0 && elapsed <= 6.0) {
        drone_interfaces::msg::Detection det;
        det.label = "person";
        det.confidence = 0.95f;
        det.x = 350;
        det.y = 120;
        det.width = 120;
        det.height = 240;
        msg.detections.push_back(det);
      }

      det_pub_->publish(msg);
    });

    RCLCPP_INFO(this->get_logger(), "ObstacleTest running: injecting synthetic person detection on /detections");
  }

private:
  rclcpp::Publisher<drone_interfaces::msg::Detections>::SharedPtr det_pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr obstacle_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr behavior_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Time start_time_;
  bool saw_obstacle_ = false;
  bool saw_clear_ = false;
  bool saw_avoid_behavior_ = false;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ObstacleTest>());
  rclcpp::shutdown();
  return 0;
}
