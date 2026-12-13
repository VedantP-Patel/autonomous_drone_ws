#include <functional>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "drone_interfaces/msg/detections.hpp"

class ObstacleManager : public rclcpp::Node {
public:
  ObstacleManager() : Node("obstacle_manager") {
    this->declare_parameter("min_confidence", 0.5);

    detections_sub_ = this->create_subscription<drone_interfaces::msg::Detections>(
      "/detections", 10,
      std::bind(&ObstacleManager::detections_callback, this, std::placeholders::_1));

    obstacle_pub_ = this->create_publisher<std_msgs::msg::Bool>("/obstacle_detected", 10);

    RCLCPP_INFO(this->get_logger(), "ObstacleManager started, listening on /detections");
  }

private:
  void detections_callback(const drone_interfaces::msg::Detections::SharedPtr msg) {
    const double min_confidence = this->get_parameter("min_confidence").as_double();
    obstacle_detected_ = false;

    for (const auto & detection : msg->detections) {
      if (detection.confidence < min_confidence) {
        continue;
      }
      if (detection.label == "person" ||
          detection.label == "car" ||
          detection.label == "bicycle")
      {
        obstacle_detected_ = true;
        RCLCPP_WARN_THROTTLE(
          this->get_logger(),
          *this->get_clock(),
          1000,
          "Obstacle detected: %s (conf: %.2f)",
          detection.label.c_str(),
          detection.confidence);
        break;
      }
    }

    auto out = std_msgs::msg::Bool();
    out.data = obstacle_detected_;
    obstacle_pub_->publish(out);
  }

  rclcpp::Subscription<drone_interfaces::msg::Detections>::SharedPtr detections_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr obstacle_pub_;
  bool obstacle_detected_ = false;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ObstacleManager>());
  rclcpp::shutdown();
  return 0;
}
