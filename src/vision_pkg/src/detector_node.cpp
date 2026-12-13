#include <chrono>
#include <functional>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "drone_interfaces/msg/detections.hpp"

class DetectorNode : public rclcpp::Node {
public:
  DetectorNode() : Node("detector_node"), last_detection_time_(this->now()) {
    this->declare_parameter("detection_fps", 5.0);

    sub_ = this->create_subscription<sensor_msgs::msg::Image>(
      "/camera/image_raw", 10,
      std::bind(&DetectorNode::image_callback, this, std::placeholders::_1));

    pub_ = this->create_publisher<drone_interfaces::msg::Detections>("/detections", 10);

    RCLCPP_INFO(this->get_logger(), "DetectorNode started, listening on /camera/image_raw");
  }

private:
  void image_callback(const sensor_msgs::msg::Image::SharedPtr msg) {
    (void)msg;  // Placeholder until YOLO11n inference is wired in

    const double fps = this->get_parameter("detection_fps").as_double();
    const double min_period = (fps > 0.0) ? (1.0 / fps) : 0.2;
    const auto now = this->now();
    if ((now - last_detection_time_).seconds() < min_period) {
      return;
    }
    last_detection_time_ = now;

    auto detections_msg = drone_interfaces::msg::Detections();

    for (const auto & det : detections_msg.detections) {
      RCLCPP_INFO(
        this->get_logger(),
        "%s %.2f",
        det.label.c_str(),
        det.confidence);
    }

    pub_->publish(detections_msg);
  }

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_;
  rclcpp::Publisher<drone_interfaces::msg::Detections>::SharedPtr pub_;
  rclcpp::Time last_detection_time_;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DetectorNode>());
  rclcpp::shutdown();
  return 0;
}
