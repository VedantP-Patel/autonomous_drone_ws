#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"

using namespace std::chrono_literals;

class CameraNode : public rclcpp::Node {
public:
  CameraNode() : Node("camera_node") {
    this->declare_parameter("width", 640);
    this->declare_parameter("height", 480);
    this->declare_parameter("frame_id", "camera_link");

    image_pub_ = this->create_publisher<sensor_msgs::msg::Image>("/camera/image_raw", 10);

    // ~30 Hz camera capture loop
    timer_ = this->create_wall_timer(33ms, std::bind(&CameraNode::capture_frame, this));

    RCLCPP_INFO(this->get_logger(), "CameraNode started, publishing on /camera/image_raw");
  }

private:
  void capture_frame() {
    const int width = this->get_parameter("width").as_int();
    const int height = this->get_parameter("height").as_int();

    auto msg = sensor_msgs::msg::Image();
    msg.header.stamp = this->now();
    msg.header.frame_id = this->get_parameter("frame_id").as_string();
    msg.height = static_cast<uint32_t>(height);
    msg.width = static_cast<uint32_t>(width);
    msg.encoding = "rgb8";
    msg.is_bigendian = false;
    msg.step = static_cast<uint32_t>(width * 3);
    msg.data.assign(static_cast<size_t>(width * height * 3), 0);

    image_pub_->publish(msg);
  }

  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CameraNode>());
  rclcpp::shutdown();
  return 0;
}
