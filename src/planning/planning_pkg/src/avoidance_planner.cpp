#include <functional>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "std_msgs/msg/string.hpp"

class AvoidancePlanner : public rclcpp::Node {
public:
  AvoidancePlanner() : Node("avoidance_planner") {
    this->declare_parameter("forward_step", -0.4);
    this->declare_parameter("lateral_step", 2.0);
    this->declare_parameter("vertical_step", 1.2);

    behavior_sub_ = this->create_subscription<std_msgs::msg::String>(
      "/behavior_command", 10,
      std::bind(&AvoidancePlanner::behavior_callback, this, std::placeholders::_1));

    offset_pub_ = this->create_publisher<geometry_msgs::msg::Point>("/avoidance_offset", 10);

    RCLCPP_INFO(this->get_logger(), "AvoidancePlanner started, listening on /behavior_command");
  }

private:
  void behavior_callback(const std_msgs::msg::String & msg) {
    const double forward = this->get_parameter("forward_step").as_double();
    const double lateral = this->get_parameter("lateral_step").as_double();
    const double vertical = this->get_parameter("vertical_step").as_double();

    geometry_msgs::msg::Point offset;

    if (msg.data == "AVOID_LEFT") {
      offset.x = forward;
      offset.y = lateral;
    } else if (msg.data == "AVOID_RIGHT") {
      offset.x = forward;
      offset.y = -lateral;
    } else if (msg.data == "CLIMB") {
      offset.x = forward;
      offset.z = vertical;
    } else if (msg.data == "DESCEND") {
      offset.x = forward;
      offset.z = -vertical;
    }

    offset_pub_->publish(offset);
  }

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr behavior_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Point>::SharedPtr offset_pub_;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<AvoidancePlanner>());
  rclcpp::shutdown();
  return 0;
}
