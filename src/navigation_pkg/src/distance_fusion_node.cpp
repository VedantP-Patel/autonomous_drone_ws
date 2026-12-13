#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "drone_interfaces/msg/tracked_objects.hpp"

class DistanceFusionNode : public rclcpp::Node {
public:
  DistanceFusionNode() : Node("distance_fusion_node") {
    // 500.0 gives: 250 px -> 2.0 m, 50 px -> 10.0 m
    this->declare_parameter("distance_k", 500.0);
    this->declare_parameter("min_distance", 0.2);
    this->declare_parameter("velocity_scale", 0.02);

    tracked_sub_ = this->create_subscription<drone_interfaces::msg::TrackedObjects>(
      "/tracked_objects", 10,
      std::bind(&DistanceFusionNode::tracked_callback, this, std::placeholders::_1));

    enriched_pub_ = this->create_publisher<drone_interfaces::msg::TrackedObjects>(
      "/tracked_objects_enriched", 10);

    RCLCPP_INFO(this->get_logger(), "DistanceFusionNode started, listening on /tracked_objects");
  }

private:
  void tracked_callback(const drone_interfaces::msg::TrackedObjects::SharedPtr msg) {
    const double distance_k = this->get_parameter("distance_k").as_double();
    const double min_distance = this->get_parameter("min_distance").as_double();
    const double velocity_scale = this->get_parameter("velocity_scale").as_double();

    auto out_msg = *msg;

    for (auto & obj : out_msg.objects) {
      double distance = 999.0;
      if (obj.height > 0) {
        distance = std::max(min_distance, distance_k / static_cast<double>(obj.height));
      }

      const double speed = std::hypot(obj.velocity_x, obj.velocity_y);
      const double raw_threat = (speed * velocity_scale) * (1.0 / distance);
      const double threat = std::clamp(raw_threat, 0.0, 1.0);

      obj.estimated_distance = static_cast<float>(distance);
      obj.threat_score = static_cast<float>(threat);

      if (threat >= 0.5) {
        RCLCPP_WARN_THROTTLE(
          this->get_logger(),
          *this->get_clock(),
          1000,
          "%s #%d | Distance: %.1fm | Vel: (%.1f, %.1f) | Threat: %.2f",
          obj.label.c_str(),
          obj.track_id,
          distance,
          obj.velocity_x,
          obj.velocity_y,
          threat);
      }
    }

    enriched_pub_->publish(out_msg);
  }

  rclcpp::Subscription<drone_interfaces::msg::TrackedObjects>::SharedPtr tracked_sub_;
  rclcpp::Publisher<drone_interfaces::msg::TrackedObjects>::SharedPtr enriched_pub_;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DistanceFusionNode>());
  rclcpp::shutdown();
  return 0;
}
