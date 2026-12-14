#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <unordered_map>

#include "rclcpp/rclcpp.hpp"
#include "drone_interfaces/msg/tracked_objects.hpp"

struct HeightHistory {
  double height;
  rclcpp::Time stamp;
};

class DistanceFusionNode : public rclcpp::Node {
public:
  DistanceFusionNode() : Node("distance_fusion_node") {
    // 500.0 gives: 250 px -> 2.0 m, 50 px -> 10.0 m (person ~1.7m * fy ~295..415)
    this->declare_parameter("distance_k", 500.0);
    this->declare_parameter("pillar_k", 1040.0);
    this->declare_parameter("wall_k", 700.0);
    this->declare_parameter("min_distance", 0.35);
    this->declare_parameter("velocity_scale", 0.004);

    tracked_sub_ = this->create_subscription<drone_interfaces::msg::TrackedObjects>(
      "/tracked_objects", 10,
      std::bind(&DistanceFusionNode::tracked_callback, this, std::placeholders::_1));

    enriched_pub_ = this->create_publisher<drone_interfaces::msg::TrackedObjects>(
      "/tracked_objects_enriched", 10);

    RCLCPP_INFO(this->get_logger(), "DistanceFusionNode started (monocular pinhole + close-wall extrapolation)");
  }

private:
  void tracked_callback(const drone_interfaces::msg::TrackedObjects::SharedPtr msg) {
    const double distance_k = this->get_parameter("distance_k").as_double();
    const double pillar_k = this->get_parameter("pillar_k").as_double();
    const double wall_k = this->get_parameter("wall_k").as_double();
    const double min_distance = this->get_parameter("min_distance").as_double();
    const double velocity_scale = this->get_parameter("velocity_scale").as_double();
    const auto now = this->now();

    auto out_msg = *msg;

    for (auto & obj : out_msg.objects) {
      double distance = 999.0;
      const double k = (obj.label == "wall") ? wall_k : ((obj.label == "pillar") ? pillar_k : distance_k);
      if (obj.height > 0) {
        if (obj.label == "wall" && obj.height >= 440) {
          // Wall spans full vertical FOV (< 1.5 m): map closely without clamping at 1.4 m
          distance = std::clamp(wall_k / (static_cast<double>(obj.height) * 1.45), 0.45, 1.15);
        } else {
          distance = std::max(min_distance, k / static_cast<double>(obj.height));
        }
      }

      // Include both closing bbox expansion and close proximity in threat_score
      double expansion_threat = 0.0;
      auto it = prev_heights_.find(obj.track_id);
      if (it != prev_heights_.end() && obj.height > 0 && it->second.height > 0.0) {
        const double dt = (now - it->second.stamp).seconds();
        if (dt > 0.02 && dt < 1.5) {
          const double dh_rel = ((obj.height - it->second.height) / it->second.height) / dt;
          if (dh_rel > 0.0) {
            expansion_threat = std::clamp(dh_rel * 1.2, 0.0, 0.85);
          }
        }
      }
      prev_heights_[obj.track_id] = {static_cast<double>(obj.height), now};

      const double speed = std::hypot(obj.velocity_x, obj.velocity_y);
      const double speed_threat = (speed * velocity_scale) * (1.0 / std::max(0.4, distance));
      const double proximity_threat = (distance < 2.5) ? (1.0 - distance / 2.5) * 0.85 : 0.0;
      const double threat = std::clamp(
        std::max({speed_threat, expansion_threat, proximity_threat}), 0.0, 1.0);

      obj.estimated_distance = static_cast<float>(distance);
      obj.threat_score = static_cast<float>(threat);

      if (threat >= 0.5) {
        RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 1000,
          "%s #%d | Distance: %.1fm | Vel: (%.1f, %.1f) | Threat: %.2f",
          obj.label.c_str(), obj.track_id, distance, obj.velocity_x, obj.velocity_y, threat);
      }
    }

    for (auto it = prev_heights_.begin(); it != prev_heights_.end();) {
      if ((now - it->second.stamp).seconds() > 2.0) {
        it = prev_heights_.erase(it);
      } else {
        ++it;
      }
    }

    enriched_pub_->publish(out_msg);
  }

  rclcpp::Subscription<drone_interfaces::msg::TrackedObjects>::SharedPtr tracked_sub_;
  rclcpp::Publisher<drone_interfaces::msg::TrackedObjects>::SharedPtr enriched_pub_;
  std::unordered_map<int32_t, HeightHistory> prev_heights_;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DistanceFusionNode>());
  rclcpp::shutdown();
  return 0;
}
