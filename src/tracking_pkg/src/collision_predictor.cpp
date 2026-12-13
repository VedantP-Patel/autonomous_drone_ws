#include <cmath>
#include <functional>
#include <memory>
#include <unordered_map>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "drone_interfaces/msg/tracked_objects.hpp"

struct TrackHistory {
  double last_area;
  rclcpp::Time last_stamp;
};

class CollisionPredictor : public rclcpp::Node {
public:
  CollisionPredictor() : Node("collision_predictor") {
    this->declare_parameter("growth_rate_threshold", 0.35);
    this->declare_parameter("min_area", 2500.0);
    this->declare_parameter("speed_threshold", 60.0);

    tracked_sub_ = this->create_subscription<drone_interfaces::msg::TrackedObjects>(
      "/tracked_objects", 10,
      std::bind(&CollisionPredictor::tracked_callback, this, std::placeholders::_1));

    risk_pub_ = this->create_publisher<std_msgs::msg::Bool>("/collision_warning", 10);

    RCLCPP_INFO(this->get_logger(), "CollisionPredictor started, listening on /tracked_objects");
  }

private:
  void tracked_callback(const drone_interfaces::msg::TrackedObjects::SharedPtr msg) {
    const double growth_threshold = this->get_parameter("growth_rate_threshold").as_double();
    const double min_area = this->get_parameter("min_area").as_double();
    const double speed_threshold = this->get_parameter("speed_threshold").as_double();
    const auto now = this->now();

    bool collision_risk = false;

    for (const auto & obj : msg->objects) {
      const double area = static_cast<double>(obj.width) * static_cast<double>(obj.height);
      if (area <= 0.0) {
        continue;
      }

      const double speed = std::hypot(obj.velocity_x, obj.velocity_y);

      auto it = history_.find(obj.track_id);
      if (it != history_.end()) {
        const double dt = (now - it->second.last_stamp).seconds();
        if (dt > 0.01 && it->second.last_area > 0.0) {
          const double rel_growth_rate =
            ((area - it->second.last_area) / it->second.last_area) / dt;

          const bool rapid_growth = (rel_growth_rate >= growth_threshold);
          const bool fast_moving = (speed >= speed_threshold);

          if (area >= min_area && (rapid_growth || fast_moving)) {
            collision_risk = true;
            RCLCPP_WARN_THROTTLE(
              this->get_logger(),
              *this->get_clock(),
              1000,
              "Collision risk: %s #%d (growth: %.2f/s, speed: %.1f px/s)",
              obj.label.c_str(),
              obj.track_id,
              rel_growth_rate,
              speed);
          }
        }
        it->second.last_area = area;
        it->second.last_stamp = now;
      } else {
        history_[obj.track_id] = {area, now};
      }
    }

    auto out = std_msgs::msg::Bool();
    out.data = collision_risk;
    risk_pub_->publish(out);
  }

  rclcpp::Subscription<drone_interfaces::msg::TrackedObjects>::SharedPtr tracked_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr risk_pub_;
  std::unordered_map<int32_t, TrackHistory> history_;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CollisionPredictor>());
  rclcpp::shutdown();
  return 0;
}
