#include <cmath>
#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <unordered_map>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "drone_interfaces/msg/tracked_objects.hpp"

using namespace std::chrono_literals;

struct TrackEntry {
  int hits;
  double distance;
  rclcpp::Time last_seen;
};

class ObstacleManager : public rclcpp::Node {
public:
  ObstacleManager() : Node("obstacle_manager") {
    this->declare_parameter("min_confidence", 0.5);
    this->declare_parameter("min_track_hits", 2);
    this->declare_parameter("max_obstacle_distance", 2.2);
    this->declare_parameter("track_clear_timeout", 0.5);
    this->declare_parameter("image_center_x", 320.0);
    this->declare_parameter("front_half_width_px", 170.0);

    tracked_sub_ = this->create_subscription<drone_interfaces::msg::TrackedObjects>(
      "/tracked_objects_enriched", 10,
      std::bind(&ObstacleManager::tracked_callback, this, std::placeholders::_1));

    obstacle_pub_ = this->create_publisher<std_msgs::msg::Bool>("/obstacle_detected", 10);
    cleanup_timer_ = this->create_timer(200ms, std::bind(&ObstacleManager::evaluate_and_publish, this));

    RCLCPP_INFO(this->get_logger(), "ObstacleManager started, listening on /tracked_objects_enriched");
  }

private:
  bool is_supported_label(const std::string & label) const {
    return label == "person" ||
           label == "car" ||
           label == "bicycle" ||
           label == "pillar" ||
           label == "wall" ||
           label == "unknown_obstacle";
  }

  void tracked_callback(const drone_interfaces::msg::TrackedObjects::SharedPtr msg) {
    const double min_confidence = this->get_parameter("min_confidence").as_double();
    const int min_track_hits = this->get_parameter("min_track_hits").as_int();
    const double max_dist = this->get_parameter("max_obstacle_distance").as_double();
    const double img_cx = this->get_parameter("image_center_x").as_double();
    const double front_hw = this->get_parameter("front_half_width_px").as_double();
    const auto now = this->now();

    for (const auto & obj : msg->objects) {
      if (obj.confidence < min_confidence) {
        continue;
      }
      const double eff_max_dist = (obj.label == "wall") ? std::min(max_dist, 1.25) : max_dist;
      if (!std::isfinite(obj.estimated_distance) ||
          obj.estimated_distance <= 0.0f ||
          obj.estimated_distance > eff_max_dist)
      {
        continue;
      }
      if (obj.center_x > 0.0f && std::abs(obj.center_x - img_cx) > front_hw) {
        continue;
      }
      if (!is_supported_label(obj.label)) {
        continue;
      }

      auto & entry = tracks_[obj.track_id];
      entry.hits += 1;
      entry.distance = obj.estimated_distance;
      entry.last_seen = now;

      if (entry.hits >= min_track_hits) {
        RCLCPP_WARN_THROTTLE(
          this->get_logger(),
          *this->get_clock(),
          1000,
          "Obstacle detected: %s #%d (dist: %.1fm, hits: %d)",
          obj.label.c_str(),
          obj.track_id,
          obj.estimated_distance,
          entry.hits);
      }
    }

    evaluate_and_publish();
  }

  void evaluate_and_publish() {
    const int min_track_hits = this->get_parameter("min_track_hits").as_int();
    const double clear_timeout = this->get_parameter("track_clear_timeout").as_double();
    const auto now = this->now();

    obstacle_detected_ = false;
    for (auto it = tracks_.begin(); it != tracks_.end();) {
      if ((now - it->second.last_seen).seconds() > clear_timeout) {
        it = tracks_.erase(it);
      } else {
        if (it->second.hits >= min_track_hits) {
          obstacle_detected_ = true;
        }
        ++it;
      }
    }

    std_msgs::msg::Bool out;
    out.data = obstacle_detected_;
    obstacle_pub_->publish(out);
  }

  rclcpp::Subscription<drone_interfaces::msg::TrackedObjects>::SharedPtr tracked_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr obstacle_pub_;
  rclcpp::TimerBase::SharedPtr cleanup_timer_;
  std::unordered_map<int32_t, TrackEntry> tracks_;
  bool obstacle_detected_ = false;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ObstacleManager>());
  rclcpp::shutdown();
  return 0;
}
