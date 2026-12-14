#include <functional>
#include <memory>
#include <string>
#include <unordered_map>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "drone_interfaces/msg/tracked_objects.hpp"

class ObstacleManager : public rclcpp::Node {
public:
  ObstacleManager() : Node("obstacle_manager") {
    this->declare_parameter("min_confidence", 0.5);
    this->declare_parameter("min_track_hits", 2);
    this->declare_parameter("max_obstacle_distance", 3.0);

    tracked_sub_ = this->create_subscription<drone_interfaces::msg::TrackedObjects>(
      "/tracked_objects_enriched", 10,
      std::bind(&ObstacleManager::tracked_callback, this, std::placeholders::_1));

    obstacle_pub_ = this->create_publisher<std_msgs::msg::Bool>("/obstacle_detected", 10);

    RCLCPP_INFO(this->get_logger(), "ObstacleManager started, listening on /tracked_objects_enriched");
  }

private:
  void tracked_callback(const drone_interfaces::msg::TrackedObjects::SharedPtr msg) {
    const double min_confidence = this->get_parameter("min_confidence").as_double();
    const int min_track_hits = this->get_parameter("min_track_hits").as_int();
    const double max_dist = this->get_parameter("max_obstacle_distance").as_double();

    std::unordered_map<int32_t, int> current_hits;
    obstacle_detected_ = false;

    for (const auto & obj : msg->objects) {
      if (obj.confidence < min_confidence) {
        continue;
      }
      if (obj.estimated_distance > 0.0f && obj.estimated_distance > max_dist) {
        continue;
      }
      if (obj.label == "person" ||
          obj.label == "car" ||
          obj.label == "bicycle" ||
          obj.label == "pillar")
      {
        const int hits = track_hits_[obj.track_id] + 1;
        current_hits[obj.track_id] = hits;

        if (hits >= min_track_hits) {
          obstacle_detected_ = true;
          RCLCPP_WARN_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            1000,
            "Obstacle detected: %s #%d (dist: %.1fm, hits: %d)",
            obj.label.c_str(),
            obj.track_id,
            obj.estimated_distance,
            hits);
        }
      }
    }

    track_hits_ = std::move(current_hits);

    auto out = std_msgs::msg::Bool();
    out.data = obstacle_detected_;
    obstacle_pub_->publish(out);
  }

  rclcpp::Subscription<drone_interfaces::msg::TrackedObjects>::SharedPtr tracked_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr obstacle_pub_;
  std::unordered_map<int32_t, int> track_hits_;
  bool obstacle_detected_ = false;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ObstacleManager>());
  rclcpp::shutdown();
  return 0;
}
