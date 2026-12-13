#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "drone_interfaces/msg/detections.hpp"
#include "drone_interfaces/msg/tracked_object.hpp"
#include "drone_interfaces/msg/tracked_objects.hpp"

struct Track {
  int32_t track_id;
  std::string label;
  double cx;
  double cy;
  double vx;
  double vy;
  rclcpp::Time last_seen;
};

class TrackerNode : public rclcpp::Node {
public:
  TrackerNode() : Node("tracker_node") {
    this->declare_parameter("max_match_distance", 80.0);
    this->declare_parameter("max_track_age", 1.5);

    detections_sub_ = this->create_subscription<drone_interfaces::msg::Detections>(
      "/detections", 10,
      std::bind(&TrackerNode::detections_callback, this, std::placeholders::_1));

    tracked_pub_ = this->create_publisher<drone_interfaces::msg::TrackedObjects>("/tracked_objects", 10);

    RCLCPP_INFO(this->get_logger(), "TrackerNode started, listening on /detections");
  }

private:
  void detections_callback(const drone_interfaces::msg::Detections::SharedPtr msg) {
    const double max_dist = this->get_parameter("max_match_distance").as_double();
    const double max_age = this->get_parameter("max_track_age").as_double();
    const auto now = this->now();

    // Prune stale tracks
    tracks_.erase(
      std::remove_if(
        tracks_.begin(), tracks_.end(),
        [&](const Track & t) { return (now - t.last_seen).seconds() > max_age; }),
      tracks_.end());

    std::vector<bool> track_used(tracks_.size(), false);
    auto out_msg = drone_interfaces::msg::TrackedObjects();

    for (const auto & det : msg->detections) {
      const double cx = det.x + det.width * 0.5;
      const double cy = det.y + det.height * 0.5;

      const double adaptive_max_dist = std::max(
        max_dist,
        static_cast<double>(std::max(det.width, det.height)));

      int best_idx = -1;
      double best_dist = std::numeric_limits<double>::max();

      for (size_t i = 0; i < tracks_.size(); ++i) {
        if (track_used[i] || tracks_[i].label != det.label) {
          continue;
        }
        const double dist = std::hypot(cx - tracks_[i].cx, cy - tracks_[i].cy);
        if (dist < adaptive_max_dist && dist < best_dist) {
          best_dist = dist;
          best_idx = static_cast<int>(i);
        }
      }

      int32_t assigned_id;
      double vx = 0.0;
      double vy = 0.0;
      if (best_idx >= 0) {
        track_used[best_idx] = true;
        const double dt = (now - tracks_[best_idx].last_seen).seconds();
        vx = (cx - tracks_[best_idx].cx) / std::max(dt, 0.001);
        vy = (cy - tracks_[best_idx].cy) / std::max(dt, 0.001);
        tracks_[best_idx].vx = vx;
        tracks_[best_idx].vy = vy;
        tracks_[best_idx].cx = cx;
        tracks_[best_idx].cy = cy;
        tracks_[best_idx].last_seen = now;
        assigned_id = tracks_[best_idx].track_id;
      } else {
        assigned_id = next_track_id_++;
        tracks_.push_back({assigned_id, det.label, cx, cy, 0.0, 0.0, now});
        track_used.push_back(true);
      }

      drone_interfaces::msg::TrackedObject tracked;
      tracked.track_id = assigned_id;
      tracked.label = det.label;
      tracked.confidence = det.confidence;
      tracked.x = det.x;
      tracked.y = det.y;
      tracked.width = det.width;
      tracked.height = det.height;
      tracked.center_x = static_cast<float>(cx);
      tracked.center_y = static_cast<float>(cy);
      tracked.velocity_x = static_cast<float>(vx);
      tracked.velocity_y = static_cast<float>(vy);
      out_msg.objects.push_back(tracked);
    }

    tracked_pub_->publish(out_msg);
  }

  rclcpp::Subscription<drone_interfaces::msg::Detections>::SharedPtr detections_sub_;
  rclcpp::Publisher<drone_interfaces::msg::TrackedObjects>::SharedPtr tracked_pub_;
  std::vector<Track> tracks_;
  int32_t next_track_id_ = 1;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TrackerNode>());
  rclcpp::shutdown();
  return 0;
}
