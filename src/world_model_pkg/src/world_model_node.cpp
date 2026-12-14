#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <string>
#include <unordered_map>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "drone_interfaces/msg/flow_status.hpp"
#include "drone_interfaces/msg/tracked_objects.hpp"
#include "drone_interfaces/msg/world_object.hpp"
#include "drone_interfaces/msg/world_objects.hpp"

using namespace std::chrono_literals;

struct WorldObjectState {
  int32_t track_id;
  std::string label;
  double x_world;
  double y_world;
  double distance;
  double vx;
  double vy;
  double threat;
  bool is_static;
  rclcpp::Time last_seen;
  rclcpp::Time last_updated;
};

class WorldModelNode : public rclcpp::Node {
public:
  WorldModelNode() : Node("world_model_node") {
    this->declare_parameter("memory_timeout", 1.5);
    this->declare_parameter("static_memory_timeout", 30.0);
    this->declare_parameter("static_dedup_radius", 0.70);
    this->declare_parameter("image_width", 640.0);
    this->declare_parameter("hfov_rad", 1.047);

    enriched_sub_ = this->create_subscription<drone_interfaces::msg::TrackedObjects>(
      "/tracked_objects_enriched", 10,
      std::bind(&WorldModelNode::objects_callback, this, std::placeholders::_1));

    flow_sub_ = this->create_subscription<drone_interfaces::msg::FlowStatus>(
      "/flow_status", 10,
      std::bind(&WorldModelNode::flow_callback, this, std::placeholders::_1));

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", 10, [this](const nav_msgs::msg::Odometry & msg) {
        drone_x_ = msg.pose.pose.position.x;
        drone_y_ = msg.pose.pose.position.y;
        const auto & q = msg.pose.pose.orientation;
        drone_yaw_ = std::atan2(
          2.0 * (q.w * q.z + q.x * q.y),
          1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        has_odom_ = true;
      });

    world_pub_ = this->create_publisher<drone_interfaces::msg::WorldObjects>("/world_model", 10);
    timer_ = this->create_timer(100ms, std::bind(&WorldModelNode::update_and_publish, this));

    RCLCPP_INFO(this->get_logger(), "WorldModelNode started (persistent static walls + dynamic world memory)");
  }

private:
  static bool is_static_label(const std::string & label) {
    return label == "pillar" || label == "wall" || label == "unknown_obstacle";
  }

  void objects_callback(const drone_interfaces::msg::TrackedObjects::SharedPtr msg) {
    if (!has_odom_) {
      return;
    }
    const double img_width = this->get_parameter("image_width").as_double();
    const double img_center = img_width * 0.5;
    const double hfov = this->get_parameter("hfov_rad").as_double();
    const double fx = img_width / (2.0 * std::tan(hfov * 0.5));
    const auto now = this->now();
    const double cos_y = std::cos(drone_yaw_);
    const double sin_y = std::sin(drone_yaw_);

    for (const auto & obj : msg->objects) {
      const double dist = (obj.estimated_distance > 0.0f && std::isfinite(obj.estimated_distance))
        ? static_cast<double>(obj.estimated_distance)
        : 5.0;
      const double lateral_offset = -((obj.center_x - img_center) / fx) * dist;

      // Body-local (forward=dist, left=lateral_offset) -> ENU world frame
      const double x_world = drone_x_ + dist * cos_y - lateral_offset * sin_y;
      const double y_world = drone_y_ + dist * sin_y + lateral_offset * cos_y;

      const bool is_static = is_static_label(obj.label);
      int32_t target_id = obj.track_id;
      if (is_static) {
        const double dedup_r = this->get_parameter("static_dedup_radius").as_double();
        for (const auto & kv : memory_) {
          if (kv.second.is_static &&
              std::hypot(kv.second.x_world - x_world, kv.second.y_world - y_world) <= dedup_r)
          {
            target_id = kv.first;
            break;
          }
        }
      }

      double vx_world = 0.0;
      double vy_world = 0.0;
      auto it = memory_.find(target_id);
      if (it != memory_.end()) {
        const double dt = (now - it->second.last_seen).seconds();
        if (dt > 0.02 && dt < 1.5) {
          const double raw_vx = (x_world - it->second.x_world) / dt;
          const double raw_vy = (y_world - it->second.y_world) / dt;
          vx_world = 0.4 * std::clamp(raw_vx, -6.0, 6.0) + 0.6 * it->second.vx;
          vy_world = 0.4 * std::clamp(raw_vy, -6.0, 6.0) + 0.6 * it->second.vy;
        } else {
          vx_world = it->second.vx;
          vy_world = it->second.vy;
        }
      }

      memory_[target_id] = {
        target_id,
        obj.label,
        is_static && it != memory_.end() ? (0.3 * x_world + 0.7 * it->second.x_world) : x_world,
        is_static && it != memory_.end() ? (0.3 * y_world + 0.7 * it->second.y_world) : y_world,
        dist,
        is_static ? 0.0 : vx_world,
        is_static ? 0.0 : vy_world,
        obj.threat_score,
        is_static,
        now,
        now
      };
    }
  }

  void flow_callback(const drone_interfaces::msg::FlowStatus::SharedPtr msg) {
    if (!has_odom_ || !msg->obstacle_looming) {
      return;
    }
    const double dist = std::clamp(static_cast<double>(msg->center_distance_est), 0.5, 8.0);
    const double cos_y = std::cos(drone_yaw_);
    const double sin_y = std::sin(drone_yaw_);
    const double x_world = drone_x_ + dist * cos_y;
    const double y_world = drone_y_ + dist * sin_y;

    // Spatial quantization (0.5m cells) generates persistent wall cell IDs in odom frame
    const int gx = static_cast<int>(std::llround(x_world * 2.0));
    const int gy = static_cast<int>(std::llround(y_world * 2.0));
    const int32_t cell_id = -10000 - ((gx & 0xFF) * 256 + (gy & 0xFF));
    const auto now = this->now();
    const double threat = std::clamp(1.0 - static_cast<double>(msg->center_ttc) / 3.0, 0.2, 1.0);

    memory_[cell_id] = {
      cell_id,
      "wall",
      gx * 0.5,
      gy * 0.5,
      dist,
      0.0,
      0.0,
      threat,
      true,
      now,
      now
    };
  }

  void update_and_publish() {
    const double dyn_timeout = this->get_parameter("memory_timeout").as_double();
    const double static_timeout = this->get_parameter("static_memory_timeout").as_double();
    const auto now = this->now();

    drone_interfaces::msg::WorldObjects out_msg;

    for (auto it = memory_.begin(); it != memory_.end();) {
      const double timeout = it->second.is_static ? static_timeout : dyn_timeout;
      if ((now - it->second.last_seen).seconds() > timeout) {
        it = memory_.erase(it);
        continue;
      }

      // Predict dynamic objects forward briefly during occlusion; static walls stay fixed
      const double dt = (now - it->second.last_updated).seconds();
      if (!it->second.is_static && dt > 0.0 && (now - it->second.last_seen).seconds() > 0.1) {
        it->second.x_world += it->second.vx * dt;
        it->second.y_world += it->second.vy * dt;
      }
      it->second.distance = std::hypot(
        it->second.x_world - drone_x_,
        it->second.y_world - drone_y_);
      it->second.last_updated = now;

      drone_interfaces::msg::WorldObject wobj;
      wobj.track_id = it->second.track_id;
      wobj.label = it->second.label;
      wobj.x_world = static_cast<float>(it->second.x_world);
      wobj.y_world = static_cast<float>(it->second.y_world);
      wobj.distance = static_cast<float>(it->second.distance);
      wobj.velocity_x = static_cast<float>(it->second.vx);
      wobj.velocity_y = static_cast<float>(it->second.vy);
      wobj.threat_score = static_cast<float>(it->second.threat);
      wobj.last_seen = it->second.last_seen;
      out_msg.objects.push_back(wobj);

      ++it;
    }

    world_pub_->publish(out_msg);
  }

  rclcpp::Subscription<drone_interfaces::msg::TrackedObjects>::SharedPtr enriched_sub_;
  rclcpp::Subscription<drone_interfaces::msg::FlowStatus>::SharedPtr flow_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<drone_interfaces::msg::WorldObjects>::SharedPtr world_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::unordered_map<int32_t, WorldObjectState> memory_;
  double drone_x_ = 0.0;
  double drone_y_ = 0.0;
  double drone_yaw_ = 0.0;
  bool has_odom_ = false;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<WorldModelNode>());
  rclcpp::shutdown();
  return 0;
}
