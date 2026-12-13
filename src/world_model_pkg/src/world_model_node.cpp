#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <string>
#include <unordered_map>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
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
  rclcpp::Time last_seen;
  rclcpp::Time last_updated;
};

class WorldModelNode : public rclcpp::Node {
public:
  WorldModelNode() : Node("world_model_node") {
    this->declare_parameter("memory_timeout", 2.0);
    this->declare_parameter("image_width", 640.0);
    this->declare_parameter("fov_scale", 0.002);

    enriched_sub_ = this->create_subscription<drone_interfaces::msg::TrackedObjects>(
      "/tracked_objects_enriched", 10,
      std::bind(&WorldModelNode::objects_callback, this, std::placeholders::_1));

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", 10, [this](const nav_msgs::msg::Odometry & msg) {
        drone_x_ = msg.pose.pose.position.x;
        drone_y_ = msg.pose.pose.position.y;
        const auto & q = msg.pose.pose.orientation;
        drone_yaw_ = std::atan2(
          2.0 * (q.w * q.z + q.x * q.y),
          1.0 - 2.0 * (q.y * q.y + q.z * q.z));
      });

    world_pub_ = this->create_publisher<drone_interfaces::msg::WorldObjects>("/world_model", 10);

    timer_ = this->create_wall_timer(100ms, std::bind(&WorldModelNode::update_and_publish, this));

    RCLCPP_INFO(this->get_logger(), "WorldModelNode V6 started, publishing on /world_model");
  }

private:
  void objects_callback(const drone_interfaces::msg::TrackedObjects::SharedPtr msg) {
    const double img_center = this->get_parameter("image_width").as_double() * 0.5;
    const double fov_scale = this->get_parameter("fov_scale").as_double();
    const auto now = this->now();

    for (const auto & obj : msg->objects) {
      const double dist = (obj.estimated_distance > 0.0f) ? obj.estimated_distance : 5.0;
      const double lateral_offset = -(obj.center_x - img_center) * fov_scale * dist;

      // Project into world frame relative to drone pose
      const double cos_y = std::cos(drone_yaw_);
      const double sin_y = std::sin(drone_yaw_);
      const double x_world = drone_x_ + dist * cos_y - lateral_offset * sin_y;
      const double y_world = drone_y_ + dist * sin_y + lateral_offset * cos_y;

      // Approximate world velocity from pixel velocity
      const double vx = -obj.velocity_y * fov_scale * dist;
      const double vy = -obj.velocity_x * fov_scale * dist;

      memory_[obj.track_id] = {
        obj.track_id,
        obj.label,
        x_world,
        y_world,
        dist,
        vx,
        vy,
        obj.threat_score,
        now,
        now
      };
    }
  }

  void update_and_publish() {
    const double memory_timeout = this->get_parameter("memory_timeout").as_double();
    const auto now = this->now();

    drone_interfaces::msg::WorldObjects out_msg;

    for (auto it = memory_.begin(); it != memory_.end();) {
      if ((now - it->second.last_seen).seconds() > memory_timeout) {
        it = memory_.erase(it);
        continue;
      }

      // Predict forward if temporarily occluded
      const double dt = (now - it->second.last_updated).seconds();
      if (dt > 0.0 && (now - it->second.last_seen).seconds() > 0.1) {
        it->second.x_world += it->second.vx * dt;
        it->second.y_world += it->second.vy * dt;
        it->second.distance = std::hypot(
          it->second.x_world - drone_x_,
          it->second.y_world - drone_y_);
      }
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
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<drone_interfaces::msg::WorldObjects>::SharedPtr world_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::unordered_map<int32_t, WorldObjectState> memory_;
  double drone_x_ = 0.0;
  double drone_y_ = 0.0;
  double drone_yaw_ = 0.0;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<WorldModelNode>());
  rclcpp::shutdown();
  return 0;
}
