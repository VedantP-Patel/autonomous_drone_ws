#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <unordered_map>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "std_msgs/msg/bool.hpp"
#include "drone_interfaces/msg/flow_status.hpp"
#include "drone_interfaces/msg/tracked_objects.hpp"
#include "drone_interfaces/msg/world_objects.hpp"

using namespace std::chrono_literals;

struct TrackHistory {
  double last_area;
  rclcpp::Time last_stamp;
};

namespace tracking_pkg {

class CollisionPredictor : public rclcpp::Node {
public:
  explicit CollisionPredictor(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("collision_predictor", options) {
    this->declare_parameter("growth_rate_threshold", 0.35);
    this->declare_parameter("min_area", 2500.0);
    this->declare_parameter("speed_threshold", 60.0);
    this->declare_parameter("ttc_horizon_sec", 2.0);
    this->declare_parameter("safety_radius_m", 1.2);
    this->declare_parameter("track_timeout_sec", 1.0);
    this->declare_parameter("pose_topic", "/odom");

    tracked_sub_ = this->create_subscription<drone_interfaces::msg::TrackedObjects>(
      "/tracked_objects", 10,
      std::bind(&CollisionPredictor::tracked_callback, this, std::placeholders::_1));

    world_sub_ = this->create_subscription<drone_interfaces::msg::WorldObjects>(
      "/world_model", 10, [this](const drone_interfaces::msg::WorldObjects::SharedPtr msg) {
        latest_world_ = msg;
        last_world_time_ = this->now();
      });

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      this->get_parameter("pose_topic").as_string(), rclcpp::SensorDataQoS(),
      [this](const nav_msgs::msg::Odometry & msg) {
        drone_x_ = msg.pose.pose.position.x;
        drone_y_ = msg.pose.pose.position.y;
        drone_vx_ = msg.twist.twist.linear.x;
        drone_vy_ = msg.twist.twist.linear.y;
        has_odom_ = true;
      });

    flow_sub_ = this->create_subscription<drone_interfaces::msg::FlowStatus>(
      "/flow_status", 10, [this](const drone_interfaces::msg::FlowStatus & msg) {
        latest_flow_ = msg;
        last_flow_time_ = this->now();
        has_flow_ = true;
      });

    risk_pub_ = this->create_publisher<std_msgs::msg::Bool>("/collision_warning", 10);
    timer_ = this->create_timer(200ms, std::bind(&CollisionPredictor::evaluate_timer, this));

    RCLCPP_INFO(this->get_logger(), "CollisionPredictor started (2D expansion + 3D CPA TTC)");
  }

private:
  bool evaluate_world_cpa(const rclcpp::Time & now) const {
    if (!has_odom_ || !latest_world_ || (now - last_world_time_).seconds() > 1.0) {
      return false;
    }
    const double horizon = this->get_parameter("ttc_horizon_sec").as_double();
    const double safety_r = this->get_parameter("safety_radius_m").as_double();

    for (const auto & obj : latest_world_->objects) {
      const double rx = obj.x_world - drone_x_;
      const double ry = obj.y_world - drone_y_;
      const double rvx = obj.velocity_x - drone_vx_;
      const double rvy = obj.velocity_y - drone_vy_;
      const double rv2 = rvx * rvx + rvy * rvy;
      if (rv2 < 0.04) continue;

      const double t_cpa = -(rx * rvx + ry * rvy) / rv2;
      if (t_cpa > 0.0 && t_cpa <= horizon) {
        const double d_cpa = std::hypot(rx + rvx * t_cpa, ry + rvy * t_cpa);
        if (d_cpa < safety_r) {
          return true;
        }
      }
    }
    return false;
  }

  void tracked_callback(const drone_interfaces::msg::TrackedObjects::SharedPtr msg) {
    const double growth_threshold = this->get_parameter("growth_rate_threshold").as_double();
    const double min_area = this->get_parameter("min_area").as_double();
    const double speed_threshold = this->get_parameter("speed_threshold").as_double();
    const double timeout = this->get_parameter("track_timeout_sec").as_double();
    const auto now = this->now();

    pixel_risk_ = false;
    for (const auto & obj : msg->objects) {
      const double area = static_cast<double>(obj.width) * static_cast<double>(obj.height);
      if (area <= 0.0) continue;

      const double speed = std::hypot(obj.velocity_x, obj.velocity_y);
      auto it = history_.find(obj.track_id);
      if (it != history_.end()) {
        const double dt = (now - it->second.last_stamp).seconds();
        if (dt > 0.01 && it->second.last_area > 0.0) {
          const double rel_growth_rate =
            ((area - it->second.last_area) / it->second.last_area) / dt;
          const bool expanding = rel_growth_rate >= 0.08;
          const bool rapid_growth = rel_growth_rate >= growth_threshold;
          const bool fast_moving = (speed >= speed_threshold) && expanding;

          if (area >= min_area && (rapid_growth || fast_moving)) {
            pixel_risk_ = true;
            RCLCPP_WARN_THROTTLE(
              this->get_logger(), *this->get_clock(), 1000,
              "Collision risk: %s #%d (growth: %.2f/s, speed: %.1f px/s)",
              obj.label.c_str(), obj.track_id, rel_growth_rate, speed);
          }
        }
        it->second.last_area = area;
        it->second.last_stamp = now;
      } else {
        history_[obj.track_id] = {area, now};
      }
    }

    // Prune expired track histories to prevent memory leak
    for (auto it = history_.begin(); it != history_.end();) {
      if ((now - it->second.last_stamp).seconds() > timeout) {
        it = history_.erase(it);
      } else {
        ++it;
      }
    }
    last_tracked_time_ = now;
    publish_risk(now);
  }

  void evaluate_timer() {
    const auto now = this->now();
    const double timeout = this->get_parameter("track_timeout_sec").as_double();
    if ((now - last_tracked_time_).seconds() > timeout) {
      pixel_risk_ = false;
      history_.clear();
    }
    publish_risk(now);
  }

  void publish_risk(const rclcpp::Time & now) {
    const bool flow_risk = has_flow_ &&
      (now - last_flow_time_).seconds() <= 1.0 &&
      latest_flow_.obstacle_looming &&
      latest_flow_.center_ttc < 1.8f;
    const bool cpa_risk = evaluate_world_cpa(now);

    std_msgs::msg::Bool out;
    out.data = pixel_risk_ || flow_risk || cpa_risk;
    risk_pub_->publish(out);
  }

  rclcpp::Subscription<drone_interfaces::msg::TrackedObjects>::SharedPtr tracked_sub_;
  rclcpp::Subscription<drone_interfaces::msg::WorldObjects>::SharedPtr world_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<drone_interfaces::msg::FlowStatus>::SharedPtr flow_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr risk_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::unordered_map<int32_t, TrackHistory> history_;
  drone_interfaces::msg::WorldObjects::SharedPtr latest_world_;
  drone_interfaces::msg::FlowStatus latest_flow_{};
  rclcpp::Time last_tracked_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_world_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_flow_time_{0, 0, RCL_ROS_TIME};
  double drone_x_ = 0.0, drone_y_ = 0.0, drone_vx_ = 0.0, drone_vy_ = 0.0;
  bool has_odom_ = false;
  bool has_flow_ = false;
  bool pixel_risk_ = false;
};

}  // namespace tracking_pkg

RCLCPP_COMPONENTS_REGISTER_NODE(tracking_pkg::CollisionPredictor)
