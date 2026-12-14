#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "drone_interfaces/msg/flow_status.hpp"
#include "drone_interfaces/msg/mission_state.hpp"
#include "drone_interfaces/msg/tracked_objects.hpp"

using namespace std::chrono_literals;

enum class Behavior {
  FOLLOW_MISSION,
  AVOID_LEFT,
  AVOID_RIGHT,
  CLIMB,
  DESCEND,
  RETURN_HOME,
  LAND
};

class BehaviorManager : public rclcpp::Node {
public:
  BehaviorManager()
  : Node("behavior_manager"),
    last_objects_time_(0, 0, RCL_ROS_TIME),
    last_flow_time_(0, 0, RCL_ROS_TIME),
    last_behavior_change_(0, 0, RCL_ROS_TIME),
    current_behavior_(Behavior::FOLLOW_MISSION)
  {
    this->declare_parameter("image_width", 640.0);
    this->declare_parameter("safe_distance", 2.8);
    this->declare_parameter("threat_threshold", 0.5);
    this->declare_parameter("object_stale_timeout", 1.0);
    this->declare_parameter("min_dwell_sec", 0.6);
    this->declare_parameter("pose_topic", "/odom");

    collision_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      "/collision_warning", 10, [this](const std_msgs::msg::Bool & msg) {
        collision_warning_ = msg.data;
        evaluate_behavior();
      });

    tracked_sub_ = this->create_subscription<drone_interfaces::msg::TrackedObjects>(
      "/tracked_objects_enriched", 10,
      [this](const drone_interfaces::msg::TrackedObjects::SharedPtr msg) {
        latest_objects_ = msg;
        last_objects_time_ = this->now();
        evaluate_behavior();
      });

    flow_sub_ = this->create_subscription<drone_interfaces::msg::FlowStatus>(
      "/flow_status", 10, [this](const drone_interfaces::msg::FlowStatus & msg) {
        latest_flow_ = msg;
        has_flow_ = true;
        last_flow_time_ = this->now();
        evaluate_behavior();
      });

    grid_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/occupancy_grid", 10, [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
        latest_grid_ = msg;
      });

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      this->get_parameter("pose_topic").as_string(), 10, [this](const nav_msgs::msg::Odometry & msg) {
        drone_x_ = msg.pose.pose.position.x;
        drone_y_ = msg.pose.pose.position.y;
        const auto & q = msg.pose.pose.orientation;
        drone_yaw_ = std::atan2(
          2.0 * (q.w * q.z + q.x * q.y),
          1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        has_odom_ = true;
      });

    battery_sub_ = this->create_subscription<sensor_msgs::msg::BatteryState>(
      "/battery", 10, [this](const sensor_msgs::msg::BatteryState & msg) {
        if (msg.percentage >= 0.0f && msg.percentage <= 1.0f) {
          battery_percent_ = msg.percentage * 100.0f;
          received_battery_ = true;
          evaluate_behavior();
        }
      });

    mission_state_sub_ = this->create_subscription<drone_interfaces::msg::MissionState>(
      "/mission_state", 10, [this](const drone_interfaces::msg::MissionState & msg) {
        mission_state_ = msg.state;
      });

    behavior_pub_ = this->create_publisher<std_msgs::msg::String>("/behavior_command", 10);
    timer_ = this->create_timer(200ms, std::bind(&BehaviorManager::evaluate_behavior, this));

    RCLCPP_INFO(this->get_logger(), "BehaviorManager started (ESDF-corridor validated)");
  }

private:
  const char * behavior_to_string(Behavior b) const {
    switch (b) {
      case Behavior::FOLLOW_MISSION: return "FOLLOW_MISSION";
      case Behavior::AVOID_LEFT: return "AVOID_LEFT";
      case Behavior::AVOID_RIGHT: return "AVOID_RIGHT";
      case Behavior::CLIMB: return "CLIMB";
      case Behavior::DESCEND: return "DESCEND";
      case Behavior::RETURN_HOME: return "RETURN_HOME";
      case Behavior::LAND: return "LAND";
    }
    return "UNKNOWN";
  }

  int corridor_max_cost(double rel_angle_rad) const {
    if (!latest_grid_ || !has_odom_) {
      return -1;
    }
    const auto & g = *latest_grid_;
    const double yaw = drone_yaw_ + rel_angle_rad;
    int max_c = 0;
    for (double d = 0.8; d <= 2.2; d += 0.35) {
      const double wx = drone_x_ + d * std::cos(yaw);
      const double wy = drone_y_ + d * std::sin(yaw);
      const int gx = static_cast<int>(std::floor((wx - g.info.origin.position.x) / g.info.resolution));
      const int gy = static_cast<int>(std::floor((wy - g.info.origin.position.y) / g.info.resolution));
      if (gx >= 0 && gx < static_cast<int>(g.info.width) &&
          gy >= 0 && gy < static_cast<int>(g.info.height))
      {
        max_c = std::max(max_c, static_cast<int>(g.data[static_cast<size_t>(gy * static_cast<int>(g.info.width) + gx)]));
      }
    }
    return max_c;
  }

  Behavior choose_esdf_side(Behavior fallback) const {
    const int left_cost = corridor_max_cost(+0.85);
    const int right_cost = corridor_max_cost(-0.85);
    if (left_cost < 0 || right_cost < 0) {
      return fallback;
    }
    if (left_cost >= 88 && right_cost >= 88) {
      return Behavior::CLIMB;
    }
    if (std::abs(left_cost - right_cost) >= 15) {
      return (left_cost < right_cost) ? Behavior::AVOID_LEFT : Behavior::AVOID_RIGHT;
    }
    return fallback;
  }

  void set_behavior(Behavior next, bool urgent = false) {
    if (current_behavior_ != next) {
      const bool enter_avoid = (current_behavior_ == Behavior::FOLLOW_MISSION && next != Behavior::FOLLOW_MISSION);
      const double min_dwell = this->get_parameter("min_dwell_sec").as_double();
      if (!urgent && !enter_avoid && (this->now() - last_behavior_change_).seconds() < min_dwell) {
        return;
      }
      RCLCPP_INFO(
        this->get_logger(),
        "Behavior changed: %s -> %s",
        behavior_to_string(current_behavior_),
        behavior_to_string(next));
      current_behavior_ = next;
      last_behavior_change_ = this->now();
    }

    std_msgs::msg::String out;
    out.data = behavior_to_string(current_behavior_);
    behavior_pub_->publish(out);
  }

  void evaluate_behavior() {
    if (received_battery_) {
      if (battery_percent_ < 15.0) {
        set_behavior(Behavior::LAND, true);
        return;
      }
      if (battery_percent_ < 30.0) {
        set_behavior(Behavior::RETURN_HOME, true);
        return;
      }
    }

    const double image_center = this->get_parameter("image_width").as_double() * 0.5;
    const double safe_distance = this->get_parameter("safe_distance").as_double();
    const double threat_threshold = this->get_parameter("threat_threshold").as_double();
    const double stale_timeout = this->get_parameter("object_stale_timeout").as_double();
    const auto now = this->now();

    if (latest_objects_ && (now - last_objects_time_).seconds() <= stale_timeout) {
      const drone_interfaces::msg::TrackedObject * best_obj = nullptr;
      double best_score = -1.0;
      for (const auto & obj : latest_objects_->objects) {
        const bool too_close = (obj.estimated_distance > 0.0f && obj.estimated_distance < safe_distance);
        const bool high_threat = (obj.threat_score >= threat_threshold);
        if (!too_close && !high_threat) {
          continue;
        }
        const double dist_term = (obj.estimated_distance > 0.1f) ? (1.0 / obj.estimated_distance) : 1.0;
        const double score = obj.threat_score + dist_term;
        if (score > best_score) {
          best_score = score;
          best_obj = &obj;
        }
      }
      if (best_obj != nullptr) {
        const Behavior img_side = (best_obj->center_x > image_center) ? Behavior::AVOID_LEFT : Behavior::AVOID_RIGHT;
        set_behavior(choose_esdf_side(img_side));
        return;
      }
    }

    if (has_flow_ && (now - last_flow_time_).seconds() <= stale_timeout && latest_flow_.obstacle_looming) {
      Behavior flow_choice = Behavior::CLIMB;
      if (latest_flow_.steer_bias > 0.12f) {
        flow_choice = Behavior::AVOID_LEFT;
      } else if (latest_flow_.steer_bias < -0.12f) {
        flow_choice = Behavior::AVOID_RIGHT;
      }
      set_behavior(choose_esdf_side(flow_choice));
      return;
    }

    if (collision_warning_) {
      set_behavior(choose_esdf_side(Behavior::CLIMB));
      return;
    }

    set_behavior(Behavior::FOLLOW_MISSION);
  }

  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr collision_sub_;
  rclcpp::Subscription<drone_interfaces::msg::TrackedObjects>::SharedPtr tracked_sub_;
  rclcpp::Subscription<drone_interfaces::msg::FlowStatus>::SharedPtr flow_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr battery_sub_;
  rclcpp::Subscription<drone_interfaces::msg::MissionState>::SharedPtr mission_state_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr behavior_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  drone_interfaces::msg::TrackedObjects::SharedPtr latest_objects_;
  drone_interfaces::msg::FlowStatus latest_flow_{};
  nav_msgs::msg::OccupancyGrid::SharedPtr latest_grid_;
  rclcpp::Time last_objects_time_;
  rclcpp::Time last_flow_time_;
  rclcpp::Time last_behavior_change_;
  std::string mission_state_ = "TAKEOFF";
  Behavior current_behavior_;
  double battery_percent_ = 100.0;
  double drone_x_ = 0.0;
  double drone_y_ = 0.0;
  double drone_yaw_ = 0.0;
  bool received_battery_ = false;
  bool collision_warning_ = false;
  bool has_flow_ = false;
  bool has_odom_ = false;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<BehaviorManager>());
  rclcpp::shutdown();
  return 0;
}
