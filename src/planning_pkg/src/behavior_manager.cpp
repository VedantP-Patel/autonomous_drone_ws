#include <algorithm>
#include <chrono>
#include <functional>
#include <limits>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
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
    last_objects_time_(this->now()),
    last_flow_time_(this->now()),
    last_behavior_change_(this->now()),
    current_behavior_(Behavior::FOLLOW_MISSION)
  {
    this->declare_parameter("image_width", 640.0);
    this->declare_parameter("safe_distance", 3.0);
    this->declare_parameter("threat_threshold", 0.5);
    this->declare_parameter("object_stale_timeout", 1.0);
    this->declare_parameter("min_dwell_sec", 0.6);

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

    RCLCPP_INFO(this->get_logger(), "BehaviorManager started");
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

    // Select the highest-risk / closest object instead of returning on objects[0]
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
        set_behavior((best_obj->center_x > image_center) ? Behavior::AVOID_LEFT : Behavior::AVOID_RIGHT);
        return;
      }
    }

    // Optical flow bilateral balancing for non-semantic walls
    if (has_flow_ && (now - last_flow_time_).seconds() <= stale_timeout && latest_flow_.obstacle_looming) {
      if (latest_flow_.steer_bias > 0.12f) {
        set_behavior(Behavior::AVOID_LEFT);
      } else if (latest_flow_.steer_bias < -0.12f) {
        set_behavior(Behavior::AVOID_RIGHT);
      } else {
        set_behavior(Behavior::CLIMB);
      }
      return;
    }

    if (collision_warning_) {
      set_behavior(Behavior::CLIMB);
      return;
    }

    set_behavior(Behavior::FOLLOW_MISSION);
  }

  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr collision_sub_;
  rclcpp::Subscription<drone_interfaces::msg::TrackedObjects>::SharedPtr tracked_sub_;
  rclcpp::Subscription<drone_interfaces::msg::FlowStatus>::SharedPtr flow_sub_;
  rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr battery_sub_;
  rclcpp::Subscription<drone_interfaces::msg::MissionState>::SharedPtr mission_state_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr behavior_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  drone_interfaces::msg::TrackedObjects::SharedPtr latest_objects_;
  drone_interfaces::msg::FlowStatus latest_flow_{};
  rclcpp::Time last_objects_time_;
  rclcpp::Time last_flow_time_;
  rclcpp::Time last_behavior_change_;
  std::string mission_state_ = "TAKEOFF";
  Behavior current_behavior_;
  double battery_percent_ = 100.0;
  bool received_battery_ = false;
  bool collision_warning_ = false;
  bool has_flow_ = false;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<BehaviorManager>());
  rclcpp::shutdown();
  return 0;
}
