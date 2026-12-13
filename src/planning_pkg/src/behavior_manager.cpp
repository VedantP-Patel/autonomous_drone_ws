#include <functional>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "drone_interfaces/msg/tracked_objects.hpp"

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
  BehaviorManager() : Node("behavior_manager"), current_behavior_(Behavior::FOLLOW_MISSION) {
    this->declare_parameter("image_width", 640.0);
    this->declare_parameter("safe_distance", 3.0);
    this->declare_parameter("threat_threshold", 0.5);

    collision_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      "/collision_warning", 10, [this](const std_msgs::msg::Bool & msg) {
        collision_warning_ = msg.data;
        evaluate_behavior();
      });

    tracked_sub_ = this->create_subscription<drone_interfaces::msg::TrackedObjects>(
      "/tracked_objects_enriched", 10,
      [this](const drone_interfaces::msg::TrackedObjects::SharedPtr msg) {
        latest_objects_ = msg;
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

    mission_state_sub_ = this->create_subscription<std_msgs::msg::String>(
      "/mission_state", 10, [this](const std_msgs::msg::String & msg) {
        mission_state_ = msg.data;
        evaluate_behavior();
      });

    behavior_pub_ = this->create_publisher<std_msgs::msg::String>("/behavior_command", 10);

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

  void set_behavior(Behavior next) {
    if (current_behavior_ != next) {
      RCLCPP_INFO(
        this->get_logger(),
        "Behavior changed: %s -> %s",
        behavior_to_string(current_behavior_),
        behavior_to_string(next));
      current_behavior_ = next;
    }

    auto out = std_msgs::msg::String();
    out.data = behavior_to_string(current_behavior_);
    behavior_pub_->publish(out);
  }

  void evaluate_behavior() {
    if (received_battery_) {
      if (battery_percent_ < 15.0) {
        set_behavior(Behavior::LAND);
        return;
      }
      if (battery_percent_ < 30.0) {
        set_behavior(Behavior::RETURN_HOME);
        return;
      }
    }

    const double image_center = this->get_parameter("image_width").as_double() * 0.5;
    const double safe_distance = this->get_parameter("safe_distance").as_double();
    const double threat_threshold = this->get_parameter("threat_threshold").as_double();

    if (latest_objects_) {
      for (const auto & obj : latest_objects_->objects) {
        const bool too_close = (obj.estimated_distance > 0.0f && obj.estimated_distance < safe_distance);
        const bool high_threat = (obj.threat_score >= threat_threshold);
        if (collision_warning_ || too_close || high_threat) {
          if (obj.center_x > image_center) {
            set_behavior(Behavior::AVOID_LEFT);
          } else {
            set_behavior(Behavior::AVOID_RIGHT);
          }
          return;
        }
      }
    }

    if (collision_warning_) {
      set_behavior(Behavior::CLIMB);
      return;
    }

    set_behavior(Behavior::FOLLOW_MISSION);
  }

  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr collision_sub_;
  rclcpp::Subscription<drone_interfaces::msg::TrackedObjects>::SharedPtr tracked_sub_;
  rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr battery_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mission_state_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr behavior_pub_;

  Behavior current_behavior_;
  drone_interfaces::msg::TrackedObjects::SharedPtr latest_objects_;
  std::string mission_state_ = "TAKEOFF";
  double battery_percent_ = 100.0;
  bool received_battery_ = false;
  bool collision_warning_ = false;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<BehaviorManager>());
  rclcpp::shutdown();
  return 0;
}
