#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"

using namespace std::chrono_literals;

class PathExecutor : public rclcpp::Node {
public:
  PathExecutor() : Node("path_executor") {
    this->declare_parameter("waypoint_tolerance", 0.3);
    this->declare_parameter("kp", 1.0);
    this->declare_parameter("max_speed", 1.2);

    pose_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/local_pose", 10, [this](const nav_msgs::msg::Odometry & msg) {
        current_pos_ = msg.pose.pose.position;
        has_pose_ = true;
      });

    path_sub_ = this->create_subscription<nav_msgs::msg::Path>(
      "/planned_path", 10, [this](const nav_msgs::msg::Path & msg) {
        active_path_ = msg;
        path_idx_ = 0;
      });

    safe_wp_sub_ = this->create_subscription<geometry_msgs::msg::PointStamped>(
      "/safe_waypoint", 10, [this](const geometry_msgs::msg::PointStamped & msg) {
        override_wp_ = msg.point;
        has_override_ = true;
      });

    cmd_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("/executor/cmd_vel", 10);

    timer_ = this->create_wall_timer(50ms, std::bind(&PathExecutor::execute_step, this));

    RCLCPP_INFO(this->get_logger(), "PathExecutor started, publishing on /executor/cmd_vel");
  }

private:
  void execute_step() {
    if (!has_pose_) {
      return;
    }

    geometry_msgs::msg::Point target;
    if (!active_path_.poses.empty() && path_idx_ < active_path_.poses.size()) {
      target = active_path_.poses[path_idx_].pose.position;
    } else if (has_override_) {
      target = override_wp_;
    } else {
      return;
    }

    const double tol = this->get_parameter("waypoint_tolerance").as_double();
    const double kp = this->get_parameter("kp").as_double();
    const double max_speed = this->get_parameter("max_speed").as_double();

    const double dx = target.x - current_pos_.x;
    const double dy = target.y - current_pos_.y;
    const double dz = target.z - current_pos_.z;

    if (std::hypot(dx, dy) < tol && std::abs(dz) < tol) {
      if (!active_path_.poses.empty() && path_idx_ < active_path_.poses.size()) {
        path_idx_++;
      }
      return;
    }

    geometry_msgs::msg::TwistStamped cmd;
    cmd.header.stamp = this->now();
    cmd.header.frame_id = "odom";
    cmd.twist.linear.x = std::clamp(kp * dx, -max_speed, max_speed);
    cmd.twist.linear.y = std::clamp(kp * dy, -max_speed, max_speed);
    cmd.twist.linear.z = std::clamp(kp * dz, -max_speed, max_speed);
    cmd_pub_->publish(cmd);
  }

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr pose_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr safe_wp_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  geometry_msgs::msg::Point current_pos_{};
  geometry_msgs::msg::Point override_wp_{};
  nav_msgs::msg::Path active_path_;
  size_t path_idx_ = 0;
  bool has_pose_ = false;
  bool has_override_ = false;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PathExecutor>());
  rclcpp::shutdown();
  return 0;
}
