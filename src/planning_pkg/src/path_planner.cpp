#include <chrono>
#include <functional>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"

using namespace std::chrono_literals;

class PathPlanner : public rclcpp::Node {
public:
  PathPlanner() : Node("path_planner") {
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", 10, [this](const nav_msgs::msg::Odometry & msg) {
        current_pos_ = msg.pose.pose.position;
        has_odom_ = true;
      });

    waypoint_sub_ = this->create_subscription<geometry_msgs::msg::Point>(
      "/mission_waypoint", 10, [this](const geometry_msgs::msg::Point & msg) {
        mission_waypoint_ = msg;
        has_waypoint_ = true;
      });

    offset_sub_ = this->create_subscription<geometry_msgs::msg::Point>(
      "/avoidance_offset", 10, [this](const geometry_msgs::msg::Point & msg) {
        avoidance_offset_ = msg;
      });

    safe_wp_pub_ = this->create_publisher<geometry_msgs::msg::PointStamped>("/safe_waypoint", 10);

    timer_ = this->create_wall_timer(100ms, std::bind(&PathPlanner::plan_step, this));

    RCLCPP_INFO(this->get_logger(), "PathPlanner started, publishing on /safe_waypoint");
  }

private:
  void plan_step() {
    if (!has_odom_ || !has_waypoint_) {
      return;
    }

    geometry_msgs::msg::PointStamped safe_wp;
    safe_wp.header.stamp = this->now();
    safe_wp.header.frame_id = "odom";

    const bool avoiding =
      (avoidance_offset_.x != 0.0 ||
       avoidance_offset_.y != 0.0 ||
       avoidance_offset_.z != 0.0);

    if (avoiding) {
      safe_wp.point.x = current_pos_.x + avoidance_offset_.x;
      safe_wp.point.y = current_pos_.y + avoidance_offset_.y;
      safe_wp.point.z = current_pos_.z + avoidance_offset_.z;
    } else {
      safe_wp.point = mission_waypoint_;
    }

    safe_wp_pub_->publish(safe_wp);
  }

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Point>::SharedPtr waypoint_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Point>::SharedPtr offset_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr safe_wp_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  geometry_msgs::msg::Point current_pos_{};
  geometry_msgs::msg::Point mission_waypoint_{};
  geometry_msgs::msg::Point avoidance_offset_{};
  bool has_odom_ = false;
  bool has_waypoint_ = false;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PathPlanner>());
  rclcpp::shutdown();
  return 0;
}
