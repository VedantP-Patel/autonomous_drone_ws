#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "drone_interfaces/msg/tracked_object.hpp"
#include "drone_interfaces/msg/tracked_objects.hpp"

using namespace std::chrono_literals;

class MovingObstacle : public rclcpp::Node {
public:
  MovingObstacle() : Node("moving_obstacle"), start_time_(this->now()) {
    vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/moving_person_cmd_vel", 10);
    tracked_pub_ = this->create_publisher<drone_interfaces::msg::TrackedObjects>(
      "/tracked_objects_enriched", 10);

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", 10, [this](const nav_msgs::msg::Odometry & msg) {
        drone_x_ = msg.pose.pose.position.x;
        drone_y_ = msg.pose.pose.position.y;
        const auto & q = msg.pose.pose.orientation;
        drone_yaw_ = std::atan2(
          2.0 * (q.w * q.z + q.x * q.y),
          1.0 - 2.0 * (q.y * q.y + q.z * q.z));
      });

    // 10 Hz update for moving person + arena obstacles in world/occupancy map
    timer_ = this->create_wall_timer(100ms, std::bind(&MovingObstacle::step, this));
  }

private:
  void add_world_object(
    int32_t id,
    const std::string & label,
    double wx,
    double wy,
    double vx_world,
    double vy_world,
    drone_interfaces::msg::TrackedObjects & out)
  {
    const double dx = wx - drone_x_;
    const double dy = wy - drone_y_;
    const double dist = std::hypot(dx, dy);
    const double cos_y = std::cos(drone_yaw_);
    const double sin_y = std::sin(drone_yaw_);

    // Transform into drone-local forward/left to populate center_x/estimated_distance
    const double forward = dx * cos_y + dy * sin_y;
    const double left = -dx * sin_y + dy * cos_y;
    if (forward < 0.3 || forward > 18.0) {
      return;
    }

    drone_interfaces::msg::TrackedObject obj;
    obj.track_id = id;
    obj.label = label;
    obj.confidence = 0.95f;
    obj.center_x = static_cast<float>(320.0 - left / (0.002 * forward));
    obj.center_y = 240.0f;
    obj.velocity_x = static_cast<float>(vy_world);
    obj.velocity_y = static_cast<float>(vx_world);
    obj.estimated_distance = static_cast<float>(dist);
    obj.threat_score = (label == "person" && dist < 3.0) ? 0.8f : 0.2f;
    out.objects.push_back(obj);
  }

  void add_aabb_surface(
    int32_t id,
    double xmin,
    double xmax,
    double ymin,
    double ymax,
    drone_interfaces::msg::TrackedObjects & out)
  {
    const double wx = std::clamp(drone_x_, xmin, xmax);
    const double wy = std::clamp(drone_y_, ymin, ymax);
    add_world_object(id, "pillar", wx, wy, 0.0, 0.0, out);
  }

  void step() {
    const double t = (this->now() - start_time_).seconds();
    const double phase = std::fmod(t, 8.0);
    const double vy = (phase < 4.0) ? 0.8 : -0.8;

    geometry_msgs::msg::Twist cmd;
    cmd.linear.y = vy;
    vel_pub_->publish(cmd);

    person_y_ += vy * 0.1;

    drone_interfaces::msg::TrackedObjects tracked;
    add_world_object(101, "person", 3.5, person_y_, 0.0, vy, tracked);
    add_world_object(102, "pillar", 2.5, 1.5, 0.0, 0.0, tracked);
    add_world_object(103, "pillar", 6.5, 1.5, 0.0, 0.0, tracked);
    add_world_object(104, "pillar", 2.5, 4.5, 0.0, 0.0, tracked);
    // Part2.STL CAD arena structures
    add_aabb_surface(105, 1.9, 9.2, 1.7, 8.2, tracked);
    add_aabb_surface(106, -10.2, -3.9, 6.7, 9.4, tracked);
    add_aabb_surface(107, -8.4, -2.5, -9.1, -2.2, tracked);
    add_aabb_surface(108, 6.5, 7.8, -9.5, -7.4, tracked);
    tracked_pub_->publish(tracked);
  }

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr vel_pub_;
  rclcpp::Publisher<drone_interfaces::msg::TrackedObjects>::SharedPtr tracked_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  rclcpp::Time start_time_;
  double person_y_ = -1.5;
  double drone_x_ = 0.0;
  double drone_y_ = 0.0;
  double drone_yaw_ = 0.0;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MovingObstacle>());
  rclcpp::shutdown();
  return 0;
}
