#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "drone_interfaces/msg/world_objects.hpp"

using namespace std::chrono_literals;

class OccupancyManager : public rclcpp::Node {
public:
  OccupancyManager() : Node("occupancy_manager") {
    this->declare_parameter("grid_size", 120);
    this->declare_parameter("resolution", 0.25);
    this->declare_parameter("robot_radius", 0.45);
    this->declare_parameter("inflation_radius", 1.15);
    this->declare_parameter("high_threat_threshold", 0.5);

    world_sub_ = this->create_subscription<drone_interfaces::msg::WorldObjects>(
      "/world_model", 10, [this](const drone_interfaces::msg::WorldObjects::SharedPtr msg) {
        latest_world_ = msg;
        publish_grid();
      });

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", 10, [this](const nav_msgs::msg::Odometry & msg) {
        drone_x_ = msg.pose.pose.position.x;
        drone_y_ = msg.pose.pose.position.y;
        has_odom_ = true;
      });

    grid_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>("/occupancy_grid", 10);
    timer_ = this->create_timer(200ms, std::bind(&OccupancyManager::publish_grid, this));

    RCLCPP_INFO(this->get_logger(), "OccupancyManager started (inflated rolling costmap on /occupancy_grid)");
  }

private:
  void publish_grid() {
    if (!latest_world_) {
      return;
    }
    const int size = std::clamp(static_cast<int>(this->get_parameter("grid_size").as_int()), 10, 400);
    const double res = std::max(0.05, this->get_parameter("resolution").as_double());
    const double robot_r = std::max(0.1, this->get_parameter("robot_radius").as_double());
    const double infl_r = std::max(robot_r, this->get_parameter("inflation_radius").as_double());
    const double high_threat = this->get_parameter("high_threat_threshold").as_double();

    const double cx = has_odom_ ? drone_x_ : 0.0;
    const double cy = has_odom_ ? drone_y_ : 0.0;
    const double half_extent = (size * res) * 0.5;
    const double origin_x = cx - half_extent;
    const double origin_y = cy - half_extent;

    nav_msgs::msg::OccupancyGrid occ;
    occ.header.stamp = this->now();
    occ.header.frame_id = "odom";
    occ.info.resolution = static_cast<float>(res);
    occ.info.width = static_cast<uint32_t>(size);
    occ.info.height = static_cast<uint32_t>(size);
    occ.info.origin.position.x = origin_x;
    occ.info.origin.position.y = origin_y;
    occ.info.origin.orientation.w = 1.0;
    occ.data.assign(static_cast<size_t>(size * size), 0);

    const int infl_cells = static_cast<int>(std::ceil(infl_r / res));

    for (const auto & obj : latest_world_->objects) {
      const int gx = static_cast<int>(std::floor((obj.x_world - origin_x) / res));
      const int gy = static_cast<int>(std::floor((obj.y_world - origin_y) / res));
      if (gx < 0 || gx >= size || gy < 0 || gy >= size) {
        continue;
      }

      const bool lethal_threat = (obj.threat_score >= high_threat);
      for (int dy = -infl_cells; dy <= infl_cells; ++dy) {
        const int ny = gy + dy;
        if (ny < 0 || ny >= size) continue;
        for (int dx = -infl_cells; dx <= infl_cells; ++dx) {
          const int nx = gx + dx;
          if (nx < 0 || nx >= size) continue;
          const double d = std::hypot(dx * res, dy * res);
          if (d > infl_r) continue;

          int8_t cost = 0;
          if (d <= robot_r) {
            cost = 100;
          } else {
            const double ratio = 1.0 - (d - robot_r) / std::max(0.01, infl_r - robot_r);
            cost = static_cast<int8_t>(std::clamp(20.0 + 75.0 * ratio, 20.0, 95.0));
            if (lethal_threat && d <= robot_r + res) {
              cost = 100;
            }
          }
          auto & cell = occ.data[static_cast<size_t>(ny * size + nx)];
          cell = std::max(cell, cost);
        }
      }
    }

    grid_pub_->publish(occ);
  }

  rclcpp::Subscription<drone_interfaces::msg::WorldObjects>::SharedPtr world_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  drone_interfaces::msg::WorldObjects::SharedPtr latest_world_;
  double drone_x_ = 0.0;
  double drone_y_ = 0.0;
  bool has_odom_ = false;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OccupancyManager>());
  rclcpp::shutdown();
  return 0;
}
