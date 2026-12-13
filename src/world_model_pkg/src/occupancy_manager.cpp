#include <cmath>
#include <functional>
#include <memory>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "drone_interfaces/msg/world_objects.hpp"

constexpr int GRID_SIZE = 20;

class OccupancyManager : public rclcpp::Node {
public:
  OccupancyManager()
  : Node("occupancy_manager"),
    grid_(GRID_SIZE, std::vector<int>(GRID_SIZE, 0))
  {
    this->declare_parameter("resolution", 1.0);
    this->declare_parameter("high_threat_threshold", 0.5);

    world_sub_ = this->create_subscription<drone_interfaces::msg::WorldObjects>(
      "/world_model", 10,
      std::bind(&OccupancyManager::world_callback, this, std::placeholders::_1));

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", 10, [this](const nav_msgs::msg::Odometry & msg) {
        drone_x_ = msg.pose.pose.position.x;
        drone_y_ = msg.pose.pose.position.y;
      });

    grid_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>("/occupancy_grid", 10);

    RCLCPP_INFO(this->get_logger(), "OccupancyManager started, publishing 20x20 grid on /occupancy_grid");
  }

private:
  void world_callback(const drone_interfaces::msg::WorldObjects::SharedPtr msg) {
    const double resolution = this->get_parameter("resolution").as_double();
    const double high_threat = this->get_parameter("high_threat_threshold").as_double();

    // Reset grid: 0 = free, 1 = occupied, 2 = high threat
    for (auto & row : grid_) {
      std::fill(row.begin(), row.end(), 0);
    }

    const double half_extent = (GRID_SIZE * resolution) * 0.5;
    const double origin_x = drone_x_ - half_extent;
    const double origin_y = drone_y_ - half_extent;

    for (const auto & obj : msg->objects) {
      const int gx = static_cast<int>(std::floor((obj.x_world - origin_x) / resolution));
      const int gy = static_cast<int>(std::floor((obj.y_world - origin_y) / resolution));

      if (gx >= 0 && gx < GRID_SIZE && gy >= 0 && gy < GRID_SIZE) {
        const int cell_val = (obj.threat_score >= high_threat) ? 2 : 1;
        grid_[gy][gx] = std::max(grid_[gy][gx], cell_val);
      }
    }

    nav_msgs::msg::OccupancyGrid occ;
    occ.header.stamp = this->now();
    occ.header.frame_id = "odom";
    occ.info.resolution = static_cast<float>(resolution);
    occ.info.width = GRID_SIZE;
    occ.info.height = GRID_SIZE;
    occ.info.origin.position.x = origin_x;
    occ.info.origin.position.y = origin_y;
    occ.info.origin.orientation.w = 1.0;

    occ.data.resize(GRID_SIZE * GRID_SIZE, 0);
    for (int y = 0; y < GRID_SIZE; ++y) {
      for (int x = 0; x < GRID_SIZE; ++x) {
        const int val = grid_[y][x];
        occ.data[y * GRID_SIZE + x] = (val == 2) ? 100 : (val == 1 ? 50 : 0);
      }
    }

    grid_pub_->publish(occ);
  }

  rclcpp::Subscription<drone_interfaces::msg::WorldObjects>::SharedPtr world_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_pub_;

  std::vector<std::vector<int>> grid_;
  double drone_x_ = 0.0;
  double drone_y_ = 0.0;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OccupancyManager>());
  rclcpp::shutdown();
  return 0;
}
