#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "drone_common/grid_utils.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "drone_interfaces/msg/world_objects.hpp"

namespace navigation_pkg {

class LocalMapBuilder : public rclcpp::Node {
public:
  explicit LocalMapBuilder(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("local_map_builder", options) {
    this->declare_parameter("map_size", 40);
    this->declare_parameter("resolution", 0.5);

    pose_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/local_pose", 10, [this](const nav_msgs::msg::Odometry & msg) {
        drone_x_ = msg.pose.pose.position.x;
        drone_y_ = msg.pose.pose.position.y;
        has_pose_ = true;
      });

    world_sub_ = this->create_subscription<drone_interfaces::msg::WorldObjects>(
      "/world_model", 10,
      std::bind(&LocalMapBuilder::world_callback, this, std::placeholders::_1));

    map_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>("/local_map", 10);

    RCLCPP_INFO(this->get_logger(), "LocalMapBuilder started, publishing on /local_map");
  }

private:
  void world_callback(const drone_interfaces::msg::WorldObjects::SharedPtr msg) {
    const int size = std::clamp(static_cast<int>(this->get_parameter("map_size").as_int()), 10, 400);
    const double resolution = std::max(0.05, this->get_parameter("resolution").as_double());
    const double cx = has_pose_ ? drone_x_ : 0.0;
    const double cy = has_pose_ ? drone_y_ : 0.0;

    const double half_extent = (size * resolution) * 0.5;
    const double origin_x = cx - half_extent;
    const double origin_y = cy - half_extent;

    nav_msgs::msg::OccupancyGrid grid;
    grid.header.stamp = this->now();
    grid.header.frame_id = "odom";
    grid.info.resolution = static_cast<float>(resolution);
    grid.info.width = static_cast<uint32_t>(size);
    grid.info.height = static_cast<uint32_t>(size);
    grid.info.origin.position.x = origin_x;
    grid.info.origin.position.y = origin_y;
    grid.info.origin.orientation.w = 1.0;
    grid.data.assign(static_cast<size_t>(size * size), 0);

    for (const auto & obj : msg->objects) {
      int gx = 0, gy = 0;
      drone_common::worldToGrid(grid.info, obj.x_world, obj.y_world, gx, gy);
      const int8_t val = (obj.threat_score >= 0.5f) ? 100 : 75;
      for (int dy = -1; dy <= 1; ++dy) {
        const int ny = gy + dy;
        if (ny < 0 || ny >= size) continue;
        for (int dx = -1; dx <= 1; ++dx) {
          const int nx = gx + dx;
          if (nx < 0 || nx >= size) continue;
          const int8_t cell_val = (dx == 0 && dy == 0) ? val : std::min<int8_t>(val, 50);
          const size_t idx = static_cast<size_t>(ny * size + nx);
          grid.data[idx] = std::max(grid.data[idx], cell_val);
        }
      }
    }

    map_pub_->publish(grid);
  }

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr pose_sub_;
  rclcpp::Subscription<drone_interfaces::msg::WorldObjects>::SharedPtr world_sub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;

  double drone_x_ = 0.0;
  double drone_y_ = 0.0;
  bool has_pose_ = false;
};

}  // namespace navigation_pkg

RCLCPP_COMPONENTS_REGISTER_NODE(navigation_pkg::LocalMapBuilder)
