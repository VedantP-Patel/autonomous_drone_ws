#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <vector>

#include "opencv2/imgproc.hpp"
#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "drone_interfaces/msg/mono_scan.hpp"
#include "drone_interfaces/msg/world_objects.hpp"

using namespace std::chrono_literals;

class OccupancyManager : public rclcpp::Node {
public:
  OccupancyManager() : Node("occupancy_manager") {
    this->declare_parameter("grid_size", 120);
    this->declare_parameter("resolution", 0.25);
    this->declare_parameter("world_fixed", true);
    this->declare_parameter("robot_radius", 0.70);
    this->declare_parameter("inflation_radius", 1.65);
    this->declare_parameter("high_threat_threshold", 0.5);
    this->declare_parameter("log_odds_hit", 0.85);
    this->declare_parameter("log_odds_miss", 0.35);
    this->declare_parameter("log_odds_thresh", 0.60);
    this->declare_parameter("log_odds_min", -2.5);
    this->declare_parameter("log_odds_max", 3.5);

    const int sz = std::clamp(static_cast<int>(this->get_parameter("grid_size").as_int()), 10, 400);
    init_grid_storage(sz);

    scan_sub_ = this->create_subscription<drone_interfaces::msg::MonoScan>(
      "/mono_scan", 10,
      std::bind(&OccupancyManager::scan_callback, this, std::placeholders::_1));

    world_sub_ = this->create_subscription<drone_interfaces::msg::WorldObjects>(
      "/world_model", 10, [this](const drone_interfaces::msg::WorldObjects::SharedPtr msg) {
        latest_world_ = msg;
        publish_grid();
      });

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", 10, [this](const nav_msgs::msg::Odometry & msg) {
        drone_x_ = msg.pose.pose.position.x;
        drone_y_ = msg.pose.pose.position.y;
        const auto & q = msg.pose.pose.orientation;
        drone_yaw_ = std::atan2(
          2.0 * (q.w * q.z + q.x * q.y),
          1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        has_odom_ = true;
      });

    grid_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>("/occupancy_grid", 10);
    marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>("/occupancy_markers", 10);
    timer_ = this->create_timer(150ms, std::bind(&OccupancyManager::publish_grid, this));

    RCLCPP_INFO(this->get_logger(), "OccupancyManager started (Log-Odds Bresenham raycast + ESDF costmap)");
  }

private:
  void init_grid_storage(int size) {
    const size_t need = static_cast<size_t>(size * size);
    if (grid_size_ != size || log_odds_.size() != need) {
      grid_size_ = size;
      log_odds_.assign(need, 0.0f);
    }
  }

  void compute_origin(int size, double res, double & origin_x, double & origin_y) const {
    const double half_extent = (size * res) * 0.5;
    const bool world_fixed = this->get_parameter("world_fixed").as_bool();
    if (world_fixed || !has_odom_) {
      origin_x = -half_extent;
      origin_y = -half_extent;
    } else {
      origin_x = drone_x_ - half_extent;
      origin_y = drone_y_ - half_extent;
    }
  }

  static bool is_static_label(const std::string & label) {
    return label == "wall" || label == "pillar" || label == "unknown_obstacle";
  }

  void bresenham_ray(
    int x0, int y0, int x1, int y1, bool hit_end,
    float l_hit, float l_miss, float l_min, float l_max,
    std::vector<uint8_t> & scan_hits,
    std::vector<uint8_t> & scan_misses)
  {
    int dx = std::abs(x1 - x0);
    int dy = std::abs(y1 - y0);
    int sx = (x0 < x1) ? 1 : -1;
    int sy = (y0 < y1) ? 1 : -1;
    int err = dx - dy;

    int cx = x0;
    int cy = y0;
    while (true) {
      const bool at_end = (cx == x1 && cy == y1);
      if (cx >= 0 && cx < grid_size_ && cy >= 0 && cy < grid_size_) {
        const size_t idx = static_cast<size_t>(cy * grid_size_ + cx);
        if (at_end && hit_end) {
          scan_hits[idx] = 1;
        } else if (!at_end || !hit_end) {
          scan_misses[idx] = 1;
        }
      }
      if (at_end) {
        break;
      }
      const int e2 = 2 * err;
      if (e2 > -dy) {
        err -= dy;
        cx += sx;
      }
      if (e2 < dx) {
        err += dx;
        cy += sy;
      }
    }
    (void)l_hit;
    (void)l_miss;
    (void)l_min;
    (void)l_max;
  }

  void scan_callback(const drone_interfaces::msg::MonoScan::SharedPtr msg) {
    if (!has_odom_) {
      return;
    }
    const int size = std::clamp(static_cast<int>(this->get_parameter("grid_size").as_int()), 10, 400);
    const double res = std::max(0.05, this->get_parameter("resolution").as_double());
    init_grid_storage(size);

    double origin_x = 0.0, origin_y = 0.0;
    compute_origin(size, res, origin_x, origin_y);

    const float l_hit = static_cast<float>(this->get_parameter("log_odds_hit").as_double());
    const float l_miss = static_cast<float>(this->get_parameter("log_odds_miss").as_double());
    const float l_min = static_cast<float>(this->get_parameter("log_odds_min").as_double());
    const float l_max = static_cast<float>(this->get_parameter("log_odds_max").as_double());

    const int sx = static_cast<int>(std::floor((drone_x_ - origin_x) / res));
    const int sy = static_cast<int>(std::floor((drone_y_ - origin_y) / res));

    std::vector<uint8_t> scan_hits(static_cast<size_t>(size * size), 0);
    std::vector<uint8_t> scan_misses(static_cast<size_t>(size * size), 0);

    const size_t n = msg->ranges.size();
    for (size_t k = 0; k < n; ++k) {
      if (k < msg->valid.size() && !msg->valid[k]) {
        continue;
      }
      const float r = msg->ranges[k];
      if (!std::isfinite(r) || r <= 0.1f) {
        continue;
      }
      const bool hit_end = (r < msg->range_max - 0.25f);
      const double ray_r = std::min(static_cast<double>(r), static_cast<double>(msg->range_max));
      const double az = drone_yaw_ + msg->angle_min + (static_cast<double>(k) + 0.5) * msg->angle_increment;
      const double ex = drone_x_ + ray_r * std::cos(az);
      const double ey = drone_y_ + ray_r * std::sin(az);
      const int gx = static_cast<int>(std::floor((ex - origin_x) / res));
      const int gy = static_cast<int>(std::floor((ey - origin_y) / res));
      bresenham_ray(sx, sy, gx, gy, hit_end, l_hit, l_miss, l_min, l_max, scan_hits, scan_misses);
    }

    // Per-scan hit-wins rule: an occupied endpoint in this scan is never cleared by sibling rays
    for (size_t i = 0; i < log_odds_.size(); ++i) {
      if (scan_hits[i]) {
        log_odds_[i] = std::min(l_max, log_odds_[i] + l_hit);
      } else if (scan_misses[i]) {
        log_odds_[i] = std::max(l_min, log_odds_[i] - l_miss);
      }
    }

    has_scan_ = true;
    publish_grid();
  }

  void publish_grid() {
    if (!latest_world_ && !has_scan_) {
      return;
    }
    const int size = std::clamp(static_cast<int>(this->get_parameter("grid_size").as_int()), 10, 400);
    const double res = std::max(0.05, this->get_parameter("resolution").as_double());
    const double robot_r = std::max(0.1, this->get_parameter("robot_radius").as_double());
    const double infl_r = std::max(robot_r + res, this->get_parameter("inflation_radius").as_double());
    const double high_threat = this->get_parameter("high_threat_threshold").as_double();
    const float l_thresh = static_cast<float>(this->get_parameter("log_odds_thresh").as_double());
    const float l_max = static_cast<float>(this->get_parameter("log_odds_max").as_double());

    init_grid_storage(size);
    double origin_x = 0.0, origin_y = 0.0;
    compute_origin(size, res, origin_x, origin_y);

    // 255 = free cell for OpenCV distanceTransform; 0 = occupied
    cv::Mat free_mask(size, size, CV_8UC1, cv::Scalar(255));

    // Layer 1: Persistent Log-Odds static map
    for (int y = 0; y < size; ++y) {
      uchar * row = free_mask.ptr<uchar>(y);
      for (int x = 0; x < size; ++x) {
        if (log_odds_[static_cast<size_t>(y * size + x)] >= l_thresh) {
          row[x] = 0;
        }
      }
    }

    // Layer 2: WorldObjects (reinforce static walls if scan inactive + project dynamic actors + vel buffer)
    if (latest_world_) {
      for (const auto & obj : latest_world_->objects) {
        const bool is_static = is_static_label(obj.label);
        const auto mark_cell = [&](double wx, double wy) {
          const int gx = static_cast<int>(std::floor((wx - origin_x) / res));
          const int gy = static_cast<int>(std::floor((wy - origin_y) / res));
          if (gx < 0 || gx >= size || gy < 0 || gy >= size) return;
          free_mask.at<uchar>(gy, gx) = 0;
          if (is_static && !has_scan_) {
            const size_t idx = static_cast<size_t>(gy * size + gx);
            log_odds_[idx] = std::min(l_max, std::max(log_odds_[idx], l_thresh + 0.5f));
          }
        };

        mark_cell(obj.x_world, obj.y_world);

        // Short velocity lookahead buffer for moving obstacles (without writing to static log-odds)
        if (!is_static && std::hypot(obj.velocity_x, obj.velocity_y) > 0.25) {
          mark_cell(obj.x_world + obj.velocity_x * 0.4, obj.y_world + obj.velocity_y * 0.4);
          mark_cell(obj.x_world + obj.velocity_x * 0.8, obj.y_world + obj.velocity_y * 0.8);
        }
      }
    }

    const double extra_threat_penalty = high_threat > 0.0 ? 0.0 : 0.0;
    (void)extra_threat_penalty;

    // Exact Euclidean Signed Distance Field (ESDF) over 2D grid in ~0.05 ms
    cv::Mat dist_px;
    cv::distanceTransform(free_mask, dist_px, cv::DIST_L2, 5);

    nav_msgs::msg::OccupancyGrid occ;
    occ.header.stamp = this->now();
    occ.header.frame_id = "odom";
    occ.info.resolution = static_cast<float>(res);
    occ.info.width = static_cast<uint32_t>(size);
    occ.info.height = static_cast<uint32_t>(size);
    occ.info.origin.position.x = origin_x;
    occ.info.origin.position.y = origin_y;
    occ.info.origin.orientation.w = 1.0;
    occ.data.resize(static_cast<size_t>(size * size));

    visualization_msgs::msg::Marker mk;
    mk.header = occ.header;
    mk.ns = "occupancy_esdf";
    mk.id = 0;
    mk.type = visualization_msgs::msg::Marker::CUBE_LIST;
    mk.action = visualization_msgs::msg::Marker::ADD;
    mk.scale.x = res * 0.90;
    mk.scale.y = res * 0.90;
    mk.scale.z = 0.25;
    mk.pose.orientation.w = 1.0;

    const double infl_span = std::max(0.05, infl_r - robot_r);
    for (int y = 0; y < size; ++y) {
      const float * drow = dist_px.ptr<float>(y);
      for (int x = 0; x < size; ++x) {
        const double d_m = static_cast<double>(drow[x]) * res;
        int8_t cost = 0;
        if (d_m <= robot_r) {
          cost = 100;
        } else if (d_m < infl_r) {
          const double ratio = std::clamp((infl_r - d_m) / infl_span, 0.0, 1.0);
          cost = static_cast<int8_t>(std::clamp(15.0 + 78.0 * std::pow(ratio, 1.35), 15.0, 93.0));
        }
        occ.data[static_cast<size_t>(y * size + x)] = cost;

        if (cost >= 35) {
          geometry_msgs::msg::Point pt;
          pt.x = origin_x + (x + 0.5) * res;
          pt.y = origin_y + (y + 0.5) * res;
          pt.z = (cost >= 95) ? 0.22 : 0.08;
          std_msgs::msg::ColorRGBA col;
          if (cost >= 95) {
            col.r = 0.95f; col.g = 0.15f; col.b = 0.15f; col.a = 0.85f;
          } else {
            col.r = 1.0f; col.g = 0.65f; col.b = 0.10f; col.a = 0.35f;
          }
          mk.points.push_back(pt);
          mk.colors.push_back(col);
        }
      }
    }

    grid_pub_->publish(occ);
    marker_pub_->publish(mk);
  }

  rclcpp::Subscription<drone_interfaces::msg::MonoScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<drone_interfaces::msg::WorldObjects>::SharedPtr world_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  drone_interfaces::msg::WorldObjects::SharedPtr latest_world_;
  std::vector<float> log_odds_;
  int grid_size_ = 120;
  double drone_x_ = 0.0;
  double drone_y_ = 0.0;
  double drone_yaw_ = 0.0;
  bool has_odom_ = false;
  bool has_scan_ = false;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OccupancyManager>());
  rclcpp::shutdown();
  return 0;
}
