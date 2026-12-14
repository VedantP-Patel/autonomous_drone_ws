#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "opencv2/imgproc.hpp"
#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "drone_interfaces/msg/mono_scan.hpp"
#include "drone_interfaces/msg/world_objects.hpp"

using namespace std::chrono_literals;

struct PoseSample {
  rclcpp::Time stamp;
  double x;
  double y;
  double yaw;
};

class OccupancyManager : public rclcpp::Node {
public:
  OccupancyManager() : Node("occupancy_manager") {
    this->declare_parameter("grid_size", 120);
    this->declare_parameter("resolution", 0.25);
    this->declare_parameter("world_fixed", true);
    this->declare_parameter("robot_radius", 0.55);
    this->declare_parameter("inflation_radius", 1.45);
    this->declare_parameter("high_threat_threshold", 0.5);
    this->declare_parameter("log_odds_hit", 0.42);
    this->declare_parameter("log_odds_miss", 0.45);
    this->declare_parameter("log_odds_thresh", 0.80);
    this->declare_parameter("log_odds_min", -2.0);
    this->declare_parameter("log_odds_max", 3.0);
    this->declare_parameter("pose_topic", "/odom");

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
      this->get_parameter("pose_topic").as_string(), 10, [this](const nav_msgs::msg::Odometry & msg) {
        drone_x_ = msg.pose.pose.position.x;
        drone_y_ = msg.pose.pose.position.y;
        const auto & q = msg.pose.pose.orientation;
        drone_yaw_ = std::atan2(
          2.0 * (q.w * q.z + q.x * q.y),
          1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        has_odom_ = true;

        const rclcpp::Time ts = (msg.header.stamp.sec == 0 && msg.header.stamp.nanosec == 0)
          ? this->now()
          : rclcpp::Time(msg.header.stamp);
        pose_history_.push_back({ts, drone_x_, drone_y_, drone_yaw_});
        while (pose_history_.size() > 60) {
          pose_history_.pop_front();
        }
      });

    grid_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>("/occupancy_grid", 10);
    marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>("/occupancy_markers", 10);
    timer_ = this->create_timer(150ms, std::bind(&OccupancyManager::publish_grid, this));

    RCLCPP_INFO(
      this->get_logger(),
      "OccupancyManager started (pose-synced Log-Odds raycast + ESDF + 3-tier /occupancy_markers)");
  }

private:
  void init_grid_storage(int size) {
    const size_t need = static_cast<size_t>(size * size);
    if (grid_size_ != size || log_odds_.size() != need) {
      grid_size_ = size;
      log_odds_.assign(need, 0.0f);
    }
  }

  static double unwrap_angle_diff(double a, double b) {
    constexpr double kPi = 3.14159265358979323846;
    double d = a - b;
    while (d > kPi) d -= 2.0 * kPi;
    while (d < -kPi) d += 2.0 * kPi;
    return d;
  }

  void lookup_pose(const rclcpp::Time & stamp, double & px, double & py, double & pyaw) const {
    px = drone_x_;
    py = drone_y_;
    pyaw = drone_yaw_;
    if (pose_history_.empty() || stamp.nanoseconds() == 0) {
      return;
    }
    if (stamp <= pose_history_.front().stamp) {
      if ((pose_history_.front().stamp - stamp).seconds() < 1.0) {
        px = pose_history_.front().x;
        py = pose_history_.front().y;
        pyaw = pose_history_.front().yaw;
      }
      return;
    }
    if (stamp >= pose_history_.back().stamp) {
      return;
    }
    for (size_t i = 1; i < pose_history_.size(); ++i) {
      if (pose_history_[i].stamp >= stamp) {
        const auto & p0 = pose_history_[i - 1];
        const auto & p1 = pose_history_[i];
        const double span = (p1.stamp - p0.stamp).seconds();
        const double alpha = (span > 1e-6) ? std::clamp((stamp - p0.stamp).seconds() / span, 0.0, 1.0) : 1.0;
        px = p0.x + alpha * (p1.x - p0.x);
        py = p0.y + alpha * (p1.y - p0.y);
        pyaw = p0.yaw + alpha * unwrap_angle_diff(p1.yaw, p0.yaw);
        return;
      }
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
    std::vector<uint8_t> & scan_hits,
    std::vector<uint8_t> & scan_misses) const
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

    double px = 0.0, py = 0.0, pyaw = 0.0;
    lookup_pose(rclcpp::Time(msg->header.stamp), px, py, pyaw);

    const float l_hit = static_cast<float>(this->get_parameter("log_odds_hit").as_double());
    const float l_miss = static_cast<float>(this->get_parameter("log_odds_miss").as_double());
    const float l_min = static_cast<float>(this->get_parameter("log_odds_min").as_double());
    const float l_max = static_cast<float>(this->get_parameter("log_odds_max").as_double());

    const int sx = static_cast<int>(std::floor((px - origin_x) / res));
    const int sy = static_cast<int>(std::floor((py - origin_y) / res));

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
      const double az = pyaw + msg->angle_min + (static_cast<double>(k) + 0.5) * msg->angle_increment;
      const double ex = px + ray_r * std::cos(az);
      const double ey = py + ray_r * std::sin(az);
      const int gx = static_cast<int>(std::floor((ex - origin_x) / res));
      const int gy = static_cast<int>(std::floor((ey - origin_y) / res));
      bresenham_ray(sx, sy, gx, gy, hit_end, scan_hits, scan_misses);
    }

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
    const float l_thresh = static_cast<float>(this->get_parameter("log_odds_thresh").as_double());
    const float l_max = static_cast<float>(this->get_parameter("log_odds_max").as_double());

    init_grid_storage(size);
    double origin_x = 0.0, origin_y = 0.0;
    compute_origin(size, res, origin_x, origin_y);

    // 255 = free cell for OpenCV distanceTransform; 0 = true occupied core
    cv::Mat free_mask(size, size, CV_8UC1, cv::Scalar(255));

    // Layer 1: Confirmed Log-Odds static map (>=2 consistent frames)
    for (int y = 0; y < size; ++y) {
      uchar * row = free_mask.ptr<uchar>(y);
      for (int x = 0; x < size; ++x) {
        if (log_odds_[static_cast<size_t>(y * size + x)] >= l_thresh) {
          row[x] = 0;
        }
      }
    }

    // Layer 2: Dynamic actors (+ static fallback strictly when /mono_scan is absent in unit tests)
    if (latest_world_) {
      for (const auto & obj : latest_world_->objects) {
        const bool is_static = is_static_label(obj.label);
        if (is_static && has_scan_) {
          // Never re-stamp static WorldObjects over raycast-cleared free space!
          continue;
        }
        if (obj.distance > 10.0f) {
          continue;
        }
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
        if (!is_static && std::hypot(obj.velocity_x, obj.velocity_y) > 0.25) {
          mark_cell(obj.x_world + obj.velocity_x * 0.35, obj.y_world + obj.velocity_y * 0.35);
        }
      }
    }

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
    mk.scale.x = res * 0.88;
    mk.scale.y = res * 0.88;
    mk.scale.z = 0.22;
    mk.pose.orientation.w = 1.0;

    const double infl_span = std::max(0.05, infl_r - robot_r);
    for (int y = 0; y < size; ++y) {
      const float * drow = dist_px.ptr<float>(y);
      const uchar * frow = free_mask.ptr<uchar>(y);
      for (int x = 0; x < size; ++x) {
        const double d_m = static_cast<double>(drow[x]) * res;
        int8_t cost = 0;
        if (frow[x] == 0) {
          cost = 100;  // Hard physical obstacle core (strictly untraversable)
        } else if (d_m <= robot_r) {
          // Soft lethal buffer (95..99) allows radial outward escape without wall-tunneling
          const double t = std::clamp(d_m / std::max(0.05, robot_r), 0.0, 1.0);
          cost = static_cast<int8_t>(std::clamp(std::round(99.0 - 4.0 * t), 95.0, 99.0));
        } else if (d_m < infl_r) {
          const double ratio = std::clamp((infl_r - d_m) / infl_span, 0.0, 1.0);
          cost = static_cast<int8_t>(std::clamp(15.0 + 78.0 * std::pow(ratio, 1.35), 15.0, 93.0));
        }
        occ.data[static_cast<size_t>(y * size + x)] = cost;

        // 3-tier crisp RViz markers: tall bright Red for true occupied walls vs translucent Coral/Amber buffer
        if (frow[x] == 0 || cost >= 50) {
          geometry_msgs::msg::Point pt;
          pt.x = origin_x + (x + 0.5) * res;
          pt.y = origin_y + (y + 0.5) * res;
          std_msgs::msg::ColorRGBA col;
          if (frow[x] == 0) {
            pt.z = 0.28;
            col.r = 0.95f; col.g = 0.12f; col.b = 0.12f; col.a = 0.92f;
          } else if (cost >= 95) {
            pt.z = 0.10;
            col.r = 0.95f; col.g = 0.42f; col.b = 0.10f; col.a = 0.35f;
          } else {
            pt.z = 0.02;
            col.r = 1.0f; col.g = 0.72f; col.b = 0.12f; col.a = 0.16f;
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
  std::deque<PoseSample> pose_history_;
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
