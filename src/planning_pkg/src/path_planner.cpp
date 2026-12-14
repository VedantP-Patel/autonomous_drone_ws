#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <queue>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"

using namespace std::chrono_literals;

class PathPlanner : public rclcpp::Node {
public:
  PathPlanner() : Node("path_planner") {
    this->declare_parameter("lethal_cost_threshold", 95);
    this->declare_parameter("los_cost_threshold", 58);
    this->declare_parameter("replan_cost_threshold", 72);
    this->declare_parameter("lookahead_distance", 1.45);
    this->declare_parameter("replan_improvement_ratio", 0.88);
    this->declare_parameter("esdf_weight", 0.18);
    this->declare_parameter("pose_topic", "/odom");

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      this->get_parameter("pose_topic").as_string(), 10, [this](const nav_msgs::msg::Odometry & msg) {
        current_pos_ = msg.pose.pose.position;
        has_odom_ = true;
      });

    waypoint_sub_ = this->create_subscription<geometry_msgs::msg::Point>(
      "/mission_waypoint", 10, [this](const geometry_msgs::msg::Point & msg) {
        const double d = std::hypot(msg.x - mission_waypoint_.x, msg.y - mission_waypoint_.y);
        mission_waypoint_ = msg;
        if (!has_waypoint_ || d > 0.25) {
          active_waypoints_.clear();
        }
        has_waypoint_ = true;
      });

    grid_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/occupancy_grid", 10, [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
        latest_grid_ = msg;
      });

    path_pub_ = this->create_publisher<nav_msgs::msg::Path>("/planned_path", 10);
    safe_wp_pub_ = this->create_publisher<geometry_msgs::msg::PointStamped>("/safe_waypoint", 10);

    timer_ = this->create_timer(100ms, std::bind(&PathPlanner::plan_step, this));
    RCLCPP_INFO(this->get_logger(), "PathPlanner started (10Hz ESDF-weighted A* + cubic B-spline smoother)");
  }

private:
  bool world_to_grid(
    const nav_msgs::msg::OccupancyGrid & g,
    double wx, double wy, int & gx, int & gy) const
  {
    gx = static_cast<int>(std::floor((wx - g.info.origin.position.x) / g.info.resolution));
    gy = static_cast<int>(std::floor((wy - g.info.origin.position.y) / g.info.resolution));
    return gx >= 0 && gx < static_cast<int>(g.info.width) &&
           gy >= 0 && gy < static_cast<int>(g.info.height);
  }

  geometry_msgs::msg::Point grid_to_world(
    const nav_msgs::msg::OccupancyGrid & g, int gx, int gy, double z) const
  {
    geometry_msgs::msg::Point p;
    p.x = g.info.origin.position.x + (gx + 0.5) * g.info.resolution;
    p.y = g.info.origin.position.y + (gy + 0.5) * g.info.resolution;
    p.z = z;
    return p;
  }

  int8_t cell_cost(const nav_msgs::msg::OccupancyGrid & g, int gx, int gy) const {
    return g.data[static_cast<size_t>(gy * static_cast<int>(g.info.width) + gx)];
  }

  bool line_of_sight_free(
    const nav_msgs::msg::OccupancyGrid & g,
    const geometry_msgs::msg::Point & a,
    const geometry_msgs::msg::Point & b,
    int max_allowed_cost) const
  {
    const double dist = std::hypot(b.x - a.x, b.y - a.y);
    const double step = std::max(0.05, g.info.resolution * 0.5);
    const int n = std::max(1, static_cast<int>(std::ceil(dist / step)));
    for (int i = 1; i <= n; ++i) {
      const double t = static_cast<double>(i) / static_cast<double>(n);
      int gx = 0, gy = 0;
      if (world_to_grid(g, a.x + t * (b.x - a.x), a.y + t * (b.y - a.y), gx, gy)) {
        if (cell_cost(g, gx, gy) >= max_allowed_cost) {
          return false;
        }
      }
    }
    return true;
  }

  double path_score(
    const nav_msgs::msg::OccupancyGrid & g,
    const std::vector<geometry_msgs::msg::Point> & pts) const
  {
    double total = 0.0;
    for (size_t i = 1; i < pts.size(); ++i) {
      const double seg = std::hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y);
      int gx = 0, gy = 0;
      double c_mid = 0.0;
      if (world_to_grid(g, 0.5 * (pts[i].x + pts[i - 1].x), 0.5 * (pts[i].y + pts[i - 1].y), gx, gy)) {
        c_mid = static_cast<double>(std::max<int8_t>(0, cell_cost(g, gx, gy)));
      }
      total += seg * (1.0 + 0.04 * c_mid);
    }
    return total;
  }

  std::vector<geometry_msgs::msg::Point> smooth_bspline(
    const nav_msgs::msg::OccupancyGrid & g,
    const std::vector<geometry_msgs::msg::Point> & poly,
    int lethal) const
  {
    if (poly.size() <= 2) {
      return poly;
    }

    // Subdivide long segments so the uniform cubic B-spline stays tight on long corridors
    std::vector<geometry_msgs::msg::Point> ctrl;
    ctrl.push_back(poly.front());
    for (size_t i = 0; i + 1 < poly.size(); ++i) {
      const auto & a = poly[i];
      const auto & b = poly[i + 1];
      const double seg = std::hypot(b.x - a.x, b.y - a.y);
      const int subs = std::max(1, static_cast<int>(std::ceil(seg / 1.2)));
      for (int s = 1; s <= subs; ++s) {
        const double t = static_cast<double>(s) / static_cast<double>(subs);
        geometry_msgs::msg::Point p;
        p.x = a.x + t * (b.x - a.x);
        p.y = a.y + t * (b.y - a.y);
        p.z = a.z + t * (b.z - a.z);
        ctrl.push_back(p);
      }
    }
    if (ctrl.size() < 4) {
      return poly;
    }

    // Pad endpoints twice so the curve starts and ends smoothly at P0 and Pn
    std::vector<geometry_msgs::msg::Point> padded;
    padded.reserve(ctrl.size() + 2);
    padded.push_back(ctrl.front());
    padded.insert(padded.end(), ctrl.begin(), ctrl.end());
    padded.push_back(ctrl.back());

    std::vector<geometry_msgs::msg::Point> spline;
    spline.push_back(poly.front());
    constexpr int kSamplesPerSpan = 3;
    for (size_t i = 0; i + 3 < padded.size(); ++i) {
      const auto & p0 = padded[i];
      const auto & p1 = padded[i + 1];
      const auto & p2 = padded[i + 2];
      const auto & p3 = padded[i + 3];
      for (int s = 1; s <= kSamplesPerSpan; ++s) {
        const double u = static_cast<double>(s) / static_cast<double>(kSamplesPerSpan);
        const double om = 1.0 - u;
        const double b0 = (om * om * om) / 6.0;
        const double b1 = (3.0 * u * u * u - 6.0 * u * u + 4.0) / 6.0;
        const double b2 = (-3.0 * u * u * u + 3.0 * u * u + 3.0 * u + 1.0) / 6.0;
        const double b3 = (u * u * u) / 6.0;

        geometry_msgs::msg::Point q;
        q.x = b0 * p0.x + b1 * p1.x + b2 * p2.x + b3 * p3.x;
        q.y = b0 * p0.y + b1 * p1.y + b2 * p2.y + b3 * p3.y;
        q.z = b0 * p0.z + b1 * p1.z + b2 * p2.z + b3 * p3.z;

        int gx = 0, gy = 0;
        if (world_to_grid(g, q.x, q.y, gx, gy) && cell_cost(g, gx, gy) >= lethal) {
          // Curve sample clipped an inflated edge: fall back to safe LoS polyline
          return poly;
        }
        if (std::hypot(q.x - spline.back().x, q.y - spline.back().y) >= 0.20) {
          spline.push_back(q);
        }
      }
    }
    if (std::hypot(poly.back().x - spline.back().x, poly.back().y - spline.back().y) > 0.05) {
      spline.push_back(poly.back());
    }
    return spline;
  }

  bool run_astar(
    const nav_msgs::msg::OccupancyGrid & g,
    const geometry_msgs::msg::Point & goal_world,
    int lethal,
    int los_thresh,
    double esdf_weight,
    std::vector<geometry_msgs::msg::Point> & out_pts) const
  {
    const int w = static_cast<int>(g.info.width);
    const int h = static_cast<int>(g.info.height);
    int sx = 0, sy = 0, gx = 0, gy = 0;
    if (!world_to_grid(g, current_pos_.x, current_pos_.y, sx, sy)) {
      return false;
    }

    geometry_msgs::msg::Point clamped_goal = goal_world;
    if (!world_to_grid(g, goal_world.x, goal_world.y, gx, gy)) {
      const double half_w = w * g.info.resolution * 0.45;
      const double half_h = h * g.info.resolution * 0.45;
      const double center_x = g.info.origin.position.x + w * g.info.resolution * 0.5;
      const double center_y = g.info.origin.position.y + h * g.info.resolution * 0.5;
      const double dx = goal_world.x - center_x;
      const double dy = goal_world.y - center_y;
      const double scale = std::max(std::abs(dx) / half_w, std::abs(dy) / half_h);
      if (scale > 1.0) {
        clamped_goal.x = center_x + dx / scale;
        clamped_goal.y = center_y + dy / scale;
      }
      if (!world_to_grid(g, clamped_goal.x, clamped_goal.y, gx, gy)) {
        return false;
      }
    }

    bool goal_snapped = false;
    if (cell_cost(g, gx, gy) >= lethal) {
      bool found = false;
      for (int r = 1; r <= 10 && !found; ++r) {
        for (int dy = -r; dy <= r && !found; ++dy) {
          for (int dx = -r; dx <= r && !found; ++dx) {
            const int nx = gx + dx, ny = gy + dy;
            if (nx >= 0 && nx < w && ny >= 0 && ny < h && cell_cost(g, nx, ny) < lethal) {
              gx = nx;
              gy = ny;
              found = true;
              goal_snapped = true;
            }
          }
        }
      }
    }

    const int n_cells = w * h;
    std::vector<double> g_score(static_cast<size_t>(n_cells), std::numeric_limits<double>::infinity());
    std::vector<int> parent(static_cast<size_t>(n_cells), -1);
    std::vector<bool> closed(static_cast<size_t>(n_cells), false);

    struct NodeEntry {
      double f;
      int idx;
      bool operator>(const NodeEntry & o) const { return f > o.f; }
    };
    std::priority_queue<NodeEntry, std::vector<NodeEntry>, std::greater<NodeEntry>> open;

    const int start_idx = sy * w + sx;
    const int goal_idx = gy * w + gx;
    const bool started_in_lethal = (cell_cost(g, sx, sy) >= lethal);
    g_score[static_cast<size_t>(start_idx)] = 0.0;
    open.push({std::hypot(gx - sx, gy - sy), start_idx});

    constexpr int dxs[8] = {1, -1, 0, 0, 1, 1, -1, -1};
    constexpr int dys[8] = {0, 0, 1, -1, 1, -1, 1, -1};
    constexpr double step_costs[8] = {1.0, 1.0, 1.0, 1.0, 1.4142, 1.4142, 1.4142, 1.4142};

    bool reached = false;
    while (!open.empty()) {
      const auto cur = open.top();
      open.pop();
      if (cur.idx == goal_idx) {
        reached = true;
        break;
      }
      if (closed[static_cast<size_t>(cur.idx)]) continue;
      closed[static_cast<size_t>(cur.idx)] = true;

      const int cx = cur.idx % w;
      const int cy = cur.idx / w;
      const int8_t cur_c = cell_cost(g, cx, cy);
      for (int k = 0; k < 8; ++k) {
        const int nx = cx + dxs[k];
        const int ny = cy + dys[k];
        if (nx < 0 || nx >= w || ny < 0 || ny >= h) continue;
        const int n_idx = ny * w + nx;
        if (closed[static_cast<size_t>(n_idx)]) continue;

        const int8_t c = cell_cost(g, nx, ny);
        // Never traverse raw physical wall cores (c == 100); inside buffer (95..99), step strictly outward
        const bool escaping_start =
          started_in_lethal && (cur_c >= lethal) &&
          (c < 100) && (c <= cur_c) &&
          (std::hypot(nx - sx, ny - sy) <= 3.5);
        if (c >= lethal && !escaping_start) {
          continue;
        }
        const double escape_penalty = (c >= lethal) ? 45.0 : 0.0;
        const double penalty = 1.0 + esdf_weight * static_cast<double>(std::max<int8_t>(0, c)) + escape_penalty;
        const double tentative = g_score[static_cast<size_t>(cur.idx)] + step_costs[k] * penalty;
        if (tentative < g_score[static_cast<size_t>(n_idx)]) {
          g_score[static_cast<size_t>(n_idx)] = tentative;
          parent[static_cast<size_t>(n_idx)] = cur.idx;
          open.push({tentative + std::hypot(gx - nx, gy - ny), n_idx});
        }
      }
    }

    if (!reached) {
      return false;
    }

    std::vector<geometry_msgs::msg::Point> raw;
    for (int idx = goal_idx; idx != -1; idx = parent[static_cast<size_t>(idx)]) {
      raw.push_back(grid_to_world(g, idx % w, idx / w, goal_world.z));
      if (idx == start_idx) break;
    }
    std::reverse(raw.begin(), raw.end());
    if (!raw.empty()) {
      raw.front() = current_pos_;
      if (!goal_snapped && clamped_goal.x == goal_world.x && clamped_goal.y == goal_world.y) {
        raw.back() = goal_world;
      }
    }

    // Line-of-sight string pulling preserving ESDF clearance margin
    std::vector<geometry_msgs::msg::Point> los_pts;
    if (!raw.empty()) {
      size_t anchor = 0;
      los_pts.push_back(raw[0]);
      while (anchor + 1 < raw.size()) {
        size_t furthest = anchor + 1;
        for (size_t probe = raw.size() - 1; probe > anchor + 1; --probe) {
          if (line_of_sight_free(g, raw[anchor], raw[probe], los_thresh)) {
            furthest = probe;
            break;
          }
        }
        los_pts.push_back(raw[furthest]);
        anchor = furthest;
      }
      if (!goal_snapped && (clamped_goal.x != goal_world.x || clamped_goal.y != goal_world.y)) {
        los_pts.push_back(goal_world);
      }
    }

    out_pts = smooth_bspline(g, los_pts, lethal);
    // Guarantee B-spline / LoS output never crosses raw wall cores (cost >= 100)
    for (size_t i = 0; i + 1 < out_pts.size(); ++i) {
      if (!line_of_sight_free(g, out_pts[i], out_pts[i + 1], 100)) {
        out_pts = std::move(raw);
        break;
      }
    }
    return !out_pts.empty();
  }

  void plan_step() {
    if (!has_odom_ || !has_waypoint_) {
      return;
    }

    const int lethal = static_cast<int>(this->get_parameter("lethal_cost_threshold").as_int());
    const int los_thresh = static_cast<int>(this->get_parameter("los_cost_threshold").as_int());
    const int replan_cost = static_cast<int>(this->get_parameter("replan_cost_threshold").as_int());
    const double lookahead = this->get_parameter("lookahead_distance").as_double();
    const double improve_ratio = this->get_parameter("replan_improvement_ratio").as_double();
    const double esdf_w = this->get_parameter("esdf_weight").as_double();

    std::vector<geometry_msgs::msg::Point> candidate;
    if (latest_grid_ && run_astar(*latest_grid_, mission_waypoint_, lethal, los_thresh, esdf_w, candidate)) {
      bool existing_valid = active_waypoints_.size() >= 2;
      if (existing_valid) {
        // Replan if active path dips into high-cost ESDF band or drone drifted > 1.2m off path
        double min_d = std::numeric_limits<double>::infinity();
        for (size_t i = 0; i < active_waypoints_.size(); ++i) {
          min_d = std::min(min_d, std::hypot(active_waypoints_[i].x - current_pos_.x, active_waypoints_[i].y - current_pos_.y));
          if (i > 0 && !line_of_sight_free(*latest_grid_, active_waypoints_[i - 1], active_waypoints_[i], replan_cost)) {
            existing_valid = false;
            break;
          }
        }
        if (min_d > 1.2) {
          existing_valid = false;
        }
      }
      if (!existing_valid || path_score(*latest_grid_, candidate) < improve_ratio * path_score(*latest_grid_, active_waypoints_)) {
        active_waypoints_ = std::move(candidate);
      }
    } else if (active_waypoints_.empty()) {
      active_waypoints_ = {current_pos_, mission_waypoint_};
    }

    const auto stamp = this->now();
    nav_msgs::msg::Path path_msg;
    path_msg.header.stamp = stamp;
    path_msg.header.frame_id = "odom";
    for (const auto & pt : active_waypoints_) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header = path_msg.header;
      ps.pose.position = pt;
      ps.pose.orientation.w = 1.0;
      path_msg.poses.push_back(ps);
    }
    path_pub_->publish(path_msg);

    // Pick lookahead carrot along smooth path starting from nearest path vertex
    size_t closest_idx = 0;
    double best_d = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < active_waypoints_.size(); ++i) {
      const double d = std::hypot(active_waypoints_[i].x - current_pos_.x, active_waypoints_[i].y - current_pos_.y);
      if (d < best_d) {
        best_d = d;
        closest_idx = i;
      }
    }

    geometry_msgs::msg::Point carrot = mission_waypoint_;
    for (size_t i = closest_idx + 1; i < active_waypoints_.size(); ++i) {
      const double d = std::hypot(active_waypoints_[i].x - current_pos_.x, active_waypoints_[i].y - current_pos_.y);
      carrot = active_waypoints_[i];
      if (d >= lookahead) {
        break;
      }
    }

    geometry_msgs::msg::PointStamped safe_wp;
    safe_wp.header = path_msg.header;
    safe_wp.point = carrot;
    safe_wp_pub_->publish(safe_wp);
  }

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Point>::SharedPtr waypoint_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_sub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr safe_wp_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  nav_msgs::msg::OccupancyGrid::SharedPtr latest_grid_;
  geometry_msgs::msg::Point current_pos_{};
  geometry_msgs::msg::Point mission_waypoint_{};
  std::vector<geometry_msgs::msg::Point> active_waypoints_;
  bool has_odom_ = false;
  bool has_waypoint_ = false;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PathPlanner>());
  rclcpp::shutdown();
  return 0;
}
