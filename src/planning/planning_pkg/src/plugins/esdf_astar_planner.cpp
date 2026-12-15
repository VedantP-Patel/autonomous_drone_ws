// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#include "planning_pkg/esdf_astar_planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <utility>

#include "drone_common/grid_utils.hpp"
#include "planning_pkg/path_smoother.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace planning_pkg
{

namespace
{

bool evaluateTransition(
  int nx, int ny, int w, int sx, int sy,
  int8_t cur_cost, bool started_in_lethal, double cur_z,
  double step_len_cells, double goal_z,
  const nav_msgs::msg::OccupancyGrid & g,
  const drone_interfaces::msg::HeightMapGrid * hm,
  const PlannerConfig & cfg,
  double & step_cost_out, double & next_z_out)
{
  const size_t n_idx = static_cast<size_t>(ny) * static_cast<size_t>(w) + static_cast<size_t>(nx);
  const int8_t c = g.data[n_idx];
  const float tz = (hm != nullptr && n_idx < hm->terrain_z.size()) ? hm->terrain_z[n_idx] : 0.0f;
  const float top_z =
    (hm != nullptr && n_idx < hm->obstacle_top_z.size()) ? hm->obstacle_top_z[n_idx] : 99.0f;
  const double z_cruise = std::max(goal_z, static_cast<double>(tz) + cfg.desired_agl);

  const bool escaping_start =
    started_in_lethal && (cur_cost >= cfg.lethal_cost_threshold) &&
    (c < 100) && (c <= cur_cost) && (std::hypot(nx - sx, ny - sy) <= 3.5);

  const bool climbable =
    (hm != nullptr && !hm->terrain_z.empty() && top_z > tz + 0.05f &&
    top_z < tz + cfg.max_climb_agl);

  double low_cost = std::numeric_limits<double>::infinity();
  const double low_z = std::max(z_cruise, static_cast<double>(tz) + cfg.min_agl);
  if (c < cfg.lethal_cost_threshold || escaping_start) {
    const double escape_pen = (c >= cfg.lethal_cost_threshold) ? 45.0 : 0.0;
    const double excess = std::max(0.0, static_cast<double>(c) - 20.0) / 80.0;
    const double esdf_pen =
      1.0 + cfg.esdf_weight * static_cast<double>(std::max<int8_t>(0, c)) +
      cfg.esdf_quad_weight * excess * excess + escape_pen;
    const double dz = std::abs(low_z - cur_z);
    low_cost = step_len_cells * esdf_pen + 0.35 * cfg.climb_weight * dz;
  }

  double climb_cost = std::numeric_limits<double>::infinity();
  double climb_z = low_z;
  if (climbable) {
    const double req_z = std::max(z_cruise, static_cast<double>(top_z) + cfg.vertical_clearance);
    if (req_z <= static_cast<double>(tz) + cfg.max_climb_agl + cfg.vertical_clearance) {
      climb_z = req_z;
      const double climb_dz = std::max(0.0, req_z - cur_z);
      constexpr double climb_pen = 1.25;
      climb_cost = step_len_cells * climb_pen + cfg.climb_weight * climb_dz;
    }
  }

  if (!std::isfinite(low_cost) && !std::isfinite(climb_cost)) {
    return false;
  }
  if (climb_cost < low_cost) {
    step_cost_out = climb_cost;
    next_z_out = climb_z;
  } else {
    step_cost_out = low_cost;
    next_z_out = low_z;
  }
  return true;
}

}  // namespace

void EsdfAStarPlanner::configure(const PlannerConfig & config)
{
  config_ = config;
}

bool EsdfAStarPlanner::makePlan(
  const nav_msgs::msg::OccupancyGrid & grid,
  const geometry_msgs::msg::Point & start,
  const geometry_msgs::msg::Point & goal,
  std::vector<geometry_msgs::msg::Point> & out_path)
{
  return makePlanWithHeight(grid, nullptr, start, goal, out_path);
}

bool EsdfAStarPlanner::makePlanWithHeight(
  const nav_msgs::msg::OccupancyGrid & g,
  const drone_interfaces::msg::HeightMapGrid * height_map,
  const geometry_msgs::msg::Point & start,
  const geometry_msgs::msg::Point & goal_world,
  std::vector<geometry_msgs::msg::Point> & out_path)
{
  const int w = static_cast<int>(g.info.width);
  const int h = static_cast<int>(g.info.height);
  if (w <= 0 || h <= 0 || g.info.resolution <= 0.0f) {
    return false;
  }

  int sx = 0, sy = 0, gx = 0, gy = 0;
  if (!drone_common::worldToGrid(g.info, start.x, start.y, sx, sy)) {
    sx = std::clamp(
      static_cast<int>(std::floor((start.x - g.info.origin.position.x) / g.info.resolution)),
      0, w - 1);
    sy = std::clamp(
      static_cast<int>(std::floor((start.y - g.info.origin.position.y) / g.info.resolution)),
      0, h - 1);
  }

  geometry_msgs::msg::Point clamped_goal = goal_world;
  if (!drone_common::worldToGrid(g.info, goal_world.x, goal_world.y, gx, gy)) {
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
    if (!drone_common::worldToGrid(g.info, clamped_goal.x, clamped_goal.y, gx, gy)) {
      return false;
    }
  }

  const auto cell_cost = [&](int x, int y) -> int8_t {
    return g.data[static_cast<size_t>(y) * static_cast<size_t>(w) + static_cast<size_t>(x)];
  };

  bool goal_snapped = false;
  if (cell_cost(gx, gy) >= config_.lethal_cost_threshold) {
    bool found = false;
    for (int r = 1; r <= 10 && !found; ++r) {
      for (int dy = -r; dy <= r && !found; ++dy) {
        for (int dx = -r; dx <= r && !found; ++dx) {
          const int nx = gx + dx, ny = gy + dy;
          if (nx >= 0 && nx < w && ny >= 0 && ny < h &&
            cell_cost(nx, ny) < config_.lethal_cost_threshold)
          {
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
  std::vector<double> node_z(static_cast<size_t>(n_cells), goal_world.z);
  std::vector<int> parent(static_cast<size_t>(n_cells), -1);
  std::vector<bool> closed(static_cast<size_t>(n_cells), false);

  struct NodeEntry
  {
    double f;
    int idx;
    bool operator>(const NodeEntry & o) const {return f > o.f;}
  };
  std::priority_queue<NodeEntry, std::vector<NodeEntry>, std::greater<NodeEntry>> open;

  const int start_idx = sy * w + sx;
  const int goal_idx = gy * w + gx;
  const bool started_in_lethal = (cell_cost(sx, sy) >= config_.lethal_cost_threshold);
  g_score[static_cast<size_t>(start_idx)] = 0.0;
  node_z[static_cast<size_t>(start_idx)] = std::max(start.z, goal_world.z);
  open.push({std::hypot(gx - sx, gy - sy), start_idx});

  constexpr int kDxs[8] = {1, -1, 0, 0, 1, 1, -1, -1};
  constexpr int kDys[8] = {0, 0, 1, -1, 1, -1, 1, -1};
  constexpr double kStepCosts[8] = {1.0, 1.0, 1.0, 1.0, 1.4142, 1.4142, 1.4142, 1.4142};

  bool reached = false;
  while (!open.empty()) {
    const auto cur = open.top();
    open.pop();
    if (cur.idx == goal_idx) {
      reached = true;
      break;
    }
    if (closed[static_cast<size_t>(cur.idx)]) {
      continue;
    }
    closed[static_cast<size_t>(cur.idx)] = true;

    const int cx = cur.idx % w;
    const int cy = cur.idx / w;
    const int8_t cur_c = cell_cost(cx, cy);
    const double cur_z = node_z[static_cast<size_t>(cur.idx)];
    for (int k = 0; k < 8; ++k) {
      const int nx = cx + kDxs[k];
      const int ny = cy + kDys[k];
      if (nx < 0 || nx >= w || ny < 0 || ny >= h) {
        continue;
      }
      const int n_idx = ny * w + nx;
      if (closed[static_cast<size_t>(n_idx)]) {
        continue;
      }

      double step_c = 0.0;
      double nz = goal_world.z;
      if (!evaluateTransition(
          nx, ny, w, sx, sy, cur_c, started_in_lethal, cur_z, kStepCosts[k], goal_world.z,
          g, height_map, config_, step_c, nz))
      {
        continue;
      }

      const double tentative = g_score[static_cast<size_t>(cur.idx)] + step_c;
      if (tentative < g_score[static_cast<size_t>(n_idx)]) {
        g_score[static_cast<size_t>(n_idx)] = tentative;
        node_z[static_cast<size_t>(n_idx)] = nz;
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
    const auto wp = drone_common::gridToWorld(g.info, idx % w, idx / w);
    geometry_msgs::msg::Point pt;
    pt.x = wp.first;
    pt.y = wp.second;
    pt.z = node_z[static_cast<size_t>(idx)];
    raw.push_back(pt);
    if (idx == start_idx) {
      break;
    }
  }
  std::reverse(raw.begin(), raw.end());
  if (!raw.empty()) {
    raw.front().x = start.x;
    raw.front().y = start.y;
    if (!goal_snapped && clamped_goal.x == goal_world.x && clamped_goal.y == goal_world.y) {
      raw.back().x = goal_world.x;
      raw.back().y = goal_world.y;
    }
  }

  out_path = PathSmoother::shortcutAndSmooth(
    g, std::move(raw), config_.lethal_cost_threshold, config_.los_cost_threshold,
    goal_world, clamped_goal, goal_snapped, height_map, &config_);
  return !out_path.empty();
}

}  // namespace planning_pkg

PLUGINLIB_EXPORT_CLASS(planning_pkg::EsdfAStarPlanner, planning_pkg::IGlobalPlanner)
