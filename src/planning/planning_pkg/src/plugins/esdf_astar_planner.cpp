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

void EsdfAStarPlanner::configure(const PlannerConfig & config)
{
  config_ = config;
}

bool EsdfAStarPlanner::makePlan(
  const nav_msgs::msg::OccupancyGrid & g,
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
    return false;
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

      const int8_t c = cell_cost(nx, ny);
      const bool escaping_start =
        started_in_lethal && (cur_c >= config_.lethal_cost_threshold) &&
        (c < 100) && (c <= cur_c) && (std::hypot(nx - sx, ny - sy) <= 3.5);
      if (c >= config_.lethal_cost_threshold && !escaping_start) {
        continue;
      }

      const double escape_penalty = (c >= config_.lethal_cost_threshold) ? 45.0 : 0.0;
      const double penalty =
        1.0 + config_.esdf_weight * static_cast<double>(std::max<int8_t>(0, c)) + escape_penalty;
      const double tentative = g_score[static_cast<size_t>(cur.idx)] + kStepCosts[k] * penalty;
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
    const auto wp = drone_common::gridToWorld(g.info, idx % w, idx / w);
    geometry_msgs::msg::Point pt;
    pt.x = wp.first;
    pt.y = wp.second;
    pt.z = goal_world.z;
    raw.push_back(pt);
    if (idx == start_idx) {
      break;
    }
  }
  std::reverse(raw.begin(), raw.end());
  if (!raw.empty()) {
    raw.front() = start;
    if (!goal_snapped && clamped_goal.x == goal_world.x && clamped_goal.y == goal_world.y) {
      raw.back() = goal_world;
    }
  }

  out_path = PathSmoother::shortcutAndSmooth(
    g, std::move(raw), config_.lethal_cost_threshold, config_.los_cost_threshold,
    goal_world, clamped_goal, goal_snapped);
  return !out_path.empty();
}

}  // namespace planning_pkg

PLUGINLIB_EXPORT_CLASS(planning_pkg::EsdfAStarPlanner, planning_pkg::IGlobalPlanner)
