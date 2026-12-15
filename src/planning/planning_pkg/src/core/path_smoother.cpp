// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#include "planning_pkg/path_smoother.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "drone_common/grid_utils.hpp"

namespace planning_pkg
{

namespace
{

bool cellTraversable3D(
  const nav_msgs::msg::OccupancyGrid & grid,
  const drone_interfaces::msg::HeightMapGrid * height_map,
  double wx,
  double wy,
  double wz,
  int max_allowed_cost,
  const PlannerConfig & cfg)
{
  const int8_t cost = drone_common::sampleGridCost(grid, wx, wy, 0);
  if (height_map == nullptr || height_map->terrain_z.empty()) {
    return cost < max_allowed_cost;
  }

  const float tz = drone_common::sampleFloatGrid(
    height_map->info, height_map->terrain_z, wx, wy, 0.0f);
  if (wz < static_cast<double>(tz) + cfg.min_agl) {
    return false;
  }

  const float top_z = drone_common::sampleFloatGrid(
    height_map->info, height_map->obstacle_top_z, wx, wy, 0.0f);
  const bool climb_clears =
    (top_z > tz + 0.05f) && (top_z < tz + cfg.max_climb_agl) &&
    (wz >= static_cast<double>(top_z) + cfg.vertical_clearance);
  if (cost >= max_allowed_cost) {
    return climb_clears;
  }
  return true;
}

}  // namespace

bool PathSmoother::lineOfSightFree(
  const nav_msgs::msg::OccupancyGrid & grid,
  const geometry_msgs::msg::Point & a,
  const geometry_msgs::msg::Point & b,
  int max_allowed_cost)
{
  const double dist = std::hypot(b.x - a.x, b.y - a.y);
  const double step = std::max(0.05, grid.info.resolution * 0.5);
  const int n = std::max(1, static_cast<int>(std::ceil(dist / step)));
  for (int i = 1; i <= n; ++i) {
    const double t = static_cast<double>(i) / static_cast<double>(n);
    const double wx = a.x + t * (b.x - a.x);
    const double wy = a.y + t * (b.y - a.y);
    int gx = 0, gy = 0;
    if (drone_common::worldToGrid(grid.info, wx, wy, gx, gy)) {
      const size_t idx = static_cast<size_t>(gy) * grid.info.width + static_cast<size_t>(gx);
      if (grid.data[idx] >= max_allowed_cost) {
        return false;
      }
    }
  }
  return true;
}

bool PathSmoother::lineOfSightFree3D(
  const nav_msgs::msg::OccupancyGrid & grid,
  const drone_interfaces::msg::HeightMapGrid * height_map,
  const geometry_msgs::msg::Point & a,
  const geometry_msgs::msg::Point & b,
  int max_allowed_cost,
  const PlannerConfig & cfg)
{
  if (height_map == nullptr || height_map->terrain_z.empty()) {
    return lineOfSightFree(grid, a, b, max_allowed_cost);
  }
  const double dist = std::hypot(b.x - a.x, b.y - a.y);
  const double step = std::max(0.05, grid.info.resolution * 0.5);
  const int n = std::max(1, static_cast<int>(std::ceil(dist / step)));
  for (int i = 0; i <= n; ++i) {
    const double t = static_cast<double>(i) / static_cast<double>(n);
    const double wx = a.x + t * (b.x - a.x);
    const double wy = a.y + t * (b.y - a.y);
    const double wz = a.z + t * (b.z - a.z);
    if (!cellTraversable3D(grid, height_map, wx, wy, wz, max_allowed_cost, cfg)) {
      return false;
    }
  }
  return true;
}

double PathSmoother::pathScore(
  const nav_msgs::msg::OccupancyGrid & grid,
  const std::vector<geometry_msgs::msg::Point> & pts)
{
  double total = 0.0;
  for (size_t i = 1; i < pts.size(); ++i) {
    const double dx = pts[i].x - pts[i - 1].x;
    const double dy = pts[i].y - pts[i - 1].y;
    const double dz = pts[i].z - pts[i - 1].z;
    const double seg = std::sqrt(dx * dx + dy * dy + 2.0 * dz * dz);
    const double c_mid = static_cast<double>(
      drone_common::sampleGridCost(
        grid, 0.5 * (pts[i].x + pts[i - 1].x), 0.5 * (pts[i].y + pts[i - 1].y), 0));
    const double excess = std::max(0.0, c_mid - 20.0) / 80.0;
    total += seg * (1.0 + 0.05 * c_mid + 3.0 * excess * excess);
  }
  return total;
}

void PathSmoother::elasticRelax(
  const nav_msgs::msg::OccupancyGrid & grid,
  const drone_interfaces::msg::HeightMapGrid * height_map,
  std::vector<geometry_msgs::msg::Point> & pts,
  const PlannerConfig & cfg)
{
  if (pts.size() < 3) {
    return;
  }
  const double res = std::max(0.10, static_cast<double>(grid.info.resolution));
  const int safe_bound = std::max(cfg.los_cost_threshold + 8, 44);

  for (int iter = 0; iter < 5; ++iter) {
    std::vector<geometry_msgs::msg::Point> next_pts = pts;
    for (size_t i = 1; i + 1 < pts.size(); ++i) {
      const auto & prev = pts[i - 1];
      const auto & cur = pts[i];
      const auto & next = pts[i + 1];

      // 1. Tension pull toward chord midpoint for smooth curvature
      double fx = 0.28 * (0.5 * (prev.x + next.x) - cur.x);
      double fy = 0.28 * (0.5 * (prev.y + next.y) - cur.y);

      // 2. EGO-style ESDF repulsive push away from walls toward corridor centerlines
      const int c_cur = static_cast<int>(drone_common::sampleGridCost(grid, cur.x, cur.y, 0));
      if (c_cur >= 20) {
        const int cxp = static_cast<int>(drone_common::sampleGridCost(grid, cur.x + res, cur.y, 0));
        const int cxm = static_cast<int>(drone_common::sampleGridCost(grid, cur.x - res, cur.y, 0));
        const int cyp = static_cast<int>(drone_common::sampleGridCost(grid, cur.x, cur.y + res, 0));
        const int cym = static_cast<int>(drone_common::sampleGridCost(grid, cur.x, cur.y - res, 0));
        double gx = -static_cast<double>(cxp - cxm);
        double gy = -static_cast<double>(cyp - cym);
        const double gn = std::hypot(gx, gy);
        if (gn > 1e-3) {
          const double gain = 0.32 * std::clamp(static_cast<double>(c_cur - 15) / 60.0, 0.15, 1.0);
          fx += (gx / gn) * gain;
          fy += (gy / gn) * gain;
        }
      }

      geometry_msgs::msg::Point cand = cur;
      cand.x += std::clamp(fx, -0.35, 0.35);
      cand.y += std::clamp(fy, -0.35, 0.35);
      cand.z = 0.25 * (0.5 * (prev.z + next.z)) + 0.75 * cur.z;

      if (height_map != nullptr && !height_map->terrain_z.empty()) {
        const float tz = drone_common::sampleFloatGrid(
          height_map->info, height_map->terrain_z, cand.x, cand.y, 0.0f);
        const float top_z = drone_common::sampleFloatGrid(
          height_map->info, height_map->obstacle_top_z, cand.x, cand.y, 0.0f);
        cand.z = std::max(cand.z, static_cast<double>(tz) + cfg.min_agl);
        if (top_z > tz + 0.05f && top_z < tz + cfg.max_climb_agl) {
          cand.z = std::max(cand.z, static_cast<double>(top_z) + cfg.vertical_clearance);
        }
      }

      const int c_cand = static_cast<int>(drone_common::sampleGridCost(grid, cand.x, cand.y, 100));
      if (cellTraversable3D(grid, height_map, cand.x, cand.y, cand.z, safe_bound, cfg) &&
          (c_cand <= safe_bound || c_cand < c_cur))
      {
        next_pts[i] = cand;
      }
    }
    pts = std::move(next_pts);
  }
}

std::vector<geometry_msgs::msg::Point> PathSmoother::smoothBspline(
  const nav_msgs::msg::OccupancyGrid & grid,
  const std::vector<geometry_msgs::msg::Point> & poly,
  int safe_cost,
  const drone_interfaces::msg::HeightMapGrid * height_map,
  const PlannerConfig * cfg)
{
  if (poly.size() <= 2) {
    return poly;
  }
  const PlannerConfig default_cfg;
  const PlannerConfig & active_cfg = (cfg != nullptr) ? *cfg : default_cfg;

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

      if (!cellTraversable3D(grid, height_map, q.x, q.y, q.z, safe_cost, active_cfg)) {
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

std::vector<geometry_msgs::msg::Point> PathSmoother::shortcutAndSmooth(
  const nav_msgs::msg::OccupancyGrid & grid,
  std::vector<geometry_msgs::msg::Point> raw,
  int lethal,
  int los_thresh,
  const geometry_msgs::msg::Point & goal_world,
  const geometry_msgs::msg::Point & clamped_goal,
  bool goal_snapped,
  const drone_interfaces::msg::HeightMapGrid * height_map,
  const PlannerConfig * cfg)
{
  const PlannerConfig default_cfg;
  const PlannerConfig & active_cfg = (cfg != nullptr) ? *cfg : default_cfg;

  std::vector<geometry_msgs::msg::Point> los_pts;
  if (!raw.empty()) {
    size_t anchor = 0;
    los_pts.push_back(raw[0]);
    while (anchor + 1 < raw.size()) {
      size_t furthest = anchor + 1;
      for (size_t probe = raw.size() - 1; probe > anchor + 1; --probe) {
        if (lineOfSightFree3D(grid, height_map, raw[anchor], raw[probe], los_thresh, active_cfg)) {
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

  elasticRelax(grid, height_map, los_pts, active_cfg);

  const int spline_safe_cost = std::min(lethal, std::max(los_thresh + 10, 45));
  auto out_pts = smoothBspline(grid, los_pts, spline_safe_cost, height_map, &active_cfg);
  for (size_t i = 0; i + 1 < out_pts.size(); ++i) {
    if (!lineOfSightFree3D(grid, height_map, out_pts[i], out_pts[i + 1], lethal, active_cfg)) {
      return raw;
    }
  }
  return out_pts;
}

}  // namespace planning_pkg
