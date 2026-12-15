// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#include "planning_pkg/path_smoother.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "drone_common/grid_utils.hpp"

namespace planning_pkg
{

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

double PathSmoother::pathScore(
  const nav_msgs::msg::OccupancyGrid & grid,
  const std::vector<geometry_msgs::msg::Point> & pts)
{
  double total = 0.0;
  for (size_t i = 1; i < pts.size(); ++i) {
    const double seg = std::hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y);
    const double c_mid = static_cast<double>(
      drone_common::sampleGridCost(
        grid, 0.5 * (pts[i].x + pts[i - 1].x), 0.5 * (pts[i].y + pts[i - 1].y), 0));
    total += seg * (1.0 + 0.04 * c_mid);
  }
  return total;
}

std::vector<geometry_msgs::msg::Point> PathSmoother::smoothBspline(
  const nav_msgs::msg::OccupancyGrid & grid,
  const std::vector<geometry_msgs::msg::Point> & poly,
  int lethal)
{
  if (poly.size() <= 2) {
    return poly;
  }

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

      if (drone_common::sampleGridCost(grid, q.x, q.y, 0) >= lethal) {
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
  bool goal_snapped)
{
  std::vector<geometry_msgs::msg::Point> los_pts;
  if (!raw.empty()) {
    size_t anchor = 0;
    los_pts.push_back(raw[0]);
    while (anchor + 1 < raw.size()) {
      size_t furthest = anchor + 1;
      for (size_t probe = raw.size() - 1; probe > anchor + 1; --probe) {
        if (lineOfSightFree(grid, raw[anchor], raw[probe], los_thresh)) {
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

  auto out_pts = smoothBspline(grid, los_pts, lethal);
  for (size_t i = 0; i + 1 < out_pts.size(); ++i) {
    if (!lineOfSightFree(grid, out_pts[i], out_pts[i + 1], 100)) {
      return raw;
    }
  }
  return out_pts;
}

}  // namespace planning_pkg
