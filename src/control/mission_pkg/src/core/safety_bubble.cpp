// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#include "isdc_autonomy/safety_bubble.hpp"

#include <algorithm>
#include <cmath>

#include <Eigen/Geometry>

#include "drone_common/grid_utils.hpp"

namespace isdc_autonomy
{

void SafetyBubble::computeEsdfRepulsion(
  const nav_msgs::msg::OccupancyGrid * grid,
  double cx,
  double cy,
  const SafetyBubbleConfig & cfg,
  double & rep_wx,
  double & rep_wy,
  int & max_cost)
{
  rep_wx = 0.0;
  rep_wy = 0.0;
  max_cost = (grid != nullptr) ? static_cast<int>(drone_common::sampleGridCost(*grid, cx, cy, -1)) : -1;
  if (max_cost < 0 || grid == nullptr) {
    return;
  }

  const double res = grid->info.resolution;
  const int cx_p = std::max<int>(0, drone_common::sampleGridCost(*grid, cx + res, cy, -1));
  const int cx_m = std::max<int>(0, drone_common::sampleGridCost(*grid, cx - res, cy, -1));
  const int cy_p = std::max<int>(0, drone_common::sampleGridCost(*grid, cx, cy + res, -1));
  const int cy_m = std::max<int>(0, drone_common::sampleGridCost(*grid, cx, cy - res, -1));
  max_cost = std::max({max_cost, cx_p, cx_m, cy_p, cy_m});
  if (max_cost < cfg.safety_bubble_cost) {
    return;
  }

  double gx = -static_cast<double>(cx_p - cx_m);
  double gy = -static_cast<double>(cy_p - cy_m);
  double g_norm = std::hypot(gx, gy);
  if (g_norm < 1e-3) {
    int best_c = 101;
    for (int dx = -2; dx <= 2; ++dx) {
      for (int dy = -2; dy <= 2; ++dy) {
        if (dx == 0 && dy == 0) {
          continue;
        }
        const int c = static_cast<int>(
          drone_common::sampleGridCost(*grid, cx + dx * res, cy + dy * res, -1));
        if (c >= 0 && c < best_c) {
          best_c = c;
          gx = static_cast<double>(dx);
          gy = static_cast<double>(dy);
        }
      }
    }
    g_norm = std::hypot(gx, gy);
  }

  if (g_norm > 1e-3) {
    const double span = std::max(1.0, 100.0 - cfg.safety_bubble_cost);
    const double scale = std::clamp(
      (static_cast<double>(max_cost) - cfg.safety_bubble_cost) / span, 0.0, 1.0);
    rep_wx = (gx / g_norm) * cfg.safety_repulsion_gain * scale;
    rep_wy = (gy / g_norm) * cfg.safety_repulsion_gain * scale;
  }
}

double SafetyBubble::minScanFront(
  const drone_interfaces::msg::MonoScan * scan,
  double half_angle_rad,
  double & open_side_sign)
{
  open_side_sign = 1.0;
  if (scan == nullptr || scan->ranges.empty()) {
    return 99.0;
  }
  double r_min = 99.0;
  double left_sum = 0.0, right_sum = 0.0;
  int left_cnt = 0, right_cnt = 0;
  for (size_t k = 0; k < scan->ranges.size(); ++k) {
    if (k < scan->valid.size() && !scan->valid[k]) {
      continue;
    }
    const float r = scan->ranges[k];
    if (!std::isfinite(r) || r <= 0.1f) {
      continue;
    }
    const double az = scan->angle_min + (static_cast<double>(k) + 0.5) * scan->angle_increment;
    if (az >= 0.0) {
      left_sum += r;
      left_cnt++;
    } else {
      right_sum += r;
      right_cnt++;
    }
    if (std::abs(az) <= half_angle_rad && r < r_min) {
      r_min = r;
    }
  }
  if (left_cnt > 0 && right_cnt > 0) {
    open_side_sign = ((left_sum / left_cnt) >= (right_sum / right_cnt)) ? 1.0 : -1.0;
  }
  return r_min;
}

void SafetyBubble::apply(
  geometry_msgs::msg::TwistStamped & cmd,
  const nav_msgs::msg::OccupancyGrid * grid,
  const drone_interfaces::msg::MonoScan * scan,
  const drone_interfaces::msg::FlowStatus & flow,
  bool flow_fresh,
  double cx,
  double cy,
  double cyaw,
  const SafetyBubbleConfig & cfg)
{
  const Eigen::Rotation2Dd body_to_world(cyaw);
  Eigen::Vector2d v_w = body_to_world * Eigen::Vector2d(cmd.twist.linear.x, cmd.twist.linear.y);
  double vx_w = v_w.x();
  double vy_w = v_w.y();

  double rep_wx = 0.0, rep_wy = 0.0;
  int local_cost = -1;
  computeEsdfRepulsion(grid, cx, cy, cfg, rep_wx, rep_wy, local_cost);
  const double r_norm = std::hypot(rep_wx, rep_wy);
  if (local_cost >= cfg.safety_bubble_cost && r_norm > 1e-4) {
    const double nx = rep_wx / r_norm;
    const double ny = rep_wy / r_norm;
    const double v_outward = vx_w * nx + vy_w * ny;
    const double allow_inward = (local_cost >= 75) ?
      0.0 :
      0.35 * (100.0 - static_cast<double>(local_cost)) /
      std::max(1.0, 100.0 - cfg.safety_bubble_cost);
    if (v_outward < -allow_inward) {
      const double corr = -allow_inward - v_outward;
      vx_w += corr * nx;
      vy_w += corr * ny;
    }
    // Gentle tangential wall-slide aligned with forward velocity avoids wall grazing/oscillation
    double tx = -ny;
    double ty = nx;
    if (vx_w * tx + vy_w * ty < 0.0) {
      tx = -tx;
      ty = -ty;
    }
    const double slide_mag = 0.25 * std::clamp(
      (static_cast<double>(local_cost) - cfg.safety_bubble_cost) /
      std::max(1.0, 100.0 - cfg.safety_bubble_cost), 0.0, 1.0);
    vx_w += rep_wx + slide_mag * tx;
    vy_w += rep_wy + slide_mag * ty;
  }

  if (grid != nullptr && r_norm > 1e-4) {
    const int ahead_cost = static_cast<int>(
      drone_common::sampleGridCost(*grid, cx + vx_w * 0.35, cy + vy_w * 0.35, -1));
    if (ahead_cost >= 95) {
      const double nx = rep_wx / r_norm;
      const double ny = rep_wy / r_norm;
      const double v_outward = vx_w * nx + vy_w * ny;
      if (v_outward < 0.0) {
        vx_w -= v_outward * nx;
        vy_w -= v_outward * ny;
      }
    }
  }

  const Eigen::Vector2d v_b = body_to_world.inverse() * Eigen::Vector2d(vx_w, vy_w);
  double bx = v_b.x();
  double by = v_b.y();

  double open_side = 1.0;
  const double scan_r = minScanFront(scan, 0.50, open_side);
  if (scan_r < cfg.min_scan_slow_dist) {
    const double span = std::max(0.1, cfg.min_scan_slow_dist - cfg.min_scan_brake_dist);
    const double allow_scale = std::clamp((scan_r - cfg.min_scan_brake_dist) / span, 0.0, 1.0);
    if (bx > 0.0) {
      bx *= allow_scale;
    }
    if (scan_r < cfg.min_scan_brake_dist) {
      bx = std::min(bx, -0.35);
      by += 0.45 * open_side;
    }
  }
  if (flow_fresh && flow.texture_dropout && bx > 0.35) {
    bx = 0.35;
  }

  const double h_norm = std::hypot(bx, by);
  if (h_norm > cfg.max_speed && h_norm > 1e-4) {
    bx *= (cfg.max_speed / h_norm);
    by *= (cfg.max_speed / h_norm);
  }
  cmd.twist.linear.x = bx;
  cmd.twist.linear.y = by;
}

}  // namespace isdc_autonomy
