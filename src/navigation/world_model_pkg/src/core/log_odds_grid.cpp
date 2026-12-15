// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#include "world_model_pkg/log_odds_grid.hpp"

#include <algorithm>
#include <cmath>

#include "opencv2/imgproc.hpp"

#include "drone_common/grid_utils.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "std_msgs/msg/color_rgba.hpp"

namespace world_model_pkg
{

LogOddsGrid::LogOddsGrid(int size)
{
  ensureSize(size);
}

void LogOddsGrid::ensureSize(int size)
{
  const int clamped = std::clamp(size, 10, 400);
  const size_t need = static_cast<size_t>(clamped * clamped);
  if (grid_size_ != clamped || log_odds_.size() != need) {
    grid_size_ = clamped;
    log_odds_.assign(need, 0.0f);
  }
}

void LogOddsGrid::computeOrigin(
  const GridConfig & cfg,
  double drone_x,
  double drone_y,
  bool has_odom,
  double & origin_x,
  double & origin_y) const
{
  const double half_extent = (grid_size_ * cfg.resolution) * 0.5;
  if (cfg.world_fixed || !has_odom) {
    origin_x = -half_extent;
    origin_y = -half_extent;
  } else {
    origin_x = drone_x - half_extent;
    origin_y = drone_y - half_extent;
  }
}

void LogOddsGrid::raycastCell(
  int x0, int y0, int x1, int y1, bool hit_end,
  std::vector<uint8_t> & scan_hits,
  std::vector<uint8_t> & scan_misses) const
{
  const bool end_in_bounds = (x1 >= 0 && x1 < grid_size_ && y1 >= 0 && y1 < grid_size_);
  cv::Point p0(x0, y0), p1(x1, y1);
  const cv::Rect bounds(0, 0, grid_size_, grid_size_);
  if (!cv::clipLine(bounds, p0, p1)) {
    return;
  }
  const cv::Mat stub(grid_size_, grid_size_, CV_8UC1);
  cv::LineIterator it(stub, p0, p1, 8);
  for (int step = 0; step < it.count; ++step, ++it) {
    const cv::Point pt = it.pos();
    const size_t idx = static_cast<size_t>(pt.y * grid_size_ + pt.x);
    if (hit_end && end_in_bounds && pt.x == x1 && pt.y == y1) {
      scan_hits[idx] = 1;
    } else {
      scan_misses[idx] = 1;
    }
  }
}

void LogOddsGrid::integrateScan(
  const drone_interfaces::msg::MonoScan & scan,
  const GridConfig & cfg,
  double px,
  double py,
  double pyaw,
  double drone_x,
  double drone_y,
  bool has_odom)
{
  ensureSize(cfg.grid_size);
  const double res = std::max(0.05, cfg.resolution);
  double origin_x = 0.0, origin_y = 0.0;
  computeOrigin(cfg, drone_x, drone_y, has_odom, origin_x, origin_y);

  const int sx = static_cast<int>(std::floor((px - origin_x) / res));
  const int sy = static_cast<int>(std::floor((py - origin_y) / res));
  std::vector<uint8_t> scan_hits(static_cast<size_t>(grid_size_ * grid_size_), 0);
  std::vector<uint8_t> scan_misses(static_cast<size_t>(grid_size_ * grid_size_), 0);

  for (size_t k = 0; k < scan.ranges.size(); ++k) {
    if (k < scan.valid.size() && !scan.valid[k]) {
      continue;
    }
    const float r = scan.ranges[k];
    if (!std::isfinite(r) || r <= 0.1f) {
      continue;
    }
    const bool hit_end = (r < scan.range_max - 0.25f);
    const double ray_r = std::min(static_cast<double>(r), static_cast<double>(scan.range_max));
    const double az =
      pyaw + scan.angle_min + (static_cast<double>(k) + 0.5) * scan.angle_increment;
    const int gx = static_cast<int>(std::floor((px + ray_r * std::cos(az) - origin_x) / res));
    const int gy = static_cast<int>(std::floor((py + ray_r * std::sin(az) - origin_y) / res));
    raycastCell(sx, sy, gx, gy, hit_end, scan_hits, scan_misses);
  }

  for (size_t i = 0; i < log_odds_.size(); ++i) {
    if (scan_hits[i]) {
      log_odds_[i] = std::min(cfg.log_odds_max, log_odds_[i] + cfg.log_odds_hit);
    } else if (scan_misses[i]) {
      log_odds_[i] = std::max(cfg.log_odds_min, log_odds_[i] - cfg.log_odds_miss);
    }
  }
  has_scan_ = true;
}

void LogOddsGrid::buildGridAndMarkers(
  const GridConfig & cfg,
  double drone_x,
  double drone_y,
  bool has_odom,
  const drone_interfaces::msg::WorldObjects * world_objects,
  const builtin_interfaces::msg::Time & stamp,
  nav_msgs::msg::OccupancyGrid & occ,
  visualization_msgs::msg::Marker & mk)
{
  ensureSize(cfg.grid_size);
  const double res = std::max(0.05, cfg.resolution);
  const double robot_r = std::max(0.1, cfg.robot_radius);
  const double infl_r = std::max(robot_r + res, cfg.inflation_radius);

  double origin_x = 0.0, origin_y = 0.0;
  computeOrigin(cfg, drone_x, drone_y, has_odom, origin_x, origin_y);

  cv::Mat free_mask(grid_size_, grid_size_, CV_8UC1, cv::Scalar(255));
  for (int y = 0; y < grid_size_; ++y) {
    uchar * row = free_mask.ptr<uchar>(y);
    for (int x = 0; x < grid_size_; ++x) {
      if (log_odds_[static_cast<size_t>(y * grid_size_ + x)] >= cfg.log_odds_thresh) {
        row[x] = 0;
      }
    }
  }

  if (world_objects != nullptr) {
    for (const auto & obj : world_objects->objects) {
      const bool is_static = isStaticLabel(obj.label);
      if ((is_static && has_scan_) || obj.distance > 10.0f) {
        continue;
      }
      const auto mark_cell = [&](double wx, double wy) {
        const int gx = static_cast<int>(std::floor((wx - origin_x) / res));
        const int gy = static_cast<int>(std::floor((wy - origin_y) / res));
        if (gx < 0 || gx >= grid_size_ || gy < 0 || gy >= grid_size_) {
          return;
        }
        free_mask.at<uchar>(gy, gx) = 0;
        if (is_static && !has_scan_) {
          const size_t idx = static_cast<size_t>(gy * grid_size_ + gx);
          log_odds_[idx] = std::min(
            cfg.log_odds_max, std::max(log_odds_[idx], cfg.log_odds_thresh + 0.5f));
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

  occ.header.stamp = stamp;
  occ.header.frame_id = "odom";
  occ.info.resolution = static_cast<float>(res);
  occ.info.width = static_cast<uint32_t>(grid_size_);
  occ.info.height = static_cast<uint32_t>(grid_size_);
  occ.info.origin.position.x = origin_x;
  occ.info.origin.position.y = origin_y;
  occ.info.origin.orientation.w = 1.0;
  occ.data.resize(static_cast<size_t>(grid_size_ * grid_size_));

  mk.header = occ.header;
  mk.ns = "occupancy_esdf";
  mk.id = 0;
  mk.type = visualization_msgs::msg::Marker::CUBE_LIST;
  mk.action = visualization_msgs::msg::Marker::ADD;
  mk.scale.x = res * 0.88;
  mk.scale.y = res * 0.88;
  mk.scale.z = 0.22;
  mk.pose.orientation.w = 1.0;
  mk.points.clear();
  mk.colors.clear();

  const double infl_span = std::max(0.05, infl_r - robot_r);
  for (int y = 0; y < grid_size_; ++y) {
    const float * drow = dist_px.ptr<float>(y);
    const uchar * frow = free_mask.ptr<uchar>(y);
    for (int x = 0; x < grid_size_; ++x) {
      const double d_m = static_cast<double>(drow[x]) * res;
      int8_t cost = 0;
      if (frow[x] == 0) {
        cost = 100;
      } else if (d_m <= robot_r) {
        const double t = std::clamp(d_m / std::max(0.05, robot_r), 0.0, 1.0);
        cost = static_cast<int8_t>(std::clamp(std::round(99.0 - 4.0 * t), 95.0, 99.0));
      } else if (d_m < infl_r) {
        const double ratio = std::clamp((infl_r - d_m) / infl_span, 0.0, 1.0);
        cost = static_cast<int8_t>(std::clamp(15.0 + 78.0 * std::pow(ratio, 1.35), 15.0, 93.0));
      }
      occ.data[static_cast<size_t>(y * grid_size_ + x)] = cost;

      if (frow[x] == 0 || cost >= 50) {
        const auto wp = drone_common::gridToWorld(occ.info, x, y);
        geometry_msgs::msg::Point pt;
        pt.x = wp.first;
        pt.y = wp.second;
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
}

}  // namespace world_model_pkg
