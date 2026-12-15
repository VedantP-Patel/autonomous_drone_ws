// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#ifndef WORLD_MODEL_PKG__LOG_ODDS_GRID_HPP_
#define WORLD_MODEL_PKG__LOG_ODDS_GRID_HPP_

#include <string>
#include <vector>

#include "builtin_interfaces/msg/time.hpp"
#include "drone_interfaces/msg/mono_scan.hpp"
#include "drone_interfaces/msg/world_objects.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "visualization_msgs/msg/marker.hpp"

namespace world_model_pkg
{

/// Configuration for the 2D Log-Odds raycast & OpenCV ESDF costmap.
struct GridConfig
{
  int grid_size = 120;
  double resolution = 0.25;
  bool world_fixed = true;
  double robot_radius = 0.55;
  double inflation_radius = 1.45;
  float log_odds_hit = 0.42f;
  float log_odds_miss = 0.45f;
  float log_odds_thresh = 0.80f;
  float log_odds_min = -2.0f;
  float log_odds_max = 3.0f;
};

/// Pure-C++ 2D Log-Odds occupancy mapper with OpenCV line raycasting & ESDF inflation.
class LogOddsGrid
{
public:
  explicit LogOddsGrid(int size = 120);

  void ensureSize(int size);
  int size() const {return grid_size_;}
  bool hasScan() const {return has_scan_;}
  const std::vector<float> & logOdds() const {return log_odds_;}

  static bool isStaticLabel(const std::string & label)
  {
    return label == "wall" || label == "pillar" || label == "unknown_obstacle";
  }

  void computeOrigin(
    const GridConfig & cfg,
    double drone_x,
    double drone_y,
    bool has_odom,
    double & origin_x,
    double & origin_y) const;

  void integrateScan(
    const drone_interfaces::msg::MonoScan & scan,
    const GridConfig & cfg,
    double px,
    double py,
    double pyaw,
    double drone_x,
    double drone_y,
    bool has_odom);

  void buildGridAndMarkers(
    const GridConfig & cfg,
    double drone_x,
    double drone_y,
    bool has_odom,
    const drone_interfaces::msg::WorldObjects * world_objects,
    const builtin_interfaces::msg::Time & stamp,
    nav_msgs::msg::OccupancyGrid & occ_out,
    visualization_msgs::msg::Marker & marker_out);

private:
  void raycastCell(
    int x0, int y0, int x1, int y1, bool hit_end,
    std::vector<uint8_t> & scan_hits,
    std::vector<uint8_t> & scan_misses) const;

  std::vector<float> log_odds_;
  int grid_size_ = 120;
  bool has_scan_ = false;
};

}  // namespace world_model_pkg

#endif  // WORLD_MODEL_PKG__LOG_ODDS_GRID_HPP_
