// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#ifndef WORLD_MODEL_PKG__LOG_ODDS_GRID_HPP_
#define WORLD_MODEL_PKG__LOG_ODDS_GRID_HPP_

#include <string>
#include <vector>

#include "opencv2/core.hpp"
#include "builtin_interfaces/msg/time.hpp"
#include "drone_interfaces/msg/height_map_grid.hpp"
#include "drone_interfaces/msg/mono_scan.hpp"
#include "drone_interfaces/msg/terrain_status.hpp"
#include "drone_interfaces/msg/world_objects.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "visualization_msgs/msg/marker.hpp"

namespace world_model_pkg
{

/// Configuration for the 2.5D Log-Odds raycast, terrain/height layers & OpenCV ESDF costmap.
struct GridConfig
{
  int grid_size = 120;
  double resolution = 0.25;
  bool world_fixed = true;
  double robot_radius = 0.80;
  double inflation_radius = 2.40;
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
  bool hasTerrain() const {return has_terrain_;}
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

  void integrateDownwardTerrain(
    const drone_interfaces::msg::TerrainStatus & terrain,
    const GridConfig & cfg,
    double drone_x,
    double drone_y,
    double drone_yaw,
    double baro_z,
    bool has_odom);

  void buildGridAndMarkers(
    const GridConfig & cfg,
    double drone_x,
    double drone_y,
    bool has_odom,
    const drone_interfaces::msg::WorldObjects * world_objects,
    const builtin_interfaces::msg::Time & stamp,
    nav_msgs::msg::OccupancyGrid & occ_out,
    visualization_msgs::msg::Marker & marker_out,
    drone_interfaces::msg::HeightMapGrid * height_map_out = nullptr,
    bool build_markers = true);

private:
  void raycastCell(
    int x0, int y0, int x1, int y1, bool hit_end,
    float hit_top_z,
    std::vector<uint8_t> & scan_hits,
    std::vector<uint8_t> & scan_misses,
    std::vector<float> & scan_top_z) const;

  std::vector<float> log_odds_;
  std::vector<float> terrain_z_;
  std::vector<float> obstacle_top_z_;
  std::vector<uint8_t> scan_hits_buf_;
  std::vector<uint8_t> scan_misses_buf_;
  std::vector<float> scan_top_buf_;
  cv::Mat free_mask_buf_;
  cv::Mat dist_px_buf_;
  cv::Mat top_mat_buf_;
  cv::Mat top_dilated_buf_;
  cv::Mat dilate_kernel_;
  int cached_rad_px_ = -1;
  int grid_size_ = 120;
  bool has_scan_ = false;
  bool has_terrain_ = false;
};

}  // namespace world_model_pkg

#endif  // WORLD_MODEL_PKG__LOG_ODDS_GRID_HPP_
