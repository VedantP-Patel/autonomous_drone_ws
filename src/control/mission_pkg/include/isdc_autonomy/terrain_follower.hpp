// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#ifndef ISDC_AUTONOMY__TERRAIN_FOLLOWER_HPP_
#define ISDC_AUTONOMY__TERRAIN_FOLLOWER_HPP_

#include "drone_interfaces/msg/terrain_status.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"

namespace isdc_autonomy
{

/// Pure-C++ terrain-following and rooftop/hill AGL guard using downward + front 2D flow cues.
class TerrainFollower
{
public:
  /// Computes desired world Z respecting 3D path Z, local terrain + desired AGL,
  /// under-belly rooftop clearance, and forward slope anticipation.
  static double computeTargetWorldZ(
    double path_z,
    double cur_world_z,
    const drone_interfaces::msg::TerrainStatus * terrain,
    double ahead_slope_rad,
    double speed_fwd,
    double desired_agl,
    double min_agl);

  /// Enforces minimum AGL floor and boosts climb if ground rushes up in front camera.
  static void enforceFloorGuard(
    geometry_msgs::msg::TwistStamped & cmd,
    const drone_interfaces::msg::TerrainStatus * terrain,
    double floor_ttc_s,
    double min_agl,
    double max_speed);
};

}  // namespace isdc_autonomy

#endif  // ISDC_AUTONOMY__TERRAIN_FOLLOWER_HPP_
