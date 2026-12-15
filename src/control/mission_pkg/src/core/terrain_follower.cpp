// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#include "isdc_autonomy/terrain_follower.hpp"

#include <algorithm>
#include <cmath>

namespace isdc_autonomy
{

double TerrainFollower::computeTargetWorldZ(
  double path_z,
  double cur_world_z,
  const drone_interfaces::msg::TerrainStatus * terrain,
  double ahead_slope_rad,
  double speed_fwd,
  double desired_agl,
  double min_agl)
{
  double target_z = path_z;
  double base_terrain_z = 0.0;
  if (terrain != nullptr && terrain->confidence > 0.15f && std::isfinite(terrain->terrain_z_m)) {
    base_terrain_z = std::clamp(static_cast<double>(terrain->terrain_z_m), 0.0, 5.0);
    const double agl_target = base_terrain_z + desired_agl;
    target_z = std::max(target_z, agl_target);

    // Hold altitude bounded above base_terrain_z if downward camera sees rooftop/pillar beneath belly
    if (terrain->confidence >= 0.35f &&
        terrain->under_belly_clearance_m >= 0.55f &&
        terrain->under_belly_clearance_m < terrain->agl_m - 0.55f)
    {
      const double roof_world_z = std::min(
        cur_world_z - static_cast<double>(terrain->under_belly_clearance_m),
        base_terrain_z + 3.0);
      target_z = std::max(target_z, roof_world_z + std::max(min_agl, 1.25));
    }
  }

  // Anticipate uphill ground detected in front camera without unbounded cur_world_z feedback
  if (speed_fwd > 0.35 && ahead_slope_rad > 0.08) {
    const double lookahead_rise = std::clamp(
      speed_fwd * std::tan(std::min(ahead_slope_rad, 0.45)) * 1.15, 0.0, 1.2);
    const double rise_cap = base_terrain_z + desired_agl + 1.5;
    target_z = std::max(target_z, std::min(cur_world_z + lookahead_rise, rise_cap));
  }
  return target_z;
}

void TerrainFollower::enforceFloorGuard(
  geometry_msgs::msg::TwistStamped & cmd,
  const drone_interfaces::msg::TerrainStatus * terrain,
  double floor_ttc_s,
  double min_agl,
  double max_speed)
{
  if (terrain != nullptr && terrain->confidence > 0.15f &&
      std::isfinite(terrain->agl_m) && terrain->agl_m < static_cast<float>(min_agl))
  {
    const double deficit = min_agl - static_cast<double>(terrain->agl_m);
    const double climb = std::clamp(0.35 + 1.4 * deficit, 0.25, max_speed);
    cmd.twist.linear.z = std::max(cmd.twist.linear.z, climb);
  }

  if (std::isfinite(floor_ttc_s) && floor_ttc_s > 0.1 && floor_ttc_s < 1.25 &&
      cmd.twist.linear.x > 0.0)
  {
    const double urgency = std::clamp((1.25 - floor_ttc_s) / 1.0, 0.0, 1.0);
    cmd.twist.linear.x *= (1.0 - 0.55 * urgency);
    cmd.twist.linear.z = std::max(cmd.twist.linear.z, 0.35 + 0.65 * urgency);
  }
}

}  // namespace isdc_autonomy
