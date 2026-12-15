// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#ifndef ISDC_AUTONOMY__MISSION_TYPES_HPP_
#define ISDC_AUTONOMY__MISSION_TYPES_HPP_

namespace isdc_autonomy
{

enum class MissionState
{
  TAKEOFF,
  FLY_TO_WAYPOINT,
  HOVER,
  AVOID_OBSTACLE,
  RETURN_HOME,
  LAND
};

struct Waypoint
{
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

enum class FailsafeLevel
{
  NONE,
  FREEZE,
  HOVER,
  EMERGENCY_LAND
};

struct ControllerParams
{
  double kp = 1.2;
  double kp_yaw = 1.5;
  double max_speed = 1.5;
  double max_yaw_rate = 1.2;
  double takeoff_alt = 2.0;

  double hover_duration = 2.0;
  double lookahead_dist = 1.45;
  double max_accel = 2.2;

  double waypoint_tolerance = 0.35;
  double home_tolerance = 0.5;

  double freeze_timeout = 0.5;
  double hover_timeout = 1.0;
  double emergency_timeout = 3.0;
};

inline const char * stateToString(MissionState state)
{
  switch (state) {
    case MissionState::TAKEOFF: return "TAKEOFF";
    case MissionState::FLY_TO_WAYPOINT: return "FLY_TO_WAYPOINT";
    case MissionState::HOVER: return "HOVER";
    case MissionState::AVOID_OBSTACLE: return "AVOID_OBSTACLE";
    case MissionState::RETURN_HOME: return "RETURN_HOME";
    case MissionState::LAND: return "LAND";
  }
  return "UNKNOWN";
}

}  // namespace isdc_autonomy

#endif  // ISDC_AUTONOMY__MISSION_TYPES_HPP_
