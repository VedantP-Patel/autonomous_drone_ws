// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#ifndef TRACKING_PKG__TRACK_MANAGER_HPP_
#define TRACKING_PKG__TRACK_MANAGER_HPP_

#include <cstdint>
#include <string>
#include <vector>

#include "opencv2/video/tracking.hpp"

#include "drone_interfaces/msg/detections.hpp"
#include "drone_interfaces/msg/tracked_objects.hpp"

namespace tracking_pkg
{

/// 2D constant-velocity Kalman track state.
struct TrackKF
{
  int32_t track_id = 0;
  std::string label;
  double cx = 0.0;
  double cy = 0.0;
  double vx = 0.0;
  double vy = 0.0;
  double last_seen_sec = 0.0;
  cv::KalmanFilter kf;

  TrackKF() : kf(4, 2, 0, CV_64F) {}

  void init(int32_t id, const std::string & lbl, double x, double y, double ts_sec);
  void predict(double dt);
  void update(double meas_x, double meas_y);
};

/// Pure-C++ multi-object tracker using Kalman prediction and Hungarian bipartite assignment.
class TrackManager
{
public:
  static std::vector<int> hungarianAssign(const std::vector<std::vector<double>> & cost);

  drone_interfaces::msg::TrackedObjects update(
    const drone_interfaces::msg::Detections & detections,
    double stamp_sec,
    double max_match_distance = 90.0,
    double max_track_age = 1.5);

  size_t activeCount() const {return tracks_.size();}

private:
  void hungarianAssignFlat(size_t n, size_t m, std::vector<int> & ans_out);

  std::vector<TrackKF> tracks_;
  std::vector<double> cost_flat_;
  std::vector<double> a_flat_;
  std::vector<double> u_buf_;
  std::vector<double> v_buf_;
  std::vector<int> p_buf_;
  std::vector<int> way_buf_;
  std::vector<double> minv_buf_;
  std::vector<uint8_t> used_buf_;
  std::vector<int> assign_buf_;
  std::vector<double> det_cx_buf_;
  std::vector<double> det_cy_buf_;
  std::vector<double> det_gate_buf_;
  int32_t next_track_id_ = 1;
};

}  // namespace tracking_pkg

#endif  // TRACKING_PKG__TRACK_MANAGER_HPP_
