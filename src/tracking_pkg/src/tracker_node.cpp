#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "opencv2/video/tracking.hpp"
#include "rclcpp/rclcpp.hpp"
#include "drone_interfaces/msg/detections.hpp"
#include "drone_interfaces/msg/tracked_object.hpp"
#include "drone_interfaces/msg/tracked_objects.hpp"

namespace {
// Optimal bipartite matching (Hungarian / Kuhn-Munkres algorithm) on rectangular cost matrix
std::vector<int> hungarian_assign(const std::vector<std::vector<double>> & cost) {
  const int n = static_cast<int>(cost.size());
  if (n == 0) return {};
  const int m = static_cast<int>(cost[0].size());
  if (m == 0) return std::vector<int>(n, -1);

  const int dim = std::max(n, m);
  const double big = 1e9;
  std::vector<std::vector<double>> a(dim + 1, std::vector<double>(dim + 1, big));
  for (int i = 0; i < n; ++i) {
    for (int j = 0; j < m; ++j) {
      a[i + 1][j + 1] = cost[i][j];
    }
  }

  std::vector<double> u(dim + 1, 0.0), v(dim + 1, 0.0);
  std::vector<int> p(dim + 1, 0), way(dim + 1, 0);

  for (int i = 1; i <= dim; ++i) {
    p[0] = i;
    int j0 = 0;
    std::vector<double> minv(dim + 1, std::numeric_limits<double>::infinity());
    std::vector<bool> used(dim + 1, false);
    do {
      used[j0] = true;
      int i0 = p[j0], j1 = 0;
      double delta = std::numeric_limits<double>::infinity();
      for (int j = 1; j <= dim; ++j) {
        if (!used[j]) {
          double cur = a[i0][j] - u[i0] - v[j];
          if (cur < minv[j]) {
            minv[j] = cur;
            way[j] = j0;
          }
          if (minv[j] < delta) {
            delta = minv[j];
            j1 = j;
          }
        }
      }
      for (int j = 0; j <= dim; ++j) {
        if (used[j]) {
          u[p[j]] += delta;
          v[j] -= delta;
        } else {
          minv[j] -= delta;
        }
      }
      j0 = j1;
    } while (p[j0] != 0);

    do {
      int j1 = way[j0];
      p[j0] = p[j1];
      j0 = j1;
    } while (j0 != 0);
  }

  std::vector<int> ans(n, -1);
  for (int j = 1; j <= dim; ++j) {
    if (p[j] >= 1 && p[j] <= n && j >= 1 && j <= m) {
      ans[p[j] - 1] = j - 1;
    }
  }
  return ans;
}
}  // namespace

// 2D Constant-Velocity Kalman Filter backed by OpenCV cv::KalmanFilter
struct TrackKF {
  int32_t track_id = 0;
  std::string label;
  double cx = 0.0, cy = 0.0;
  double vx = 0.0, vy = 0.0;
  rclcpp::Time last_seen{0, 0, RCL_ROS_TIME};
  cv::KalmanFilter kf;

  TrackKF() : kf(4, 2, 0, CV_64F) {}

  void init(int32_t id, const std::string & lbl, double x, double y, const rclcpp::Time & ts) {
    track_id = id;
    label = lbl;
    cx = x;
    cy = y;
    last_seen = ts;
    kf.transitionMatrix = cv::Mat::eye(4, 4, CV_64F);
    kf.measurementMatrix = (cv::Mat_<double>(2, 4) <<
      1, 0, 0, 0,
      0, 1, 0, 0);
    cv::setIdentity(kf.measurementNoiseCov, cv::Scalar::all(36.0));
    kf.errorCovPost = (cv::Mat_<double>(4, 4) <<
      100, 0, 0, 0,
      0, 100, 0, 0,
      0, 0, 400, 0,
      0, 0, 0, 400);
    kf.statePost = (cv::Mat_<double>(4, 1) << x, y, 0.0, 0.0);
  }

  void predict(double dt) {
    if (dt <= 0.0 || dt > 2.0) return;
    kf.transitionMatrix.at<double>(0, 2) = dt;
    kf.transitionMatrix.at<double>(1, 3) = dt;
    kf.processNoiseCov = (cv::Mat_<double>(4, 4) <<
      25.0 * dt, 0, 0, 0,
      0, 25.0 * dt, 0, 0,
      0, 0, 150.0 * dt, 0,
      0, 0, 0, 150.0 * dt);
    const cv::Mat pred = kf.predict();
    cx = pred.at<double>(0);
    cy = pred.at<double>(1);
    vx = pred.at<double>(2);
    vy = pred.at<double>(3);
  }

  void update(double meas_x, double meas_y) {
    cv::Mat z = (cv::Mat_<double>(2, 1) << meas_x, meas_y);
    const cv::Mat est = kf.correct(z);
    cx = est.at<double>(0);
    cy = est.at<double>(1);
    vx = est.at<double>(2);
    vy = est.at<double>(3);
  }
};

class TrackerNode : public rclcpp::Node {
public:
  TrackerNode() : Node("tracker_node") {
    this->declare_parameter("max_match_distance", 90.0);
    this->declare_parameter("max_track_age", 1.5);

    detections_sub_ = this->create_subscription<drone_interfaces::msg::Detections>(
      "/detections", 10,
      std::bind(&TrackerNode::detections_callback, this, std::placeholders::_1));

    tracked_pub_ = this->create_publisher<drone_interfaces::msg::TrackedObjects>("/tracked_objects", 10);
    RCLCPP_INFO(this->get_logger(), "TrackerNode started (Kalman Filter + Hungarian matching)");
  }

private:
  void detections_callback(const drone_interfaces::msg::Detections::SharedPtr msg) {
    const double max_dist = this->get_parameter("max_match_distance").as_double();
    const double max_age = this->get_parameter("max_track_age").as_double();
    rclcpp::Time stamp = this->now();
    if (!msg->detections.empty() &&
        (msg->detections[0].stamp.sec != 0 || msg->detections[0].stamp.nanosec != 0))
    {
      stamp = rclcpp::Time(msg->detections[0].stamp);
    }

    // Prune stale tracks & predict active tracks forward to current frame timestamp
    tracks_.erase(
      std::remove_if(
        tracks_.begin(), tracks_.end(),
        [&](const TrackKF & t) { return (stamp - t.last_seen).seconds() > max_age; }),
      tracks_.end());

    for (auto & t : tracks_) {
      t.predict((stamp - t.last_seen).seconds());
    }

    const size_t n_det = msg->detections.size();
    const size_t n_trk = tracks_.size();
    constexpr double kInvalid = 1e6;
    std::vector<std::vector<double>> cost(n_det, std::vector<double>(n_trk, kInvalid));
    std::vector<double> det_cx(n_det), det_cy(n_det), det_gate(n_det);

    for (size_t i = 0; i < n_det; ++i) {
      const auto & det = msg->detections[i];
      det_cx[i] = (det.center_x != 0.0f) ? det.center_x : (det.x + det.width * 0.5);
      det_cy[i] = (det.center_y != 0.0f) ? det.center_y : (det.y + det.height * 0.5);
      det_gate[i] = std::max(max_dist, static_cast<double>(std::max(det.width, det.height)));

      for (size_t j = 0; j < n_trk; ++j) {
        if (tracks_[j].label != det.label) continue;
        const double d = std::hypot(det_cx[i] - tracks_[j].cx, det_cy[i] - tracks_[j].cy);
        if (d <= det_gate[i]) {
          cost[i][j] = d;
        }
      }
    }

    const std::vector<int> assignment = hungarian_assign(cost);
    drone_interfaces::msg::TrackedObjects out_msg;

    for (size_t i = 0; i < n_det; ++i) {
      const auto & det = msg->detections[i];
      int matched = (i < assignment.size()) ? assignment[i] : -1;
      if (matched >= 0 && cost[i][static_cast<size_t>(matched)] >= kInvalid * 0.5) {
        matched = -1;
      }

      int32_t assigned_id = 0;
      double vx = 0.0, vy = 0.0;
      if (matched >= 0) {
        auto & trk = tracks_[static_cast<size_t>(matched)];
        const double raw_dt = (stamp - trk.last_seen).seconds();
        // Smooth velocity update in KF + gentle clamping
        trk.update(det_cx[i], det_cy[i]);
        if (raw_dt > 0.01 && raw_dt < 1.5 && trk.vx == 0.0 && trk.vy == 0.0) {
          trk.vx = (det_cx[i] - trk.cx) / raw_dt;
          trk.vy = (det_cy[i] - trk.cy) / raw_dt;
        }
        trk.last_seen = stamp;
        assigned_id = trk.track_id;
        vx = trk.vx;
        vy = trk.vy;
      } else {
        assigned_id = next_track_id_++;
        if (next_track_id_ > 1000000) next_track_id_ = 1;
        TrackKF created;
        created.init(assigned_id, det.label, det_cx[i], det_cy[i], stamp);
        tracks_.push_back(created);
      }

      drone_interfaces::msg::TrackedObject tracked;
      tracked.track_id = assigned_id;
      tracked.label = det.label;
      tracked.confidence = det.confidence;
      tracked.x = det.x;
      tracked.y = det.y;
      tracked.width = det.width;
      tracked.height = det.height;
      tracked.center_x = static_cast<float>(det_cx[i]);
      tracked.center_y = static_cast<float>(det_cy[i]);
      tracked.velocity_x = static_cast<float>(vx);
      tracked.velocity_y = static_cast<float>(vy);
      out_msg.objects.push_back(tracked);
    }

    tracked_pub_->publish(out_msg);
  }

  rclcpp::Subscription<drone_interfaces::msg::Detections>::SharedPtr detections_sub_;
  rclcpp::Publisher<drone_interfaces::msg::TrackedObjects>::SharedPtr tracked_pub_;
  std::vector<TrackKF> tracks_;
  int32_t next_track_id_ = 1;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TrackerNode>());
  rclcpp::shutdown();
  return 0;
}
