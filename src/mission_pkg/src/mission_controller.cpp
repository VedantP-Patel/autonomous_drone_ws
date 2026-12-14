#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/transform_broadcaster.hpp"
#include "drone_interfaces/msg/flow_status.hpp"
#include "drone_interfaces/msg/mission_state.hpp"
#include "drone_interfaces/msg/mono_scan.hpp"

using namespace std::chrono_literals;

constexpr double PI = 3.14159265358979323846;

enum class MissionState {
  TAKEOFF,
  FLY_TO_WAYPOINT,
  HOVER,
  AVOID_OBSTACLE,
  RETURN_HOME,
  LAND
};

struct Waypoint {
  double x;
  double y;
  double z;
};

enum class FailsafeLevel {
  NONE,
  FREEZE,
  HOVER,
  EMERGENCY_LAND
};

struct ControllerParams {
  double kp;
  double kp_yaw;
  double max_speed;
  double max_yaw_rate;
  double takeoff_alt;

  double hover_duration;
  double lookahead_dist;
  double max_accel;

  double waypoint_tolerance;
  double home_tolerance;

  double freeze_timeout;
  double hover_timeout;
  double emergency_timeout;
};

class MissionController : public rclcpp::Node {
public:
  MissionController()
  : Node("mission_controller"),
    hover_start_time_(0, 0, RCL_ROS_TIME),
    last_avoid_time_(0, 0, RCL_ROS_TIME),
    avoid_enter_time_(0, 0, RCL_ROS_TIME),
    last_path_time_(0, 0, RCL_ROS_TIME),
    last_flow_time_(0, 0, RCL_ROS_TIME),
    last_grid_time_(0, 0, RCL_ROS_TIME),
    last_scan_time_(0, 0, RCL_ROS_TIME),
    last_landing_target_time_(0, 0, RCL_ROS_TIME),
    last_odom_time_(0, 0, RCL_ROS_TIME),
    last_progress_time_(0, 0, RCL_ROS_TIME),
    wp_avoid_window_start_(0, 0, RCL_ROS_TIME),
    wp_progress_time_(0, 0, RCL_ROS_TIME),
    state_(MissionState::TAKEOFF),
    resume_state_(MissionState::TAKEOFF)
  {
    this->declare_parameter("pose_topic", "/odom");

    cmd_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel", 10);
    mission_wp_pub_ = this->create_publisher<geometry_msgs::msg::Point>("/mission_waypoint", 10);
    mission_state_pub_ = this->create_publisher<drone_interfaces::msg::MissionState>("/mission_state", 10);
    mission_state_str_pub_ = this->create_publisher<std_msgs::msg::String>("/mission_state_str", 10);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      this->get_parameter("pose_topic").as_string(), 10, [this](const nav_msgs::msg::Odometry & msg) {
        current_x_ = msg.pose.pose.position.x;
        current_y_ = msg.pose.pose.position.y;
        current_z_ = msg.pose.pose.position.z;

        const auto & q = msg.pose.pose.orientation;
        const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
        const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
        current_yaw_ = std::atan2(siny_cosp, cosy_cosp);

        geometry_msgs::msg::TransformStamped tf_msg;
        tf_msg.header.stamp = this->now();
        tf_msg.header.frame_id = "odom";
        tf_msg.child_frame_id = "base_link";
        tf_msg.transform.translation.x = current_x_;
        tf_msg.transform.translation.y = current_y_;
        tf_msg.transform.translation.z = current_z_;
        tf_msg.transform.rotation = q;
        tf_broadcaster_->sendTransform(tf_msg);

        last_odom_time_ = this->now();
        received_first_odom_ = true;
      });

    this->declare_parameter("kp", 1.2);
    this->declare_parameter("kp_yaw", 1.5);
    this->declare_parameter("max_speed", 1.5);
    this->declare_parameter("max_yaw_rate", 1.2);
    this->declare_parameter("takeoff_alt", 2.0);
    this->declare_parameter("hover_duration", 2.0);
    this->declare_parameter("lookahead_dist", 1.45);
    this->declare_parameter("max_accel", 2.2);
    this->declare_parameter("waypoint_tolerance", 0.35);
    this->declare_parameter("home_tolerance", 0.5);
    this->declare_parameter("freeze_timeout", 0.5);
    this->declare_parameter("hover_timeout", 1.0);
    this->declare_parameter("emergency_timeout", 3.0);
    this->declare_parameter("safety_bubble_cost", 65.0);
    this->declare_parameter("safety_repulsion_gain", 0.75);
    this->declare_parameter("min_scan_brake_dist", 0.75);
    this->declare_parameter("min_scan_slow_dist", 1.15);

    home_ = {0.0, 0.0, this->get_parameter("takeoff_alt").as_double()};

    battery_sub_ = this->create_subscription<sensor_msgs::msg::BatteryState>(
      "/battery", 10, [this](const sensor_msgs::msg::BatteryState & msg) {
        if (msg.percentage >= 0.0f && msg.percentage <= 1.0f) {
          battery_percent_ = msg.percentage * 100.0f;
          received_battery_ = true;
        }
      });

    return_home_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      "/return_home", 10, [this](const std_msgs::msg::Bool & msg) {
        if (msg.data && state_ != MissionState::LAND) {
          RCLCPP_INFO(this->get_logger(), "Operator requested return home.");
          set_state(MissionState::RETURN_HOME);
        }
      });

    mission_abort_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      "/mission_abort", 10, [this](const std_msgs::msg::Bool & msg) {
        if (msg.data && state_ != MissionState::LAND) {
          RCLCPP_WARN(this->get_logger(), "Mission aborted! Returning home.");
          set_state(MissionState::RETURN_HOME);
        }
      });

    obstacle_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      "/obstacle_detected", 10, [this](const std_msgs::msg::Bool & msg) {
        obstacle_detected_ = msg.data;
      });

    collision_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      "/collision_warning", 10, [this](const std_msgs::msg::Bool & msg) {
        collision_warning_ = msg.data;
      });

    avoid_offset_sub_ = this->create_subscription<geometry_msgs::msg::Point>(
      "/avoidance_offset", 10, [this](const geometry_msgs::msg::Point & msg) {
        avoidance_offset_ = msg;
      });

    path_sub_ = this->create_subscription<nav_msgs::msg::Path>(
      "/planned_path", 10, [this](const nav_msgs::msg::Path::SharedPtr msg) {
        latest_path_ = msg;
        last_path_time_ = this->now();
        has_path_ = true;
      });

    flow_sub_ = this->create_subscription<drone_interfaces::msg::FlowStatus>(
      "/flow_status", 10, [this](const drone_interfaces::msg::FlowStatus & msg) {
        latest_flow_ = msg;
        last_flow_time_ = this->now();
        has_flow_ = true;
      });

    grid_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/occupancy_grid", 10, [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
        latest_grid_ = msg;
        last_grid_time_ = this->now();
      });

    scan_sub_ = this->create_subscription<drone_interfaces::msg::MonoScan>(
      "/mono_scan", 10, [this](const drone_interfaces::msg::MonoScan::SharedPtr msg) {
        latest_scan_ = msg;
        last_scan_time_ = this->now();
      });

    landing_target_sub_ = this->create_subscription<geometry_msgs::msg::PointStamped>(
      "/landing_target", 10, [this](const geometry_msgs::msg::PointStamped & msg) {
        landing_target_ = msg;
        last_landing_target_time_ = this->now();
        has_landing_target_ = true;
      });

    land_detected_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      "/land_detected", 10, [this](const std_msgs::msg::Bool & msg) {
        fcu_land_detected_ = msg.data;
      });

    // 20 Hz control loop obeying /clock when use_sim_time:=true
    timer_ = this->create_timer(50ms, std::bind(&MissionController::control_loop, this));
  }

private:
  const char * state_to_string(MissionState state) const {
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

  void set_state(MissionState new_state) {
    if (state_ == new_state) {
      return;
    }
    RCLCPP_INFO(
      this->get_logger(),
      "State changed: %s -> %s",
      state_to_string(state_),
      state_to_string(new_state));
    state_ = new_state;
  }

  double normalize_angle(double angle) const {
    while (angle > PI) angle -= 2.0 * PI;
    while (angle < -PI) angle += 2.0 * PI;
    return angle;
  }

  void update_params() {
    params_.kp = this->get_parameter("kp").as_double();
    params_.kp_yaw = this->get_parameter("kp_yaw").as_double();
    params_.max_speed = this->get_parameter("max_speed").as_double();
    params_.max_yaw_rate = this->get_parameter("max_yaw_rate").as_double();
    params_.takeoff_alt = this->get_parameter("takeoff_alt").as_double();
    params_.hover_duration = this->get_parameter("hover_duration").as_double();
    params_.lookahead_dist = this->get_parameter("lookahead_dist").as_double();
    params_.max_accel = this->get_parameter("max_accel").as_double();
    params_.waypoint_tolerance = this->get_parameter("waypoint_tolerance").as_double();
    params_.home_tolerance = this->get_parameter("home_tolerance").as_double();
    params_.freeze_timeout = this->get_parameter("freeze_timeout").as_double();
    params_.hover_timeout = this->get_parameter("hover_timeout").as_double();
    params_.emergency_timeout = this->get_parameter("emergency_timeout").as_double();
  }

  int sample_grid_cost(double wx, double wy) const {
    if (!latest_grid_ || (this->now() - last_grid_time_).seconds() > 1.5) {
      return -1;
    }
    const auto & g = *latest_grid_;
    const int gx = static_cast<int>(std::floor((wx - g.info.origin.position.x) / g.info.resolution));
    const int gy = static_cast<int>(std::floor((wy - g.info.origin.position.y) / g.info.resolution));
    if (gx < 0 || gx >= static_cast<int>(g.info.width) ||
        gy < 0 || gy >= static_cast<int>(g.info.height))
    {
      return -1;
    }
    return static_cast<int>(g.data[static_cast<size_t>(gy * static_cast<int>(g.info.width) + gx)]);
  }

  void compute_esdf_repulsion(double & rep_wx, double & rep_wy, int & max_cost) const {
    rep_wx = 0.0;
    rep_wy = 0.0;
    max_cost = sample_grid_cost(current_x_, current_y_);
    if (max_cost < 0 || !latest_grid_) {
      return;
    }
    const double res = latest_grid_->info.resolution;
    const double min_cost_trig = this->get_parameter("safety_bubble_cost").as_double();
    const double rep_gain = this->get_parameter("safety_repulsion_gain").as_double();

    // Central difference gradient of ESDF cost (-nabla cost points into open space)
    const int cx_p = std::max(0, sample_grid_cost(current_x_ + res, current_y_));
    const int cx_m = std::max(0, sample_grid_cost(current_x_ - res, current_y_));
    const int cy_p = std::max(0, sample_grid_cost(current_x_, current_y_ + res));
    const int cy_m = std::max(0, sample_grid_cost(current_x_, current_y_ - res));
    max_cost = std::max({max_cost, cx_p, cx_m, cy_p, cy_m});
    if (max_cost < min_cost_trig) {
      return;
    }

    double gx = -static_cast<double>(cx_p - cx_m);
    double gy = -static_cast<double>(cy_p - cy_m);
    double g_norm = std::hypot(gx, gy);
    if (g_norm < 1e-3) {
      int best_c = 101;
      for (int dx = -2; dx <= 2; ++dx) {
        for (int dy = -2; dy <= 2; ++dy) {
          if (dx == 0 && dy == 0) continue;
          const int c = sample_grid_cost(current_x_ + dx * res, current_y_ + dy * res);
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
      const double scale = std::clamp(
        (static_cast<double>(max_cost) - min_cost_trig) / std::max(1.0, 100.0 - min_cost_trig),
        0.0, 1.0);
      rep_wx = (gx / g_norm) * rep_gain * scale;
      rep_wy = (gy / g_norm) * rep_gain * scale;
    }
  }

  double min_scan_front(double half_angle_rad, double & open_side_sign) const {
    open_side_sign = 1.0;
    if (!latest_scan_ || (this->now() - last_scan_time_).seconds() > 0.8 || latest_scan_->ranges.empty()) {
      return 99.0;
    }
    double r_min = 99.0;
    double left_sum = 0.0, right_sum = 0.0;
    int left_cnt = 0, right_cnt = 0;
    for (size_t k = 0; k < latest_scan_->ranges.size(); ++k) {
      if (k < latest_scan_->valid.size() && !latest_scan_->valid[k]) {
        continue;
      }
      const float r = latest_scan_->ranges[k];
      if (!std::isfinite(r) || r <= 0.1f) continue;
      const double az = latest_scan_->angle_min + (static_cast<double>(k) + 0.5) * latest_scan_->angle_increment;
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

  void apply_safety_bubble(geometry_msgs::msg::TwistStamped & cmd, bool flow_fresh) const {
    const double cos_y = std::cos(current_yaw_);
    const double sin_y = std::sin(current_yaw_);
    double vx_w = cmd.twist.linear.x * cos_y - cmd.twist.linear.y * sin_y;
    double vy_w = cmd.twist.linear.x * sin_y + cmd.twist.linear.y * cos_y;

    double rep_wx = 0.0, rep_wy = 0.0;
    int local_cost = -1;
    compute_esdf_repulsion(rep_wx, rep_wy, local_cost);
    const double min_cost_trig = this->get_parameter("safety_bubble_cost").as_double();
    const double r_norm = std::hypot(rep_wx, rep_wy);
    if (local_cost >= min_cost_trig && r_norm > 1e-4) {
      const double nx = rep_wx / r_norm;
      const double ny = rep_wy / r_norm;
      const double v_outward = vx_w * nx + vy_w * ny;
      const double allow_inward = (local_cost >= 90)
        ? 0.0
        : 0.45 * (100.0 - static_cast<double>(local_cost)) / std::max(1.0, 100.0 - min_cost_trig);
      if (v_outward < -allow_inward) {
        const double corr = -allow_inward - v_outward;
        vx_w += corr * nx;
        vy_w += corr * ny;
      }
      vx_w += rep_wx;
      vy_w += rep_wy;
    }

    const int ahead_cost = sample_grid_cost(current_x_ + vx_w * 0.35, current_y_ + vy_w * 0.35);
    if (ahead_cost >= 95 && r_norm > 1e-4) {
      const double nx = rep_wx / r_norm;
      const double ny = rep_wy / r_norm;
      const double v_outward = vx_w * nx + vy_w * ny;
      if (v_outward < 0.0) {
        vx_w -= v_outward * nx;
        vy_w -= v_outward * ny;
      }
    }

    double bx = vx_w * cos_y + vy_w * sin_y;
    double by = -vx_w * sin_y + vy_w * cos_y;

    double open_side = 1.0;
    const double scan_r = min_scan_front(0.50, open_side);
    const double slow_d = this->get_parameter("min_scan_slow_dist").as_double();
    const double brake_d = this->get_parameter("min_scan_brake_dist").as_double();
    if (scan_r < slow_d) {
      const double allow_scale = std::clamp((scan_r - brake_d) / std::max(0.1, slow_d - brake_d), 0.0, 1.0);
      if (bx > 0.0) {
        bx *= allow_scale;
      }
      if (scan_r < brake_d) {
        bx = std::min(bx, -0.35);
        by += 0.45 * open_side;
      }
    }
    if (flow_fresh && latest_flow_.texture_dropout && bx > 0.35) {
      bx = 0.35;
    }

    const double h_norm = std::hypot(bx, by);
    if (h_norm > params_.max_speed && h_norm > 1e-4) {
      bx *= (params_.max_speed / h_norm);
      by *= (params_.max_speed / h_norm);
    }
    cmd.twist.linear.x = bx;
    cmd.twist.linear.y = by;
  }

  Waypoint select_lookahead(const Waypoint & goal) const {
    if (!has_path_ || !latest_path_ || latest_path_->poses.empty() ||
        (this->now() - last_path_time_).seconds() > 1.5)
    {
      return goal;
    }
    const auto & poses = latest_path_->poses;
    const auto & last_p = poses.back().pose.position;
    if (std::hypot(last_p.x - goal.x, last_p.y - goal.y) > 3.2) {
      return goal;
    }

    const int local_cost = sample_grid_cost(current_x_, current_y_);
    const double active_lookahead = (local_cost >= 40)
      ? std::min(params_.lookahead_dist, 0.85)
      : params_.lookahead_dist;

    size_t closest_idx = 0;
    double best_d = std::hypot(poses[0].pose.position.x - current_x_, poses[0].pose.position.y - current_y_);
    for (size_t i = 1; i < poses.size(); ++i) {
      const double d = std::hypot(poses[i].pose.position.x - current_x_, poses[i].pose.position.y - current_y_);
      if (d < best_d) {
        best_d = d;
        closest_idx = i;
      }
    }

    for (size_t i = closest_idx + 1; i < poses.size(); ++i) {
      const double d = std::hypot(poses[i].pose.position.x - current_x_, poses[i].pose.position.y - current_y_);
      if (d >= active_lookahead) {
        return {poses[i].pose.position.x, poses[i].pose.position.y, goal.z};
      }
    }
    return {last_p.x, last_p.y, goal.z};
  }

  bool fly_toward(
    const Waypoint & carrot,
    const Waypoint & final_goal,
    double tolerance,
    geometry_msgs::msg::TwistStamped & cmd)
  {
    const double cx_err = carrot.x - current_x_;
    const double cy_err = carrot.y - current_y_;
    const double cz_err = final_goal.z - current_z_;
    const double carrot_dist = std::hypot(cx_err, cy_err);

    cmd.twist.linear.z = std::clamp(params_.kp * cz_err, -params_.max_speed, params_.max_speed);

    // Body FLU error
    const double cos_y = std::cos(current_yaw_);
    const double sin_y = std::sin(current_yaw_);
    const double body_ex = cx_err * cos_y + cy_err * sin_y;
    const double body_ey = -cx_err * sin_y + cy_err * cos_y;

    if (carrot_dist > 0.3) {
      const double target_yaw = std::atan2(cy_err, cx_err);
      const double yaw_error = normalize_angle(target_yaw - current_yaw_);
      cmd.twist.angular.z = std::clamp(
        params_.kp_yaw * yaw_error, -params_.max_yaw_rate, params_.max_yaw_rate);

      // Look-where-you-fly yaw gate: strictly inside 30 deg camera half-FOV (0.42 rad = 24 deg)
      const double abs_yaw = std::abs(yaw_error);
      double vx = params_.kp * body_ex;
      double vy = params_.kp * body_ey;
      if (abs_yaw > 0.42) {
        const double h_norm = std::hypot(vx, vy);
        const double cap = 0.14;
        if (h_norm > cap && h_norm > 1e-4) {
          vx *= (cap / h_norm);
          vy *= (cap / h_norm);
        }
      } else {
        const double align_scale = std::clamp(std::cos(yaw_error * 1.15), 0.30, 1.0);
        vx *= align_scale;
        vy *= align_scale;
        const double h_norm = std::hypot(vx, vy);
        if (h_norm > params_.max_speed) {
          vx *= (params_.max_speed / h_norm);
          vy *= (params_.max_speed / h_norm);
        }
      }
      cmd.twist.linear.x = vx;
      cmd.twist.linear.y = vy;
    } else {
      cmd.twist.angular.z = 0.0;
      cmd.twist.linear.x = std::clamp(params_.kp * body_ex, -params_.max_speed, params_.max_speed);
      cmd.twist.linear.y = std::clamp(params_.kp * body_ey, -params_.max_speed, params_.max_speed);
    }

    return std::hypot(final_goal.x - current_x_, final_goal.y - current_y_) < tolerance &&
           std::abs(final_goal.z - current_z_) < tolerance;
  }

  void publish_mission_telemetry(const Waypoint & target) {
    drone_interfaces::msg::MissionState ms;
    ms.state = state_to_string(state_);
    ms.current_waypoint_idx = static_cast<uint32_t>(current_wp_idx_);
    ms.current_target.x = target.x;
    ms.current_target.y = target.y;
    ms.current_target.z = target.z;
    ms.battery_percent = static_cast<float>(battery_percent_);
    ms.failsafe_active = (failsafe_level_ != FailsafeLevel::NONE);
    mission_state_pub_->publish(ms);

    std_msgs::msg::String ms_str;
    ms_str.data = ms.failsafe_active ? ("FAILSAFE_" + ms.state) : ms.state;
    mission_state_str_pub_->publish(ms_str);

    geometry_msgs::msg::Point wp_msg;
    wp_msg.x = target.x;
    wp_msg.y = target.y;
    wp_msg.z = target.z;
    mission_wp_pub_->publish(wp_msg);
  }

  void control_loop() {
    if (!received_first_odom_) {
      return;
    }

    update_params();
    home_.z = params_.takeoff_alt;

    const Waypoint active_goal = (state_ == MissionState::RETURN_HOME || current_wp_idx_ >= waypoints_.size())
      ? home_
      : waypoints_[current_wp_idx_];
    publish_mission_telemetry(active_goal);

    const double odom_age = (this->now() - last_odom_time_).seconds();
    geometry_msgs::msg::TwistStamped cmd;
    cmd.header.stamp = this->now();
    cmd.header.frame_id = "base_link";

    if (odom_age < params_.freeze_timeout) {
      failsafe_level_ = FailsafeLevel::NONE;
    } else if (odom_age < params_.hover_timeout) {
      failsafe_level_ = FailsafeLevel::FREEZE;
    } else if (odom_age < params_.emergency_timeout) {
      failsafe_level_ = FailsafeLevel::HOVER;
    } else {
      failsafe_level_ = FailsafeLevel::EMERGENCY_LAND;
    }

    switch (failsafe_level_) {
      case FailsafeLevel::NONE:
        break;
      case FailsafeLevel::FREEZE:
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "Odometry delayed. Freezing.");
        cmd_pub_->publish(cmd);
        return;
      case FailsafeLevel::HOVER:
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "Odometry stale. Hovering...");
        cmd_pub_->publish(cmd);
        return;
      case FailsafeLevel::EMERGENCY_LAND:
        set_state(MissionState::LAND);
        failsafe_land_ = true;
        break;
    }

    if (!received_battery_) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 5000, "Waiting for battery data...");
    } else if (state_ != MissionState::LAND) {
      if (battery_percent_ < 15.0) {
        RCLCPP_ERROR_THROTTLE(
          this->get_logger(), *this->get_clock(), 1000,
          "Critical battery (%.1f%%)! Landing immediately.", battery_percent_);
        set_state(MissionState::LAND);
      } else if (battery_percent_ < 30.0 && state_ != MissionState::RETURN_HOME) {
        RCLCPP_WARN(this->get_logger(), "Low battery (%.1f%%)! Returning home.", battery_percent_);
        set_state(MissionState::RETURN_HOME);
      }
    }

    const bool path_fresh = has_path_ && latest_path_ && !latest_path_->poses.empty() &&
      (this->now() - last_path_time_).seconds() < 1.5;
    const bool flow_fresh = has_flow_ && (this->now() - last_flow_time_).seconds() < 0.8;
    const bool flow_urgent = flow_fresh && latest_flow_.obstacle_looming && latest_flow_.center_ttc < 0.90f;
    double scan_open_side = 1.0;
    const double scan_r_min = min_scan_front(0.50, scan_open_side);
    const double brake_d = this->get_parameter("min_scan_brake_dist").as_double();
    const bool scan_urgent = (scan_r_min <= brake_d);

    // Timeout-differentiated stall guard: never disable stall detection during pinned yawing
    bool stalled = false;
    if (state_ == MissionState::FLY_TO_WAYPOINT ||
        state_ == MissionState::RETURN_HOME ||
        state_ == MissionState::AVOID_OBSTACLE)
    {
      const double stall_limit = (std::abs(prev_cmd_wz_) > 0.45) ? 3.2 : 1.4;
      if (!has_progress_anchor_) {
        progress_x_ = current_x_;
        progress_y_ = current_y_;
        last_progress_time_ = this->now();
        has_progress_anchor_ = true;
      } else if (std::hypot(current_x_ - progress_x_, current_y_ - progress_y_) > 0.22) {
        progress_x_ = current_x_;
        progress_y_ = current_y_;
        last_progress_time_ = this->now();
      } else if ((this->now() - last_progress_time_).seconds() > stall_limit) {
        stalled = true;
      }
    } else {
      has_progress_anchor_ = false;
    }

    // Trigger avoidance reflex on imminent flow/scan, stall, or unplanned tracked/collision threat
    const bool emergency_avoid = flow_urgent || scan_urgent || stalled ||
      ((collision_warning_ || obstacle_detected_) && (!path_fresh || scan_r_min < 1.15));
    const double cooldown_s = (stalled || scan_urgent) ? 1.5 : 3.5;
    const bool avoid_cooldown_ok = !has_avoided_ || (this->now() - last_avoid_time_).seconds() > cooldown_s;
    bool just_entered_avoid = false;
    if (emergency_avoid &&
        state_ != MissionState::TAKEOFF &&
        state_ != MissionState::HOVER &&
        state_ != MissionState::LAND &&
        state_ != MissionState::RETURN_HOME &&
        state_ != MissionState::AVOID_OBSTACLE &&
        avoid_cooldown_ok)
    {
      bool skip_to_next_wp = false;
      if (state_ == MissionState::FLY_TO_WAYPOINT && current_wp_idx_ < waypoints_.size()) {
        if (wp_avoid_idx_ != current_wp_idx_ ||
            wp_avoid_window_start_.nanoseconds() == 0 ||
            (this->now() - wp_avoid_window_start_).seconds() > 18.0)
        {
          wp_avoid_idx_ = current_wp_idx_;
          wp_avoid_count_ = 1;
          wp_avoid_window_start_ = this->now();
        } else {
          wp_avoid_count_++;
        }
        const auto & g = waypoints_[current_wp_idx_];
        const double dist_to_goal = std::hypot(g.x - current_x_, g.y - current_y_);
        if (wp_avoid_count_ >= 3 && dist_to_goal <= 2.2) {
          RCLCPP_WARN(
            this->get_logger(),
            "Waypoint %zu unreachable/blocked after %d avoids (dist=%.2fm); advancing mission.",
            current_wp_idx_, wp_avoid_count_, dist_to_goal);
          wp_avoid_count_ = 0;
          has_avoid_target_ = false;
          avoid_from_stall_ = false;
          has_progress_anchor_ = false;
          has_wp_progress_ = false;
          current_wp_idx_++;
          if (current_wp_idx_ >= waypoints_.size()) {
            set_state(MissionState::RETURN_HOME);
          }
          skip_to_next_wp = true;
        }
      }
      if (!skip_to_next_wp) {
        resume_state_ = state_;
        avoid_from_stall_ = stalled || scan_urgent;
        if (flow_fresh && std::abs(latest_flow_.steer_bias) > 0.12f) {
          avoid_steer_sign_ = (latest_flow_.steer_bias >= 0.0f) ? 1.0 : -1.0;
        } else {
          avoid_steer_sign_ = scan_open_side;
        }
        double ox = avoid_from_stall_ ? -0.9 : avoidance_offset_.x;
        double oy = avoidance_offset_.y;
        if (oy == 0.0 && avoidance_offset_.z == 0.0) {
          oy = 1.2 * avoid_steer_sign_;
        }
        const double h_step = std::hypot(ox, oy);
        if (h_step > 1.5) {
          const double scale = 1.5 / h_step;
          ox *= scale;
          oy *= scale;
        }
        const double oz = avoidance_offset_.z;
        const double cos_y = std::cos(current_yaw_);
        const double sin_y = std::sin(current_yaw_);

        const std::pair<double, double> cands[4] = {
          {ox, oy},
          {0.0, 1.35 * avoid_steer_sign_},
          {0.0, -1.35 * avoid_steer_sign_},
          {-0.95, 0.45 * avoid_steer_sign_}
        };
        double best_wx = current_x_ + (ox * cos_y - oy * sin_y);
        double best_wy = current_y_ + (ox * sin_y + oy * cos_y);
        int best_c = 101;
        for (const auto & cand : cands) {
          const double wx = current_x_ + (cand.first * cos_y - cand.second * sin_y);
          const double wy = current_y_ + (cand.first * sin_y + cand.second * cos_y);
          const int c = sample_grid_cost(wx, wy);
          if (c < 0) {
            best_wx = wx;
            best_wy = wy;
            break;
          }
          if (c < best_c) {
            best_c = c;
            best_wx = wx;
            best_wy = wy;
          }
        }
        avoid_target_.x = best_wx;
        avoid_target_.y = best_wy;
        avoid_target_.z = std::clamp(current_z_ + oz, 1.5, 3.2);
        avoid_enter_time_ = this->now();
        has_avoid_target_ = true;
        has_progress_anchor_ = false;
        just_entered_avoid = true;
        set_state(MissionState::AVOID_OBSTACLE);
      }
    }

    switch (state_) {
      case MissionState::TAKEOFF: {
        const double error_z = params_.takeoff_alt - current_z_;
        cmd.twist.linear.z = std::clamp(params_.kp * error_z, -params_.max_speed, params_.max_speed);
        if (std::abs(error_z) < 0.15) {
          RCLCPP_INFO(this->get_logger(), "Reached %.1fm! Switching to FLY_TO_WAYPOINT.", params_.takeoff_alt);
          set_state(MissionState::FLY_TO_WAYPOINT);
        }
        break;
      }

      case MissionState::FLY_TO_WAYPOINT: {
        if (current_wp_idx_ >= waypoints_.size()) {
          set_state(MissionState::RETURN_HOME);
        } else {
          const Waypoint & goal = waypoints_[current_wp_idx_];
          const double dist_to_goal = std::hypot(goal.x - current_x_, goal.y - current_y_);
          if (!has_wp_progress_ || wp_progress_idx_ != current_wp_idx_) {
            wp_progress_idx_ = current_wp_idx_;
            wp_best_goal_dist_ = dist_to_goal;
            wp_progress_time_ = this->now();
            has_wp_progress_ = true;
          } else if (dist_to_goal + 0.35 < wp_best_goal_dist_) {
            wp_best_goal_dist_ = dist_to_goal;
            wp_progress_time_ = this->now();
          } else if (dist_to_goal <= 2.5 && (this->now() - wp_progress_time_).seconds() >= 14.0) {
            RCLCPP_WARN(
              this->get_logger(),
              "Waypoint %zu stalled near goal (dist=%.2fm for 14s); advancing mission.",
              current_wp_idx_, dist_to_goal);
            wp_avoid_count_ = 0;
            has_wp_progress_ = false;
            has_progress_anchor_ = false;
            current_wp_idx_++;
            if (current_wp_idx_ >= waypoints_.size()) {
              set_state(MissionState::RETURN_HOME);
            }
            break;
          }

          Waypoint effective_goal = goal;
          const bool path_fresh_local = has_path_ && latest_path_ && !latest_path_->poses.empty() &&
            (this->now() - last_path_time_).seconds() <= 1.5;
          if (path_fresh_local) {
            const auto & last_p = latest_path_->poses.back().pose.position;
            const double d_snap = std::hypot(last_p.x - goal.x, last_p.y - goal.y);
            if (d_snap <= 3.2 && d_snap > 0.35) {
              effective_goal = {last_p.x, last_p.y, goal.z};
            }
          }

          const Waypoint carrot = select_lookahead(goal);
          if (fly_toward(carrot, effective_goal, params_.waypoint_tolerance, cmd)) {
            hover_start_time_ = this->now();
            wp_avoid_count_ = 0;
            has_wp_progress_ = false;
            RCLCPP_INFO(
              this->get_logger(),
              "Reached waypoint %zu (%.1f, %.1f, %.1f) at yaw %.2f rad. Hovering...",
              current_wp_idx_, effective_goal.x, effective_goal.y, effective_goal.z, current_yaw_);
            set_state(MissionState::HOVER);
          }
        }
        break;
      }

      case MissionState::HOVER: {
        RCLCPP_INFO_THROTTLE(
          this->get_logger(), *this->get_clock(), 1000,
          "Hovering at (%.2f, %.2f, %.2f), yaw: %.2f rad...",
          current_x_, current_y_, current_z_, current_yaw_);

        const double hover_elapsed = (this->now() - hover_start_time_).seconds();
        if (hover_elapsed >= params_.hover_duration * 0.5 && hover_elapsed < params_.hover_duration) {
          const Waypoint & next_wp =
            (current_wp_idx_ + 1 < waypoints_.size()) ? waypoints_[current_wp_idx_ + 1] : home_;
          const double dx_next = next_wp.x - current_x_;
          const double dy_next = next_wp.y - current_y_;
          if (std::hypot(dx_next, dy_next) > 0.5) {
            const double next_yaw = std::atan2(dy_next, dx_next);
            const double yaw_err = normalize_angle(next_yaw - current_yaw_);
            cmd.twist.angular.z = std::clamp(
              params_.kp_yaw * yaw_err, -params_.max_yaw_rate, params_.max_yaw_rate);
          }
        }

        if (hover_elapsed >= params_.hover_duration) {
          current_wp_idx_++;
          wp_avoid_count_ = 0;
          has_wp_progress_ = false;
          if (current_wp_idx_ >= waypoints_.size()) {
            RCLCPP_INFO(this->get_logger(), "All waypoints complete! Returning home.");
            set_state(MissionState::RETURN_HOME);
          } else {
            set_state(MissionState::FLY_TO_WAYPOINT);
          }
        }
        break;
      }

      case MissionState::AVOID_OBSTACLE: {
        RCLCPP_INFO_THROTTLE(
          this->get_logger(), *this->get_clock(), 1000,
          "Avoiding obstacle toward (%.1f, %.1f, %.1f)...",
          avoid_target_.x, avoid_target_.y, avoid_target_.z);

        const double avoid_elapsed = (this->now() - avoid_enter_time_).seconds();
        const bool avoid_timed_out = avoid_elapsed > 2.2;
        if (!just_entered_avoid && (stalled || avoid_timed_out)) {
          RCLCPP_WARN(
            this->get_logger(),
            "Avoidance %s; yielding back to A* path.",
            stalled ? "stalled" : "timed out");
          last_avoid_time_ = this->now();
          has_avoided_ = true;
          has_avoid_target_ = false;
          avoid_from_stall_ = false;
          has_progress_anchor_ = false;
          set_state(resume_state_);
        } else if (avoid_from_stall_ && avoid_elapsed < 0.95) {
          // Direct body-frame reverse + lateral peel + slight climb to pull cleanly off pinned wall corners
          cmd.twist.linear.x = -0.85;
          cmd.twist.linear.y = 0.40 * avoid_steer_sign_;
          cmd.twist.linear.z = (current_z_ < 3.2) ? 0.25 : 0.0;
          cmd.twist.angular.z = 0.45 * avoid_steer_sign_;
        } else if (has_avoid_target_) {
          if (fly_toward(avoid_target_, avoid_target_, params_.waypoint_tolerance, cmd)) {
            RCLCPP_INFO(this->get_logger(), "Reached avoidance waypoint! Resuming mission.");
            last_avoid_time_ = this->now();
            has_avoided_ = true;
            has_avoid_target_ = false;
            avoid_from_stall_ = false;
            has_progress_anchor_ = false;
            set_state(resume_state_);
          }
        } else if (!obstacle_detected_ && !collision_warning_ && !flow_urgent) {
          last_avoid_time_ = this->now();
          has_avoided_ = true;
          avoid_from_stall_ = false;
          has_progress_anchor_ = false;
          set_state(resume_state_);
        }
        break;
      }

      case MissionState::RETURN_HOME: {
        const Waypoint carrot = select_lookahead(home_);
        if (fly_toward(carrot, home_, params_.home_tolerance, cmd)) {
          RCLCPP_INFO(
            this->get_logger(),
            "Reached home (%.1f, %.1f, %.1f). Switching to LAND.",
            home_.x, home_.y, home_.z);
          set_state(MissionState::LAND);
        }
        break;
      }

      case MissionState::LAND: {
        const double error_z = 0.0 - current_z_;
        // Visual precision landing alignment from downward ArUco camera when fresh
        if (has_landing_target_ && (this->now() - last_landing_target_time_).seconds() < 0.8) {
          cmd.twist.linear.x = std::clamp(0.8 * landing_target_.point.x, -0.6, 0.6);
          cmd.twist.linear.y = std::clamp(0.8 * landing_target_.point.y, -0.6, 0.6);
        }
        cmd.twist.linear.z = std::clamp(params_.kp * error_z, -params_.max_speed, -0.25);

        if (failsafe_land_) {
          current_z_ += cmd.twist.linear.z * 0.05;
        }

        if (fcu_land_detected_ || current_z_ < 0.12) {
          failsafe_land_ = false;
          RCLCPP_INFO(this->get_logger(), "Landed! Mission Complete.");
          geometry_msgs::msg::TwistStamped stop;
          stop.header = cmd.header;
          cmd_pub_->publish(stop);
          timer_->cancel();
          return;
        }
        break;
      }
    }

    // 20 Hz Reactive ESDF + Pseudo-LiDAR Safety Bubble during horizontal flight
    if (state_ == MissionState::FLY_TO_WAYPOINT ||
        state_ == MissionState::RETURN_HOME ||
        state_ == MissionState::AVOID_OBSTACLE)
    {
      apply_safety_bubble(cmd, flow_fresh);
    }

    // S-curve velocity slew limiting (smooth flight, protects motors & camera stabilization)
    const double max_dv = std::max(params_.max_accel, params_.max_speed * 2.5) * 0.05;
    auto slew = [max_dv](double target, double & prev) {
      const double delta = std::clamp(target - prev, -max_dv, max_dv);
      prev += delta;
      return prev;
    };
    cmd.twist.linear.x = slew(cmd.twist.linear.x, prev_cmd_vx_);
    cmd.twist.linear.y = slew(cmd.twist.linear.y, prev_cmd_vy_);
    cmd.twist.linear.z = slew(cmd.twist.linear.z, prev_cmd_vz_);
    prev_cmd_wz_ = cmd.twist.angular.z;

    cmd_pub_->publish(cmd);
  }

  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Point>::SharedPtr mission_wp_pub_;
  rclcpp::Publisher<drone_interfaces::msg::MissionState>::SharedPtr mission_state_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mission_state_str_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr battery_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr return_home_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr mission_abort_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr obstacle_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr collision_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Point>::SharedPtr avoid_offset_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Subscription<drone_interfaces::msg::FlowStatus>::SharedPtr flow_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_sub_;
  rclcpp::Subscription<drone_interfaces::msg::MonoScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr landing_target_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr land_detected_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  rclcpp::Time hover_start_time_;
  rclcpp::Time last_avoid_time_;
  rclcpp::Time avoid_enter_time_;
  rclcpp::Time last_path_time_;
  rclcpp::Time last_flow_time_;
  rclcpp::Time last_grid_time_;
  rclcpp::Time last_scan_time_;
  rclcpp::Time last_landing_target_time_;
  rclcpp::Time last_odom_time_;
  rclcpp::Time last_progress_time_;
  rclcpp::Time wp_avoid_window_start_;
  rclcpp::Time wp_progress_time_;

  MissionState state_;
  MissionState resume_state_;
  ControllerParams params_{};
  Waypoint home_{0.0, 0.0, 2.0};
  Waypoint avoid_target_{0.0, 0.0, 2.0};
  geometry_msgs::msg::Point avoidance_offset_{};
  nav_msgs::msg::Path::SharedPtr latest_path_;
  nav_msgs::msg::OccupancyGrid::SharedPtr latest_grid_;
  drone_interfaces::msg::MonoScan::SharedPtr latest_scan_;
  drone_interfaces::msg::FlowStatus latest_flow_{};
  geometry_msgs::msg::PointStamped landing_target_{};

  double battery_percent_ = 100.0;
  std::vector<Waypoint> waypoints_ = {
    {10.5, 10.5, 2.5},
    {-10.5, 10.5, 2.5},
    {10.5, -10.5, 2.5},
    {0.0, 0.0, 2.5}
  };
  size_t current_wp_idx_ = 0;
  size_t wp_avoid_idx_ = 0;
  size_t wp_progress_idx_ = 0;
  int wp_avoid_count_ = 0;

  double current_x_ = 0.0, current_y_ = 0.0, current_z_ = 0.0, current_yaw_ = 0.0;
  double progress_x_ = 0.0, progress_y_ = 0.0;
  double wp_best_goal_dist_ = 1e9;
  double prev_cmd_vx_ = 0.0, prev_cmd_vy_ = 0.0, prev_cmd_vz_ = 0.0, prev_cmd_wz_ = 0.0;
  double avoid_steer_sign_ = 1.0;
  FailsafeLevel failsafe_level_ = FailsafeLevel::NONE;

  bool failsafe_land_ = false;
  bool received_first_odom_ = false;
  bool received_battery_ = false;
  bool obstacle_detected_ = false;
  bool collision_warning_ = false;
  bool has_avoid_target_ = false;
  bool avoid_from_stall_ = false;
  bool has_avoided_ = false;
  bool has_path_ = false;
  bool has_flow_ = false;
  bool has_landing_target_ = false;
  bool has_progress_anchor_ = false;
  bool has_wp_progress_ = false;
  bool fcu_land_detected_ = false;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MissionController>());
  rclcpp::shutdown();
  return 0;
}
