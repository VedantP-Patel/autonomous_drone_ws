// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#ifndef ISDC_AUTONOMY__MISSION_CONTROLLER_NODE_HPP_
#define ISDC_AUTONOMY__MISSION_CONTROLLER_NODE_HPP_

#include <memory>
#include <vector>

#include "diagnostic_updater/diagnostic_status_wrapper.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "tf2_ros/transform_broadcaster.hpp"

#include "drone_common/lifecycle_helpers.hpp"
#include "drone_interfaces/msg/flow_status.hpp"
#include "drone_interfaces/msg/mission_state.hpp"
#include "drone_interfaces/msg/mono_scan.hpp"
#include "drone_interfaces/msg/terrain_status.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "isdc_autonomy/failsafe_monitor.hpp"
#include "isdc_autonomy/mission_types.hpp"
#include "isdc_autonomy/safety_bubble.hpp"
#include "isdc_autonomy/terrain_follower.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"

namespace isdc_autonomy
{

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

/// Composable LifecycleNode orchestrating the 6-state autonomous flight controller.
class MissionControllerNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  explicit MissionControllerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

protected:
  CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;

private:
  void setState(MissionState new_state);
  ControllerParams readParams() const;
  SafetyBubbleConfig readSafetyConfig(double max_speed) const;
  rcl_interfaces::msg::SetParametersResult onParameterChange(
    const std::vector<rclcpp::Parameter> & params);
  void produceDiagnostics(diagnostic_updater::DiagnosticStatusWrapper & stat);
  void publishTelemetry(const Waypoint & target);
  void controlLoop();
  void handleEmergencyAvoid(bool flow_fresh, bool flow_urgent, bool scan_urgent,
    double scan_r_min, double scan_open_side, bool path_fresh, bool stalled,
    bool & just_entered_avoid);

  std::unique_ptr<drone_common::FrequencyDiagnostic> diag_;
  rclcpp::TimerBase::SharedPtr auto_start_timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;

  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::Point>::SharedPtr mission_wp_pub_;
  rclcpp_lifecycle::LifecyclePublisher<drone_interfaces::msg::MissionState>::SharedPtr state_pub_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::String>::SharedPtr state_str_pub_;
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
  rclcpp::Subscription<drone_interfaces::msg::TerrainStatus>::SharedPtr terrain_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr terrain_cue_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  rclcpp::Time hover_start_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_avoid_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time avoid_enter_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_path_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_flow_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_grid_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_scan_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_terrain_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_cue_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_landing_target_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_odom_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time wp_avoid_window_start_{0, 0, RCL_ROS_TIME};
  rclcpp::Time wp_progress_time_{0, 0, RCL_ROS_TIME};

  FailsafeMonitor failsafe_monitor_;
  MissionState state_ = MissionState::TAKEOFF;
  MissionState resume_state_ = MissionState::TAKEOFF;
  FailsafeLevel failsafe_level_ = FailsafeLevel::NONE;
  Waypoint home_{0.0, 0.0, 2.0};
  Waypoint avoid_target_{0.0, 0.0, 2.0};
  geometry_msgs::msg::Point avoidance_offset_{};
  nav_msgs::msg::Path::SharedPtr latest_path_;
  nav_msgs::msg::OccupancyGrid::SharedPtr latest_grid_;
  drone_interfaces::msg::MonoScan::SharedPtr latest_scan_;
  drone_interfaces::msg::FlowStatus latest_flow_{};
  drone_interfaces::msg::TerrainStatus latest_terrain_{};
  geometry_msgs::msg::Vector3Stamped latest_cue_{};
  geometry_msgs::msg::PointStamped landing_target_{};

  std::vector<Waypoint> waypoints_ = {
    {10.5, 10.5, 2.5},
    {-10.5, 10.5, 2.5},
    {10.5, -10.5, 2.5},
    {0.0, 0.0, 2.5}
  };
  double battery_percent_ = 100.0;
  size_t current_wp_idx_ = 0;
  size_t wp_avoid_idx_ = 0;
  size_t wp_progress_idx_ = 0;
  int wp_avoid_count_ = 0;
  double current_x_ = 0.0, current_y_ = 0.0, current_z_ = 0.0, current_yaw_ = 0.0;
  double wp_best_goal_dist_ = 1e9;
  double prev_cmd_vx_ = 0.0, prev_cmd_vy_ = 0.0, prev_cmd_vz_ = 0.0, prev_cmd_wz_ = 0.0;
  double avoid_steer_sign_ = 1.0;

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
  bool has_terrain_ = false;
  bool has_cue_ = false;
  bool has_landing_target_ = false;
  bool has_wp_progress_ = false;
  bool fcu_land_detected_ = false;
};

}  // namespace isdc_autonomy

#endif  // ISDC_AUTONOMY__MISSION_CONTROLLER_NODE_HPP_
