// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#ifndef VISION_PKG__DETECTOR_NODE_HPP_
#define VISION_PKG__DETECTOR_NODE_HPP_

#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "image_geometry/pinhole_camera_model.hpp"
#include "opencv2/core.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"

#include "builtin_interfaces/msg/time.hpp"
#include "drone_common/lifecycle_helpers.hpp"
#include "drone_interfaces/msg/detections.hpp"
#include "drone_interfaces/msg/mono_scan.hpp"
#include "drone_interfaces/msg/terrain_status.hpp"
#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "vision_pkg/detector_interface.hpp"
#include "vision_pkg/mono_scan_builder.hpp"

namespace vision_pkg
{

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

/// Composable LifecycleNode orchestrating pluginlib IDetector backends and /mono_scan synthesis.
class DetectorNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  explicit DetectorNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~DetectorNode() override;

protected:
  CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;

private:
  std::string resolvePluginName() const;
  rcl_interfaces::msg::SetParametersResult onParameterChange(
    const std::vector<rclcpp::Parameter> & params);
  void imageCallback(const sensor_msgs::msg::Image::SharedPtr msg);
  void camInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg);
  void stopWorker();
  void workerLoop();
  void processFrame(
    const sensor_msgs::msg::Image::ConstSharedPtr & msg,
    const builtin_interfaces::msg::Time & stamp);

  std::unique_ptr<pluginlib::ClassLoader<IDetector>> plugin_loader_;
  std::shared_ptr<IDetector> detector_plugin_;
  MonoScanBuilder scan_builder_;
  std::unique_ptr<drone_common::FrequencyDiagnostic> diag_;

  rclcpp::TimerBase::SharedPtr auto_start_timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr cam_info_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<drone_interfaces::msg::MonoScan>::SharedPtr flow_scan_sub_;
  rclcpp::Subscription<drone_interfaces::msg::TerrainStatus>::SharedPtr terrain_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr terrain_cue_sub_;
  rclcpp_lifecycle::LifecyclePublisher<drone_interfaces::msg::Detections>::SharedPtr pub_;
  rclcpp_lifecycle::LifecyclePublisher<drone_interfaces::msg::MonoScan>::SharedPtr scan_pub_;

  drone_interfaces::msg::MonoScan::SharedPtr latest_flow_scan_;
  rclcpp::Time last_detection_time_;
  rclcpp::Time last_flow_scan_time_;
  rclcpp::Time last_agl_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_slope_time_{0, 0, RCL_ROS_TIME};
  image_geometry::PinholeCameraModel cam_model_;
  bool has_imu_ = false;
  bool has_odom_ = false;
  bool has_agl_ = false;
  bool has_slope_ = false;
  double pitch_rad_ = 0.0;
  double drone_z_ = 2.0;
  double agl_m_ = 2.0;
  double ground_pitch_rad_ = 0.0;

  std::mutex state_mutex_;
  std::mutex worker_mutex_;
  std::condition_variable worker_cv_;
  std::thread worker_thread_;
  sensor_msgs::msg::Image::ConstSharedPtr pending_msg_;
  builtin_interfaces::msg::Time pending_stamp_;
  cv::Mat undist_buf_;
  bool has_pending_frame_ = false;
  bool stop_worker_ = false;
};

}  // namespace vision_pkg

#endif  // VISION_PKG__DETECTOR_NODE_HPP_
