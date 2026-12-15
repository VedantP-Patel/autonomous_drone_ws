// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#include "vision_pkg/detector_node.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <functional>
#include <utility>

#include "cv_bridge/cv_bridge.hpp"
#include "opencv2/core/utility.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "tf2/LinearMath/Matrix3x3.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace vision_pkg
{

DetectorNode::DetectorNode(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("detector_node", options),
  last_detection_time_(0, 0, RCL_ROS_TIME),
  last_flow_scan_time_(0, 0, RCL_ROS_TIME)
{
  declare_parameter("detector_plugin", "auto");
  declare_parameter("detection_fps", 10.0);
  declare_parameter("image_topic", "/camera/front/image_raw");
  declare_parameter("camera_info_topic", "/camera/front/camera_info");
  declare_parameter("model_path", "");
  declare_parameter("depth_model_path", "");
  declare_parameter("depth_input_size", 192);
  declare_parameter("confidence_threshold", 0.45);
  declare_parameter("min_contour_area", 500.0);
  declare_parameter("min_box_width", 12);
  declare_parameter("min_box_height", 24);
  declare_parameter("gazebo_color_mode", true);
  declare_parameter("detect_walls", true);
  declare_parameter("adaptive_floor_seam", true);
  declare_parameter("hfov_rad", 1.047);
  declare_parameter("num_scan_rays", 24);
  declare_parameter("max_scan_range", 8.0);
  declare_parameter("reliable_image_qos", true);
  declare_parameter("cv_num_threads", 2);

  param_cb_handle_ = add_on_set_parameters_callback(
    std::bind(&DetectorNode::onParameterChange, this, std::placeholders::_1));
  diag_ = std::make_unique<drone_common::FrequencyDiagnostic>(
    this, "front_camera", "detector_fps", 1.0, 30.0);
  auto_start_timer_ = drone_common::setupAutoStartLifecycle(this, true);
}

DetectorNode::~DetectorNode()
{
  stopWorker();
  detector_plugin_.reset();
  plugin_loader_.reset();
}

std::string DetectorNode::resolvePluginName() const
{
  const std::string requested = get_parameter("detector_plugin").as_string();
  if (!requested.empty() && requested != "auto") {
    return requested;
  }
  const std::string model_path = get_parameter("model_path").as_string();
  if (!model_path.empty() && std::filesystem::exists(model_path) &&
    std::filesystem::file_size(model_path) > 1024)
  {
    return "vision_pkg::YoloOnnxDetector";
  }
  return get_parameter("gazebo_color_mode").as_bool() ?
         "vision_pkg::GazeboColorDetector" :
         "vision_pkg::FloorSeamDetector";
}

rcl_interfaces::msg::SetParametersResult DetectorNode::onParameterChange(
  const std::vector<rclcpp::Parameter> & params)
{
  rcl_interfaces::msg::SetParametersResult res;
  res.successful = true;
  for (const auto & p : params) {
    if (p.get_name() == "detection_fps" && p.as_double() <= 0.0) {
      res.successful = false;
      res.reason = "detection_fps must be > 0.0";
    } else if (p.get_name() == "confidence_threshold" &&
      (p.as_double() <= 0.0 || p.as_double() > 1.0))
    {
      res.successful = false;
      res.reason = "confidence_threshold must be in (0.0, 1.0]";
    } else if (p.get_name() == "num_scan_rays" &&
      (p.as_int() < 8 || p.as_int() > 64))
    {
      res.successful = false;
      res.reason = "num_scan_rays must be in [8, 64]";
    } else if (p.get_name() == "max_scan_range" && p.as_double() < 0.5) {
      res.successful = false;
      res.reason = "max_scan_range must be >= 0.5";
    }
  }
  return res;
}

CallbackReturn DetectorNode::on_configure(const rclcpp_lifecycle::State &)
{
  cv::setNumThreads(std::clamp(static_cast<int>(get_parameter("cv_num_threads").as_int()), 1, 8));
  plugin_loader_ = std::make_unique<pluginlib::ClassLoader<IDetector>>(
    "vision_pkg", "vision_pkg::IDetector");
  const std::string plugin_name = resolvePluginName();
  try {
    detector_plugin_ = plugin_loader_->createSharedInstance(plugin_name);
  } catch (const pluginlib::PluginlibException & e) {
    RCLCPP_ERROR(get_logger(), "Failed to load detector plugin %s: %s",
      plugin_name.c_str(), e.what());
    return CallbackReturn::FAILURE;
  }

  DetectorConfig cfg;
  cfg.model_path = get_parameter("model_path").as_string();
  cfg.confidence_threshold = get_parameter("confidence_threshold").as_double();
  cfg.min_contour_area = get_parameter("min_contour_area").as_double();
  cfg.min_box_width = static_cast<int>(get_parameter("min_box_width").as_int());
  cfg.min_box_height = static_cast<int>(get_parameter("min_box_height").as_int());
  cfg.detect_walls = get_parameter("detect_walls").as_bool();
  if (!detector_plugin_->configure(cfg, get_logger())) {
    RCLCPP_WARN(get_logger(), "Plugin %s configure returned false, continuing with fallback",
      plugin_name.c_str());
  }

  scan_builder_.loadDepthModel(get_parameter("depth_model_path").as_string(), get_logger());

  auto sensor_qos = rclcpp::SensorDataQoS();
  const auto image_qos = get_parameter("reliable_image_qos").as_bool() ?
    rclcpp::QoS(rclcpp::KeepLast(5)).reliable() : sensor_qos;
  const std::string topic = get_parameter("image_topic").as_string();
  const std::string info_topic = get_parameter("camera_info_topic").as_string();

  sub_ = create_subscription<sensor_msgs::msg::Image>(
    topic, image_qos, std::bind(&DetectorNode::imageCallback, this, std::placeholders::_1));
  cam_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
    info_topic, sensor_qos, std::bind(&DetectorNode::camInfoCallback, this, std::placeholders::_1));
  imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
    "/imu/data", sensor_qos, [this](const sensor_msgs::msg::Imu & msg) {
      tf2::Quaternion q;
      tf2::fromMsg(msg.orientation, q);
      double r = 0.0, p = 0.0, y = 0.0;
      tf2::Matrix3x3(q).getRPY(r, p, y);
      std::lock_guard<std::mutex> lock(state_mutex_);
      pitch_rad_ = p;
      has_imu_ = true;
    });
  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    "/odom", sensor_qos, [this](const nav_msgs::msg::Odometry & msg) {
      std::lock_guard<std::mutex> lock(state_mutex_);
      drone_z_ = std::max(0.0, msg.pose.pose.position.z);
      has_odom_ = true;
    });
  flow_scan_sub_ = create_subscription<drone_interfaces::msg::MonoScan>(
    "/flow_mono_scan", 10, [this](const drone_interfaces::msg::MonoScan::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(state_mutex_);
      latest_flow_scan_ = msg;
      last_flow_scan_time_ = this->now();
    });
  terrain_sub_ = create_subscription<drone_interfaces::msg::TerrainStatus>(
    "/terrain_agl", 10, [this](const drone_interfaces::msg::TerrainStatus & msg) {
      if (std::isfinite(msg.agl_m) && msg.agl_m > 0.2f) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        agl_m_ = msg.agl_m;
        last_agl_time_ = this->now();
        has_agl_ = true;
      }
    });
  terrain_cue_sub_ = create_subscription<geometry_msgs::msg::Vector3Stamped>(
    "/front_terrain_cue", 10, [this](const geometry_msgs::msg::Vector3Stamped & msg) {
      if (std::isfinite(msg.vector.x) && msg.vector.z >= 0.25) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        ground_pitch_rad_ = std::clamp(msg.vector.x, -0.45, 0.45);
        last_slope_time_ = this->now();
        has_slope_ = true;
      }
    });

  pub_ = create_publisher<drone_interfaces::msg::Detections>("/detections", 10);
  scan_pub_ = create_publisher<drone_interfaces::msg::MonoScan>("/mono_scan", 10);

  RCLCPP_INFO(
    get_logger(),
    "DetectorNode configured (%s plugin + Async Worker + /mono_scan%s)",
    plugin_name.c_str(), scan_builder_.hasDepthModel() ? " + Depth-ONNX" : "");
  return CallbackReturn::SUCCESS;
}

CallbackReturn DetectorNode::on_activate(const rclcpp_lifecycle::State &)
{
  pub_->on_activate();
  scan_pub_->on_activate();
  stopWorker();
  {
    std::lock_guard<std::mutex> lock(worker_mutex_);
    stop_worker_ = false;
    has_pending_frame_ = false;
  }
  worker_thread_ = std::thread(&DetectorNode::workerLoop, this);
  return CallbackReturn::SUCCESS;
}

CallbackReturn DetectorNode::on_deactivate(const rclcpp_lifecycle::State &)
{
  stopWorker();
  pub_->on_deactivate();
  scan_pub_->on_deactivate();
  return CallbackReturn::SUCCESS;
}

CallbackReturn DetectorNode::on_cleanup(const rclcpp_lifecycle::State &)
{
  stopWorker();
  sub_.reset();
  cam_info_sub_.reset();
  imu_sub_.reset();
  odom_sub_.reset();
  flow_scan_sub_.reset();
  terrain_sub_.reset();
  terrain_cue_sub_.reset();
  pub_.reset();
  scan_pub_.reset();
  detector_plugin_.reset();
  plugin_loader_.reset();
  return CallbackReturn::SUCCESS;
}

CallbackReturn DetectorNode::on_shutdown(const rclcpp_lifecycle::State & state)
{
  return on_cleanup(state);
}

void DetectorNode::stopWorker()
{
  {
    std::lock_guard<std::mutex> lock(worker_mutex_);
    stop_worker_ = true;
  }
  worker_cv_.notify_all();
  if (worker_thread_.joinable()) {
    worker_thread_.join();
  }
}

void DetectorNode::camInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
{
  if (msg->k[0] <= 1.0 || msg->k[4] <= 1.0 || msg->width == 0 || msg->height == 0) {
    return;
  }
  sensor_msgs::msg::CameraInfo ci = *msg;
  if (ci.p[0] <= 1.0) {
    ci.p = {ci.k[0], ci.k[1], ci.k[2], 0.0,
            ci.k[3], ci.k[4], ci.k[5], 0.0,
            ci.k[6], ci.k[7], ci.k[8], 0.0};
  }
  std::lock_guard<std::mutex> lock(state_mutex_);
  cam_model_.fromCameraInfo(ci);
}

void DetectorNode::imageCallback(const sensor_msgs::msg::Image::SharedPtr msg)
{
  const double fps = get_parameter("detection_fps").as_double();
  const double min_period = (fps > 0.0) ? (1.0 / fps) : 0.1;
  const auto now = this->now();
  if (last_detection_time_.nanoseconds() > 0 &&
    (now - last_detection_time_).seconds() < min_period)
  {
    return;
  }
  last_detection_time_ = now;

  const auto stamp = (msg->header.stamp.sec == 0 && msg->header.stamp.nanosec == 0) ?
    rclcpp::Time(now).operator builtin_interfaces::msg::Time() :
    msg->header.stamp;
  {
    std::lock_guard<std::mutex> lock(worker_mutex_);
    pending_msg_ = msg;
    pending_stamp_ = stamp;
    has_pending_frame_ = true;
  }
  worker_cv_.notify_one();
}

void DetectorNode::workerLoop()
{
  while (true) {
    sensor_msgs::msg::Image::ConstSharedPtr msg;
    builtin_interfaces::msg::Time stamp;
    {
      std::unique_lock<std::mutex> lock(worker_mutex_);
      worker_cv_.wait(lock, [this]() {return stop_worker_ || has_pending_frame_;});
      if (stop_worker_) {
        break;
      }
      msg = std::move(pending_msg_);
      stamp = pending_stamp_;
      has_pending_frame_ = false;
    }
    if (msg) {
      processFrame(msg, stamp);
    }
  }
}

void DetectorNode::processFrame(
  const sensor_msgs::msg::Image::ConstSharedPtr & msg,
  const builtin_interfaces::msg::Time & stamp)
{
  cv_bridge::CvImageConstPtr cv_ptr;
  try {
    cv_ptr = cv_bridge::toCvShare(msg, "bgr8");
  } catch (const cv_bridge::Exception & e) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "cv_bridge error: %s", e.what());
    return;
  }
  cv::Mat frame = cv_ptr->image;
  if (frame.empty()) {
    return;
  }
  image_geometry::PinholeCameraModel cam_snap;
  double pitch_snap = 0.0;
  double z_snap = 2.0;
  double agl_snap = 2.0;
  double slope_snap = 0.0;
  bool odom_snap = false;
  drone_interfaces::msg::MonoScan::SharedPtr flow_snap;
  rclcpp::Time flow_time(0, 0, RCL_ROS_TIME);
  const auto now_snap = this->now();
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    cam_snap = cam_model_;
    pitch_snap = pitch_rad_;
    z_snap = drone_z_;
    const bool agl_fresh = has_agl_ && (now_snap - last_agl_time_).seconds() < 1.0;
    agl_snap = agl_fresh ? agl_m_ : drone_z_;
    const bool slope_fresh = has_slope_ && (now_snap - last_slope_time_).seconds() < 0.8;
    slope_snap = slope_fresh ? ground_pitch_rad_ : 0.0;
    odom_snap = has_odom_;
    flow_snap = latest_flow_scan_;
    flow_time = last_flow_scan_time_;
  }

  const bool use_cam = cam_snap.initialized() && cam_snap.fx() > 1.0;
  if (use_cam && frame.size() == cam_snap.fullResolution() &&
    !cam_snap.distortionCoeffs().empty() &&
    cv::norm(cam_snap.distortionCoeffs(), cv::NORM_INF) > 1e-6)
  {
    cam_snap.rectifyImage(frame, undist_buf_);
    frame = undist_buf_;
  }

  const double hfov = get_parameter("hfov_rad").as_double();
  const double fy = use_cam ? cam_snap.fy() : (frame.cols / (2.0 * std::tan(hfov * 0.5)));
  const double cy = use_cam ? cam_snap.cy() : (frame.rows * 0.5);
  const int horizon_y = std::clamp(
    static_cast<int>(std::round(cy - fy * std::tan(pitch_snap))),
    40, std::max(41, frame.rows - 40));

  DetectorContext ctx;
  ctx.horizon_y = horizon_y;
  ctx.drone_z = agl_snap;
  ctx.has_odom = odom_snap;
  ctx.now_sec = this->now().seconds();
  ctx.confidence_threshold = get_parameter("confidence_threshold").as_double();
  ctx.min_contour_area = get_parameter("min_contour_area").as_double();
  ctx.min_box_width = static_cast<int>(get_parameter("min_box_width").as_int());
  ctx.min_box_height = static_cast<int>(get_parameter("min_box_height").as_int());
  ctx.detect_walls = get_parameter("detect_walls").as_bool();

  auto detections_msg = std::make_unique<drone_interfaces::msg::Detections>();
  if (detector_plugin_) {
    detector_plugin_->detect(frame, ctx, stamp, *detections_msg);
  }
  int32_t next_id = 1;
  for (auto & det : detections_msg->detections) {
    det.id = next_id++;
  }

  MonoScanConfig scan_cfg;
  scan_cfg.hfov_rad = hfov;
  scan_cfg.num_scan_rays = static_cast<int>(get_parameter("num_scan_rays").as_int());
  scan_cfg.max_scan_range = get_parameter("max_scan_range").as_double();
  scan_cfg.depth_input_size = static_cast<int>(get_parameter("depth_input_size").as_int());

  const bool flow_fresh = flow_snap && (this->now() - flow_time).seconds() < 0.6;
  auto scan_msg = std::make_unique<drone_interfaces::msg::MonoScan>(
    scan_builder_.buildScan(
      frame, *detections_msg, scan_cfg, cam_snap, use_cam,
      pitch_snap, agl_snap, z_snap, slope_snap, odom_snap, horizon_y,
      flow_fresh ? flow_snap.get() : nullptr, stamp));

  if (pub_->is_activated()) {
    pub_->publish(std::move(detections_msg));
  }
  if (scan_pub_->is_activated()) {
    scan_pub_->publish(std::move(scan_msg));
  }
  diag_->tick();
}

}  // namespace vision_pkg

RCLCPP_COMPONENTS_REGISTER_NODE(vision_pkg::DetectorNode)
