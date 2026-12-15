// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#include <algorithm>
#include <chrono>
#include <deque>
#include <functional>
#include <memory>

#include "angles/angles.h"
#include "opencv2/core/utility.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include "drone_common/lifecycle_helpers.hpp"
#include "drone_interfaces/msg/height_map_grid.hpp"
#include "drone_interfaces/msg/mono_scan.hpp"
#include "drone_interfaces/msg/terrain_status.hpp"
#include "drone_interfaces/msg/world_objects.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "world_model_pkg/log_odds_grid.hpp"

using namespace std::chrono_literals;

namespace world_model_pkg
{

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

struct PoseSample
{
  rclcpp::Time stamp;
  double x;
  double y;
  double yaw;
};

/// Thin composable LifecycleNode managing LogOddsGrid raycast integration and ESDF publication.
class OccupancyManager : public rclcpp_lifecycle::LifecycleNode
{
public:
  explicit OccupancyManager(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : rclcpp_lifecycle::LifecycleNode(
      "occupancy_manager",
      rclcpp::NodeOptions(options).use_intra_process_comms(true))
  {
    declare_parameter("grid_size", 120);
    declare_parameter("resolution", 0.25);
    declare_parameter("world_fixed", true);
    declare_parameter("robot_radius", 0.80);
    declare_parameter("inflation_radius", 2.40);
    declare_parameter("high_threat_threshold", 0.5);
    declare_parameter("log_odds_hit", 0.42);
    declare_parameter("log_odds_miss", 0.45);
    declare_parameter("log_odds_thresh", 0.80);
    declare_parameter("log_odds_min", -2.0);
    declare_parameter("log_odds_max", 3.0);
    declare_parameter("pose_topic", "/odom");
    declare_parameter("cv_num_threads", 1);

    cv::setNumThreads(std::clamp(static_cast<int>(get_parameter("cv_num_threads").as_int()), 1, 8));

    diag_ = std::make_unique<drone_common::FrequencyDiagnostic>(
      this, "occupancy_grid", "grid_pub_hz", 2.0, 30.0);
    auto_start_timer_ = drone_common::setupAutoStartLifecycle(this, true);
  }

protected:
  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
    grid_.ensureSize(static_cast<int>(get_parameter("grid_size").as_int()));
    scan_sub_ = create_subscription<drone_interfaces::msg::MonoScan>(
      "/mono_scan", 10, std::bind(&OccupancyManager::scanCallback, this, std::placeholders::_1));
    world_sub_ = create_subscription<drone_interfaces::msg::WorldObjects>(
      "/world_model", 10,
      [this](const drone_interfaces::msg::WorldObjects::SharedPtr msg) {
        latest_world_ = msg;
        publishGrid();
      });
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      get_parameter("pose_topic").as_string(), 10,
      [this](const nav_msgs::msg::Odometry & msg) {
        drone_x_ = msg.pose.pose.position.x;
        drone_y_ = msg.pose.pose.position.y;
        drone_z_ = msg.pose.pose.position.z;
        drone_yaw_ = tf2::getYaw(msg.pose.pose.orientation);
        has_odom_ = true;
        const rclcpp::Time ts = (msg.header.stamp.sec == 0 && msg.header.stamp.nanosec == 0) ?
          this->now() : rclcpp::Time(msg.header.stamp);
        pose_history_.push_back({ts, drone_x_, drone_y_, drone_yaw_});
        while (pose_history_.size() > 60) {
          pose_history_.pop_front();
        }
      });
    terrain_sub_ = create_subscription<drone_interfaces::msg::TerrainStatus>(
      "/terrain_agl", 10,
      [this](const drone_interfaces::msg::TerrainStatus & msg) {
        if (has_odom_) {
          grid_.integrateDownwardTerrain(
            msg, readConfig(), drone_x_, drone_y_, drone_yaw_, drone_z_, has_odom_);
        }
      });

    grid_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("/occupancy_grid", 10);
    marker_pub_ = create_publisher<visualization_msgs::msg::Marker>("/occupancy_markers", 10);
    height_pub_ = create_publisher<drone_interfaces::msg::HeightMapGrid>("/height_map", 10);
    RCLCPP_INFO(get_logger(), "OccupancyManager configured (2.5D LogOddsGrid + ESDF + /height_map)");
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
  {
    grid_pub_->on_activate();
    marker_pub_->on_activate();
    height_pub_->on_activate();
    timer_ = create_timer(200ms, std::bind(&OccupancyManager::publishGrid, this));
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override
  {
    if (timer_) {
      timer_->cancel();
      timer_.reset();
    }
    grid_pub_->on_deactivate();
    marker_pub_->on_deactivate();
    height_pub_->on_deactivate();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override
  {
    if (timer_) {
      timer_->cancel();
      timer_.reset();
    }
    scan_sub_.reset();
    world_sub_.reset();
    odom_sub_.reset();
    terrain_sub_.reset();
    grid_pub_.reset();
    marker_pub_.reset();
    height_pub_.reset();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & s) override {return on_cleanup(s);}

private:
  GridConfig readConfig() const
  {
    GridConfig cfg;
    cfg.grid_size = static_cast<int>(get_parameter("grid_size").as_int());
    cfg.resolution = get_parameter("resolution").as_double();
    cfg.world_fixed = get_parameter("world_fixed").as_bool();
    cfg.robot_radius = get_parameter("robot_radius").as_double();
    cfg.inflation_radius = get_parameter("inflation_radius").as_double();
    cfg.log_odds_hit = static_cast<float>(get_parameter("log_odds_hit").as_double());
    cfg.log_odds_miss = static_cast<float>(get_parameter("log_odds_miss").as_double());
    cfg.log_odds_thresh = static_cast<float>(get_parameter("log_odds_thresh").as_double());
    cfg.log_odds_min = static_cast<float>(get_parameter("log_odds_min").as_double());
    cfg.log_odds_max = static_cast<float>(get_parameter("log_odds_max").as_double());
    return cfg;
  }

  void lookupPose(const rclcpp::Time & stamp, double & px, double & py, double & pyaw) const
  {
    px = drone_x_;
    py = drone_y_;
    pyaw = drone_yaw_;
    if (pose_history_.empty() || stamp.nanoseconds() == 0) {
      return;
    }
    if (stamp <= pose_history_.front().stamp) {
      if ((pose_history_.front().stamp - stamp).seconds() < 1.0) {
        px = pose_history_.front().x;
        py = pose_history_.front().y;
        pyaw = pose_history_.front().yaw;
      }
      return;
    }
    if (stamp >= pose_history_.back().stamp) {
      return;
    }
    for (size_t i = 1; i < pose_history_.size(); ++i) {
      if (pose_history_[i].stamp >= stamp) {
        const auto & p0 = pose_history_[i - 1];
        const auto & p1 = pose_history_[i];
        const double span = (p1.stamp - p0.stamp).seconds();
        const double alpha = (span > 1e-6) ?
          std::clamp((stamp - p0.stamp).seconds() / span, 0.0, 1.0) : 1.0;
        px = p0.x + alpha * (p1.x - p0.x);
        py = p0.y + alpha * (p1.y - p0.y);
        pyaw = p0.yaw + alpha * angles::shortest_angular_distance(p0.yaw, p1.yaw);
        return;
      }
    }
  }

  void scanCallback(const drone_interfaces::msg::MonoScan::SharedPtr msg)
  {
    if (!has_odom_) {
      return;
    }
    double px = 0.0, py = 0.0, pyaw = 0.0;
    lookupPose(rclcpp::Time(msg->header.stamp), px, py, pyaw);
    grid_.integrateScan(*msg, readConfig(), px, py, pyaw, drone_x_, drone_y_, has_odom_);
    publishGrid();
  }

  void publishGrid()
  {
    if ((!latest_world_ && !grid_.hasScan() && !grid_.hasTerrain()) || !grid_pub_->is_activated()) {
      return;
    }
    auto occ = std::make_unique<nav_msgs::msg::OccupancyGrid>();
    auto mk = std::make_unique<visualization_msgs::msg::Marker>();
    auto hm = std::make_unique<drone_interfaces::msg::HeightMapGrid>();
    const bool need_markers =
      marker_pub_->is_activated() && marker_pub_->get_subscription_count() > 0;
    grid_.buildGridAndMarkers(
      readConfig(), drone_x_, drone_y_, has_odom_, latest_world_.get(),
      this->now(), *occ, *mk, hm.get(), need_markers);
    grid_pub_->publish(std::move(occ));
    if (need_markers) {
      marker_pub_->publish(std::move(mk));
    }
    if (height_pub_->is_activated()) {
      height_pub_->publish(std::move(hm));
    }
    diag_->tick();
  }

  LogOddsGrid grid_{120};
  std::unique_ptr<drone_common::FrequencyDiagnostic> diag_;
  rclcpp::TimerBase::SharedPtr auto_start_timer_;
  rclcpp::Subscription<drone_interfaces::msg::MonoScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<drone_interfaces::msg::WorldObjects>::SharedPtr world_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<drone_interfaces::msg::TerrainStatus>::SharedPtr terrain_sub_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_pub_;
  rclcpp_lifecycle::LifecyclePublisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;
  rclcpp_lifecycle::LifecyclePublisher<drone_interfaces::msg::HeightMapGrid>::SharedPtr height_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  drone_interfaces::msg::WorldObjects::SharedPtr latest_world_;
  std::deque<PoseSample> pose_history_;
  double drone_x_ = 0.0;
  double drone_y_ = 0.0;
  double drone_z_ = 0.0;
  double drone_yaw_ = 0.0;
  bool has_odom_ = false;
};

}  // namespace world_model_pkg

RCLCPP_COMPONENTS_REGISTER_NODE(world_model_pkg::OccupancyManager)
