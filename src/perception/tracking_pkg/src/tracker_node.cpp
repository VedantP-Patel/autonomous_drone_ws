// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#include <functional>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"

#include "drone_common/lifecycle_helpers.hpp"
#include "drone_interfaces/msg/detections.hpp"
#include "drone_interfaces/msg/tracked_objects.hpp"
#include "tracking_pkg/track_manager.hpp"

namespace tracking_pkg
{

/// Thin composable node delegating Kalman+Hungarian MOT to TrackManager.
class TrackerNode : public rclcpp::Node
{
public:
  explicit TrackerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("tracker_node", rclcpp::NodeOptions(options).use_intra_process_comms(true))
  {
    declare_parameter("max_match_distance", 90.0);
    declare_parameter("max_track_age", 1.5);

    detections_sub_ = create_subscription<drone_interfaces::msg::Detections>(
      "/detections", 10, std::bind(&TrackerNode::detectionsCallback, this, std::placeholders::_1));
    tracked_pub_ = create_publisher<drone_interfaces::msg::TrackedObjects>("/tracked_objects", 10);
    diag_ = std::make_unique<drone_common::FrequencyDiagnostic>(
      this, "tracker", "tracker_hz", 1.0, 30.0);
    RCLCPP_INFO(get_logger(), "TrackerNode started (TrackManager Kalman + Hungarian MOT)");
  }

private:
  void detectionsCallback(const drone_interfaces::msg::Detections::SharedPtr msg)
  {
    rclcpp::Time stamp = this->now();
    if (!msg->detections.empty() &&
      (msg->detections[0].stamp.sec != 0 || msg->detections[0].stamp.nanosec != 0))
    {
      stamp = rclcpp::Time(msg->detections[0].stamp);
    }
    const auto out_msg = manager_.update(
      *msg,
      stamp.seconds(),
      get_parameter("max_match_distance").as_double(),
      get_parameter("max_track_age").as_double());
    tracked_pub_->publish(out_msg);
    diag_->tick();
  }

  TrackManager manager_;
  std::unique_ptr<drone_common::FrequencyDiagnostic> diag_;
  rclcpp::Subscription<drone_interfaces::msg::Detections>::SharedPtr detections_sub_;
  rclcpp::Publisher<drone_interfaces::msg::TrackedObjects>::SharedPtr tracked_pub_;
};

}  // namespace tracking_pkg

RCLCPP_COMPONENTS_REGISTER_NODE(tracking_pkg::TrackerNode)
