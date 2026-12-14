#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <unordered_map>

#include "rclcpp/rclcpp.hpp"
#include "image_geometry/pinhole_camera_model.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "tf2/LinearMath/Matrix3x3.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "drone_interfaces/msg/tracked_objects.hpp"

struct HeightHistory {
  double height;
  rclcpp::Time stamp;
};

class DistanceFusionNode : public rclcpp::Node {
public:
  DistanceFusionNode() : Node("distance_fusion_node") {
    this->declare_parameter("distance_k", 500.0);
    this->declare_parameter("pillar_k", 1040.0);
    this->declare_parameter("wall_k", 700.0);
    this->declare_parameter("min_distance", 0.35);
    this->declare_parameter("velocity_scale", 0.004);
    this->declare_parameter("image_width", 640.0);
    this->declare_parameter("image_height", 480.0);
    this->declare_parameter("hfov_rad", 1.047);

    auto sensor_qos = rclcpp::SensorDataQoS();

    tracked_sub_ = this->create_subscription<drone_interfaces::msg::TrackedObjects>(
      "/tracked_objects", 10,
      std::bind(&DistanceFusionNode::tracked_callback, this, std::placeholders::_1));

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", sensor_qos, [this](const nav_msgs::msg::Odometry & msg) {
        drone_z_ = std::max(0.0, msg.pose.pose.position.z);
        has_odom_ = true;
      });

    imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
      "/imu/data", sensor_qos, [this](const sensor_msgs::msg::Imu & msg) {
        tf2::Quaternion q;
        tf2::fromMsg(msg.orientation, q);
        double roll = 0.0, pitch = 0.0, yaw = 0.0;
        tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
        pitch_rad_ = pitch;
        has_imu_ = true;
      });

    cam_info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
      "/camera/front/camera_info", sensor_qos,
      [this](const sensor_msgs::msg::CameraInfo & msg) {
        if (msg.k[4] > 1.0) {
          sensor_msgs::msg::CameraInfo ci = msg;
          if (ci.p[0] <= 1.0) {
            ci.p = {ci.k[0], ci.k[1], ci.k[2], 0.0,
                    ci.k[3], ci.k[4], ci.k[5], 0.0,
                    ci.k[6], ci.k[7], ci.k[8], 0.0};
          }
          cam_model_.fromCameraInfo(ci);
        }
      });

    enriched_pub_ = this->create_publisher<drone_interfaces::msg::TrackedObjects>(
      "/tracked_objects_enriched", 10);

    RCLCPP_INFO(this->get_logger(), "DistanceFusionNode started (ground-plane IPM + pinhole fusion)");
  }

private:
  void tracked_callback(const drone_interfaces::msg::TrackedObjects::SharedPtr msg) {
    const double distance_k = this->get_parameter("distance_k").as_double();
    const double pillar_k = this->get_parameter("pillar_k").as_double();
    const double wall_k = this->get_parameter("wall_k").as_double();
    const double min_distance = this->get_parameter("min_distance").as_double();
    const double velocity_scale = this->get_parameter("velocity_scale").as_double();
    const double img_w = this->get_parameter("image_width").as_double();
    const double img_h = this->get_parameter("image_height").as_double();
    const double hfov = this->get_parameter("hfov_rad").as_double();
    const bool has_cam = cam_model_.initialized() && cam_model_.fy() > 1.0;
    const double fy = has_cam ? cam_model_.fy() : (img_w / (2.0 * std::tan(hfov * 0.5)));
    const double cx = has_cam ? cam_model_.cx() : (img_w * 0.5);
    const double cy = has_cam ? cam_model_.cy() : (img_h * 0.5);
    const double horizon_y = cy - fy * std::tan(has_imu_ ? pitch_rad_ : 0.0);
    const auto ray_slope = [&](double y_px) {
      if (has_cam) {
        const cv::Point3d ray = cam_model_.projectPixelTo3dRay(cv::Point2d(cx, y_px));
        return std::atan2(ray.y, ray.z);
      }
      return std::atan((y_px - cy) / fy);
    };
    const auto now = this->now();

    auto out_msg = *msg;

    for (auto & obj : out_msg.objects) {
      double distance = 999.0;
      if (obj.height > 0) {
        if (obj.label == "wall") {
          const double y_bot = static_cast<double>(obj.y + obj.height);
          if (y_bot >= img_h - 14) {
            // Floor contact lies BELOW camera VFOV: bottom-edge IPM is an upper bound (never assume 0.85m for tall 10m walls)
            const double depress_bot = (has_imu_ ? pitch_rad_ : 0.0) + ray_slope(y_bot);
            const double fov_bound = (has_odom_ && drone_z_ > 0.45 && depress_bot > 0.055)
              ? std::clamp(drone_z_ / std::tan(depress_bot), min_distance, 25.0)
              : 25.0;
            const double wall_close = wall_k / static_cast<double>(std::max(1, obj.height));
            distance = std::min(fov_bound, std::clamp(wall_close * 1.4, 1.35, 3.2));
          } else if (has_odom_ && drone_z_ > 0.45) {
            // Pure floor-contact IPM independent of wall height (works for 2m indoor or 10m towers)
            if (y_bot <= horizon_y + 24.0) {
              distance = 25.0;  // Horizon-grazing distant background wall (>12m)
            } else {
              const double depress = (has_imu_ ? pitch_rad_ : 0.0) + ray_slope(y_bot);
              distance = (depress > 0.055)
                ? std::clamp(drone_z_ / std::tan(depress), min_distance, 25.0)
                : 25.0;
            }
          } else {
            distance = std::max(min_distance, wall_k / static_cast<double>(obj.height));
          }
        } else {
          const double k = (obj.label == "pillar") ? pillar_k : distance_k;
          distance = std::max(min_distance, k / static_cast<double>(obj.height));
        }
      }

      double expansion_threat = 0.0;
      auto it = prev_heights_.find(obj.track_id);
      if (it != prev_heights_.end() && obj.height > 0 && it->second.height > 0.0) {
        const double dt = (now - it->second.stamp).seconds();
        if (dt > 0.02 && dt < 1.5) {
          const double dh_rel = ((obj.height - it->second.height) / it->second.height) / dt;
          if (dh_rel > 0.0) {
            expansion_threat = std::clamp(dh_rel * 1.2, 0.0, 0.85);
          }
        }
      }
      prev_heights_[obj.track_id] = {static_cast<double>(obj.height), now};

      double threat = 0.0;
      if (distance < 12.0) {
        const double speed = std::hypot(obj.velocity_x, obj.velocity_y);
        const double speed_threat = (speed * velocity_scale) * (1.0 / std::max(0.4, distance));
        const double proximity_threat = (distance < 2.5) ? (1.0 - distance / 2.5) * 0.85 : 0.0;
        threat = std::clamp(std::max({speed_threat, expansion_threat, proximity_threat}), 0.0, 1.0);
      }

      obj.estimated_distance = static_cast<float>(distance);
      obj.threat_score = static_cast<float>(threat);

      if (threat >= 0.5) {
        RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 1000,
          "%s #%d | Distance: %.1fm | Vel: (%.1f, %.1f) | Threat: %.2f",
          obj.label.c_str(), obj.track_id, distance, obj.velocity_x, obj.velocity_y, threat);
      }
    }

    for (auto it = prev_heights_.begin(); it != prev_heights_.end();) {
      if ((now - it->second.stamp).seconds() > 2.0) {
        it = prev_heights_.erase(it);
      } else {
        ++it;
      }
    }

    enriched_pub_->publish(out_msg);
  }

  rclcpp::Subscription<drone_interfaces::msg::TrackedObjects>::SharedPtr tracked_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr cam_info_sub_;
  rclcpp::Publisher<drone_interfaces::msg::TrackedObjects>::SharedPtr enriched_pub_;
  std::unordered_map<int32_t, HeightHistory> prev_heights_;

  image_geometry::PinholeCameraModel cam_model_;
  double drone_z_ = 2.0;
  double pitch_rad_ = 0.0;
  bool has_odom_ = false;
  bool has_imu_ = false;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DistanceFusionNode>());
  rclcpp::shutdown();
  return 0;
}
