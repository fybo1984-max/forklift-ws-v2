#include <chrono>
#include <exception>
#include <functional>
#include <memory>
#include <optional>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tjy_forklift_interfaces/msg/mission_load_state.hpp>

#include "tjy_forklift_sensors/c32_self_filter.hpp"
#include "tjy_forklift_sensors/installed_sensor_configuration.hpp"

namespace tjy_forklift_sensors
{

class C32SelfFilterNode final : public rclcpp::Node
{
public:
  explicit C32SelfFilterNode(const InstalledSensorConfiguration & config)
  : Node("forklift_c32_self_filter")
  {
    const auto & sensors = config.sensors;
    filter_config_ = make_c32_self_filter_config(sensors, config.runtime.vehicle);
    ground_config_ = sensors.c32.scan_ground_filter;
    load_inbox_.emplace(
      filter_config_.base_frame_id, filter_config_.load_state_timeout);

    // Large C32 PointCloud2 samples must not queue stale obstacle evidence.
    // Reliable KeepLast(1) retains the reviewed legacy DDS behavior without
    // opening or configuring the sensor UDP interface in this process.
    const auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable();
    publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      sensors.c32.filtered_pointcloud_topic, qos);
    if (ground_config_.enabled) {
      scan_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(
        ground_config_.output_topic, qos);
    }
    subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      sensors.c32.raw_pointcloud_topic, qos,
      std::bind(&C32SelfFilterNode::on_cloud, this, std::placeholders::_1));
    load_subscription_ = create_subscription<
      tjy_forklift_interfaces::msg::MissionLoadState>(
      filter_config_.mission_load_state_topic,
      rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile(),
      std::bind(&C32SelfFilterNode::on_load_state, this, std::placeholders::_1));
    RCLCPP_INFO(
      get_logger(), "configured C32 vehicle self-filter %s -> %s in frame %s",
      sensors.c32.raw_pointcloud_topic.c_str(),
      sensors.c32.filtered_pointcloud_topic.c_str(),
      filter_config_.source_frame_id.c_str());
  }

private:
  void on_load_state(
    const tjy_forklift_interfaces::msg::MissionLoadState::ConstSharedPtr message)
  {
    if (!load_inbox_->observe(*message, C32MissionLoadInbox::Clock::now())) {
      if (invalid_load_reported_) {
        return;
      }
      RCLCPP_ERROR(
        get_logger(),
        "载荷状态无效，C32仅过滤空车确定外形（frame='%s', epoch=%llu, revision=%llu, state=%u）",
        message->header.frame_id.c_str(),
        static_cast<unsigned long long>(message->task_epoch),
        static_cast<unsigned long long>(message->mission_revision),
        static_cast<unsigned>(message->load_state));
      invalid_load_reported_ = true;
    } else {
      invalid_load_reported_ = false;
    }
  }

  void on_cloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr input)
  {
    const auto decision = load_inbox_->evaluate(C32MissionLoadInbox::Clock::now());
    if (!last_load_profile_.has_value() || *last_load_profile_ != decision.profile) {
      if (decision.authoritative()) {
        RCLCPP_INFO(
          get_logger(), "C32自回波过滤采用%s外形",
          decision.profile == C32LoadProfile::kAuthoritativeLoaded ? "标准载货" : "空车");
      } else {
        RCLCPP_WARN(
          get_logger(),
          "载荷状态缺失或过期，C32保守地只过滤空车确定外形；载荷回波可能触发停障");
      }
      last_load_profile_ = decision.profile;
    }
    auto result = filter_c32_vehicle_returns(*input, filter_config_, decision.profile);
    if (!result.publishable()) {
      // Publishing the unfiltered input on this safety-relevant output would
      // falsely claim that the self-filter contract had succeeded.
      RCLCPP_ERROR(
        get_logger(), "discarding C32 cloud: %s (frame='%s')",
        c32_self_filter_status_name(result.status), input->header.frame_id.c_str());
      return;
    }
    if (scan_publisher_) {
      auto scan = filter_c32_scan_ground_returns(result.cloud, filter_config_, ground_config_);
      if (!scan.publishable()) {
        RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 5000, "discarding scan ground-filter cloud: %s",
          c32_self_filter_status_name(scan.status));
      } else {
        if (!scan.ground_plane) {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 5000,
            "C32 ground plane lacks support; preserving all scan obstacle returns");
        }
        scan_publisher_->publish(std::move(scan.cloud));
      }
    }
    publisher_->publish(std::move(result.cloud));
  }

  C32SelfFilterConfig filter_config_;
  ScanGroundFilterConfig ground_config_;
  std::optional<C32MissionLoadInbox> load_inbox_;
  std::optional<C32LoadProfile> last_load_profile_;
  bool invalid_load_reported_{false};
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr scan_publisher_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
  rclcpp::Subscription<tjy_forklift_interfaces::msg::MissionLoadState>::SharedPtr
  load_subscription_;
};

}  // namespace tjy_forklift_sensors

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    const auto config = tjy_forklift_sensors::load_installed_sensor_configuration();
    rclcpp::spin(std::make_shared<tjy_forklift_sensors::C32SelfFilterNode>(config));
  } catch (const std::exception & error) {
    RCLCPP_FATAL(
      rclcpp::get_logger("forklift_c32_self_filter"),
      "C32 self-filter configuration rejected: %s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
