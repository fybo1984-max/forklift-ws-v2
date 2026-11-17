#ifndef TJY_FORKLIFT_SENSORS__D435I_PALLET_DETECTOR_LIFECYCLE_NODE_HPP_
#define TJY_FORKLIFT_SENSORS__D435I_PALLET_DETECTOR_LIFECYCLE_NODE_HPP_

#include <cstdint>
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/header.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "tjy_forklift_interfaces/msg/pallet_face_observation.hpp"
#include "tjy_forklift_sensors/sensor_config.hpp"

namespace tjy_forklift_sensors
{

class D435iPalletDetectorLifecycleNode final : public rclcpp_lifecycle::LifecycleNode
{
public:
  explicit D435iPalletDetectorLifecycleNode(
    SensorConfiguration sensors,
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

protected:
  CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;

private:
  void on_cloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud);
  void publish_invalid(
    const std_msgs::msg::Header & source_header, const char * detail);
  bool advance_revision() noexcept;
  void clear_runtime() noexcept;

  SensorConfiguration sensors_;
  rclcpp_lifecycle::LifecyclePublisher<
    tjy_forklift_interfaces::msg::PalletFaceObservation>::SharedPtr publisher_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  std::uint64_t observation_revision_{};
  std::int64_t last_source_stamp_ns_{};
  bool admitted_{};
};

}  // namespace tjy_forklift_sensors

#endif  // TJY_FORKLIFT_SENSORS__D435I_PALLET_DETECTOR_LIFECYCLE_NODE_HPP_
