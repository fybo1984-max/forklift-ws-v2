#include <exception>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/static_transform_broadcaster.h>

#include "tjy_forklift_sensors/installed_sensor_configuration.hpp"
#include "tjy_forklift_sensors/static_transform_adapter.hpp"

namespace tjy_forklift_sensors
{

class StaticTfPublisher final : public rclcpp::Node
{
public:
  explicit StaticTfPublisher(const InstalledSensorConfiguration & config)
  : Node("forklift_static_tf_publisher"), broadcaster_(this)
  {
    const builtin_interfaces::msg::Time stamp = now();
    const auto transforms = make_static_transforms(
      config.runtime.vehicle.base_frame, config.sensors.static_transforms, stamp);
    broadcaster_.sendTransform(transforms);
    RCLCPP_INFO(
      get_logger(), "published %zu reviewed base-frame static transforms",
      transforms.size());
  }

private:
  tf2_ros::StaticTransformBroadcaster broadcaster_;
};

}  // namespace tjy_forklift_sensors

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    const auto config = tjy_forklift_sensors::load_installed_sensor_configuration();
    rclcpp::spin(std::make_shared<tjy_forklift_sensors::StaticTfPublisher>(config));
  } catch (const std::exception & error) {
    RCLCPP_FATAL(
      rclcpp::get_logger("forklift_static_tf_publisher"),
      "static TF configuration rejected: %s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
