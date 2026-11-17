#include <exception>
#include <memory>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_navigation/twist_intent_lifecycle_node.hpp"
#include "tjy_forklift_sensors/sensor_config.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    const auto config_share =
      ament_index_cpp::get_package_share_directory("tjy_forklift_config");
    const auto runtime = tjy_forklift_config::load_runtime_configuration(
      config_share + "/config/vehicle.yaml",
      config_share + "/config/mission.yaml");
    // Parse the third authoritative runtime file before creating the node.
    // This executable does not consume sensor data directly, but accepting an
    // incomplete deployment config would let one process run against a
    // different configuration set than the rest of the vehicle graph.
    const auto sensors = tjy_forklift_sensors::parse_sensor_configuration_file(
      config_share + "/config/sensors.yaml");

    // Construction leaves the lifecycle node unconfigured. Therefore merely
    // starting this process creates no subscriptions, timers, VehicleIntent
    // publisher, CAN transport or vehicle output. A later gated lifecycle
    // coordinator must explicitly configure and activate it.
    auto node = std::make_shared<
      tjy_forklift_navigation::TwistIntentLifecycleNode>(
      runtime.vehicle, runtime.mission, sensors);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node->get_node_base_interface());
    executor.spin();
    executor.remove_node(node->get_node_base_interface());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(
      rclcpp::get_logger("forklift_navigation_intent"),
      "navigation-intent startup rejected: %s", error.what());
    rclcpp::shutdown();
    return 1;
  } catch (...) {
    RCLCPP_FATAL(
      rclcpp::get_logger("forklift_navigation_intent"),
      "navigation-intent startup rejected: unknown error");
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
