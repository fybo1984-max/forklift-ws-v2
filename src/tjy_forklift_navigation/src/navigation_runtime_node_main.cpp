#include <exception>
#include <memory>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_navigation/navigation_runtime_lifecycle_node.hpp"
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
    static_cast<void>(tjy_forklift_sensors::parse_sensor_configuration_file(
        config_share + "/config/sensors.yaml"));

    // Construction is read-only and unconfigured. The node only observes
    // graph identities, official lifecycle state and typed odometry evidence.
    auto node = std::make_shared<
      tjy_forklift_navigation::NavigationRuntimeLifecycleNode>(
      runtime.vehicle, runtime.mission);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node->get_node_base_interface());
    executor.spin();
    executor.remove_node(node->get_node_base_interface());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(
      rclcpp::get_logger("forklift_navigation_runtime"),
      "navigation runtime startup rejected: %s", error.what());
    rclcpp::shutdown();
    return 1;
  } catch (...) {
    RCLCPP_FATAL(
      rclcpp::get_logger("forklift_navigation_runtime"),
      "navigation runtime startup rejected: unknown error");
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
