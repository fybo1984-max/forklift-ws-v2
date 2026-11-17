#include <exception>
#include <memory>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_navigation/control_odometry_lifecycle_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    // The executable starts unconfigured. It cannot publish control Odometry
    // until a lifecycle coordinator activates it, and it never publishes TF,
    // vehicle intent, or CAN. All units, frames and freshness limits come from
    // the installed authoritative vehicle.yaml and mission.yaml.
    const auto config_share =
      ament_index_cpp::get_package_share_directory("tjy_forklift_config");
    const auto runtime = tjy_forklift_config::load_runtime_configuration(
      config_share + "/config/vehicle.yaml",
      config_share + "/config/mission.yaml");

    auto node = std::make_shared<
      tjy_forklift_navigation::ControlOdometryLifecycleNode>(
      runtime.vehicle, runtime.mission);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node->get_node_base_interface());
    executor.spin();
    executor.remove_node(node->get_node_base_interface());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(
      rclcpp::get_logger("forklift_navigation_control_odometry"),
      "control-odometry startup rejected: %s", error.what());
    rclcpp::shutdown();
    return 1;
  } catch (...) {
    RCLCPP_FATAL(
      rclcpp::get_logger("forklift_navigation_control_odometry"),
      "control-odometry startup rejected: unknown error");
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
