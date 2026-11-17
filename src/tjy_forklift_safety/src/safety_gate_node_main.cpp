#include <exception>
#include <memory>
#include <string>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_safety/safety_gate_lifecycle_node.hpp"
#include "tjy_forklift_sensors/sensor_config.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    // 几何、话题、租约和现场门禁只从安装后的三份权威YAML读取。
    // 本进程不打开OLEI UDP或CAN，只在生命周期显式配置后消费ROS数据。
    const auto config_share =
      ament_index_cpp::get_package_share_directory("tjy_forklift_config");
    const auto runtime = tjy_forklift_config::load_runtime_configuration(
      config_share + "/config/vehicle.yaml",
      config_share + "/config/mission.yaml");
    const auto sensors = tjy_forklift_sensors::parse_sensor_configuration_file(
      config_share + "/config/sensors.yaml");

    auto node = std::make_shared<tjy_forklift_safety::SafetyGateLifecycleNode>(
      runtime.vehicle, sensors, runtime.mission,
      tjy_forklift_safety::make_safety_readiness_node_config(
        runtime.vehicle, sensors, runtime.mission));
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node->get_node_base_interface());
    executor.spin();
    executor.remove_node(node->get_node_base_interface());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(
      rclcpp::get_logger("forklift_near_field_safety"),
      "near-field safety startup rejected: %s", error.what());
    rclcpp::shutdown();
    return 1;
  } catch (...) {
    RCLCPP_FATAL(
      rclcpp::get_logger("forklift_near_field_safety"),
      "near-field safety startup rejected: unknown error");
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
