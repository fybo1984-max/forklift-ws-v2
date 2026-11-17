#include <algorithm>
#include <chrono>
#include <exception>
#include <memory>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_localization/localization_runtime_lifecycle_node.hpp"
#include "tjy_forklift_sensors/sensor_config.hpp"

namespace
{

std::chrono::nanoseconds seconds(double value)
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(value));
}

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    const auto config_share =
      ament_index_cpp::get_package_share_directory("tjy_forklift_config");
    const auto runtime = tjy_forklift_config::load_runtime_configuration(
      config_share + "/config/vehicle.yaml",
      config_share + "/config/mission.yaml");
    const auto sensors = tjy_forklift_sensors::parse_sensor_configuration_file(
      config_share + "/config/sensors.yaml");

    const tjy_forklift_localization::LocalizationFieldGateInputs field_gates{
      runtime.mission.localization.field_acceptance_accepted,
      runtime.mission.bringup_runtime.authoritative_topology_accepted,
      sensors.c32.driver_runtime.enabled,
      sensors.c32.pointcloud_to_scan.enabled,
      sensors.h30_imu.serial_runtime.enabled,
      runtime.vehicle.can.owner_runtime.enabled};
    const auto evidence_lease = std::min(
      seconds(runtime.mission.localization.tracked_pose_timeout_s),
      seconds(runtime.mission.bringup_runtime.evidence_timeout_s));
    tjy_forklift_localization::LocalizationReadinessNodeConfig readiness;
    readiness.topic = runtime.mission.bringup_runtime.readiness_topic;
    readiness.heartbeat_period = evidence_lease / 2;
    readiness.gate_level =
      tjy_forklift_localization::derive_localization_gate_level(field_gates);

    auto node = std::make_shared<
      tjy_forklift_localization::LocalizationRuntimeLifecycleNode>(
      std::move(readiness));
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node->get_node_base_interface());
    executor.spin();
    executor.remove_node(node->get_node_base_interface());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(
      rclcpp::get_logger("forklift_localization_runtime"),
      "localization runtime startup rejected: %s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
