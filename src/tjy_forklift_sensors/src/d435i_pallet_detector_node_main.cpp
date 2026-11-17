#include <exception>
#include <memory>
#include <stdexcept>
#include <utility>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <lifecycle_msgs/msg/state.hpp>

#include "tjy_forklift_sensors/d435i_pallet_detector_lifecycle_node.hpp"
#include "tjy_forklift_sensors/installed_sensor_configuration.hpp"

int main(int argc, char ** argv)
{
  try {
    auto config = tjy_forklift_sensors::load_installed_sensor_configuration();
    rclcpp::init(argc, argv);
    auto node = std::make_shared<
      tjy_forklift_sensors::D435iPalletDetectorLifecycleNode>(
      std::move(config.sensors));
    // Configure and activate this producer in order, before executor startup.
    // Production selects the flag; standalone inspection defaults to inert.
    if (node->declare_parameter<bool>("activate_perception", false)) {
      if (node->configure().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE ||
        node->activate().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE)
      {
        throw std::runtime_error("D435i pallet detector activation failed");
      }
    }
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node->get_node_base_interface());
    executor.spin();
    executor.remove_node(node->get_node_base_interface());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(
      rclcpp::get_logger("forklift_d435i_pallet_detector"),
      "D435i pallet detector failed: %s", error.what());
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
    return 1;
  }
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return 0;
}
