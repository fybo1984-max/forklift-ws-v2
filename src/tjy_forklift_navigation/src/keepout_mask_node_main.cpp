#include <exception>
#include <memory>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_navigation/keepout_mask_lifecycle_node.hpp"

int main(int argc, char ** argv)
{
  try {
    const auto share = ament_index_cpp::get_package_share_directory("tjy_forklift_config");
    const auto mission = tjy_forklift_config::parse_mission_configuration_file(
      share + "/config/mission.yaml");
    if (!mission.navigation.keepout.enabled) {
      return 0;
    }
    rclcpp::init(argc, argv);
    auto node = std::make_shared<tjy_forklift_navigation::KeepoutMaskLifecycleNode>(mission);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node->get_node_base_interface());
    executor.spin();
    executor.remove_node(node->get_node_base_interface());
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception & error) {
    if (rclcpp::ok()) {
      RCLCPP_FATAL(rclcpp::get_logger("forklift_keepout_mask"), "%s", error.what());
      rclcpp::shutdown();
    }
    return 1;
  }
}
