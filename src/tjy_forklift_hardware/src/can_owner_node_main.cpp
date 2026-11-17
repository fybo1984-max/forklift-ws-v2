#include "tjy_forklift_hardware/can_owner_lifecycle_node.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>

#include <exception>
#include <iostream>
#include <memory>
#include <string>

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_hardware/can_owner_runtime_factory.hpp"
#include "tjy_forklift_hardware/hardware_runtime_config.hpp"

int main(int argc, char ** argv)
{
  try {
    const auto vehicle_path =
      ament_index_cpp::get_package_share_directory("tjy_forklift_config") +
      "/config/vehicle.yaml";
    const auto vehicle =
      tjy_forklift_config::parse_vehicle_configuration_file(vehicle_path);
    if (!vehicle.can.owner_runtime.enabled ||
      !vehicle.can.owner_runtime.field_acceptance_accepted)
    {
      // 两个门禁必须同时成立；单独启动本程序也不能绕过现场验收。
      std::cerr <<
        "CAN owner未同时通过运行与现场门禁；未创建ROS图或打开CAN资源\n";
      return 0;
    }

    const auto hardware =
      tjy_forklift_hardware::make_hardware_runtime_config(vehicle);
    rclcpp::init(argc, argv);
    auto node = std::make_shared<tjy_forklift_hardware::CanOwnerLifecycleNode>(
      hardware, tjy_forklift_hardware::try_open_linux_can_owner_runtime);
    // Deliberately remain unconfigured. Only an attended lifecycle transition
    // may invoke the production opener after the written field gate is met.
    rclcpp::spin(node->get_node_base_interface());
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception & error) {
    std::cerr << "CAN owner startup rejected: " << error.what() << '\n';
    return 2;
  }
}
