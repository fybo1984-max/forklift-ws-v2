#include "tjy_forklift_sensors/h30_serial_lifecycle_node.hpp"

#include <rclcpp/rclcpp.hpp>

#include <exception>
#include <iostream>
#include <memory>
#include <utility>

#include "tjy_forklift_sensors/installed_sensor_configuration.hpp"

int main(int argc, char ** argv)
{
  try {
    auto config = tjy_forklift_sensors::load_installed_sensor_configuration();
    if (!config.sensors.h30_imu.serial_runtime.enabled) {
      // This occurs before rclcpp::init, so the installed default cannot create
      // a ROS graph or open the H30 serial device.
      std::cerr <<
        "H30 serial runtime disabled in sensors.yaml; no ROS graph or serial device opened\n";
      return 0;
    }

    rclcpp::init(argc, argv);
    auto node = std::make_shared<tjy_forklift_sensors::H30SerialLifecycleNode>(
      std::move(config.sensors));
    rclcpp::spin(node->get_node_base_interface());
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception & error) {
    std::cerr << "H30 serial startup rejected: " << error.what() << '\n';
    return 2;
  }
}
