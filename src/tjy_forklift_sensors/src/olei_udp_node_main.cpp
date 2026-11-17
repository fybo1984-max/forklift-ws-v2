#include "tjy_forklift_sensors/olei_udp_lifecycle_node.hpp"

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
    if (!config.sensors.olei_near_field.udp_runtime.enabled) {
      // This check intentionally occurs before rclcpp::init: the installed
      // default cannot even create a ROS graph, much less open a UDP socket.
      std::cerr << "OLEI UDP runtime disabled in sensors.yaml; no ROS graph or socket opened\n";
      return 0;
    }

    rclcpp::init(argc, argv);
    auto node = std::make_shared<tjy_forklift_sensors::OleiUdpLifecycleNode>(
      std::move(config.sensors));
    rclcpp::spin(node->get_node_base_interface());
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception & error) {
    std::cerr << "OLEI UDP startup rejected: " << error.what() << '\n';
    return 2;
  }
}
