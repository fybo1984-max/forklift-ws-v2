#include <exception>
#include <iomanip>
#include <iostream>
#include <string>

#include "tjy_forklift_sensors/sensor_config.hpp"

int main(int argc, char ** argv)
{
  if (argc != 2) {
    std::cerr << "usage: tjy_sensor_config_inspect CONFIG/sensors.yaml\n";
    return 2;
  }
  try {
    const auto config = tjy_forklift_sensors::parse_sensor_configuration_file(argv[1]);
    std::cout << "VALID schema=" << config.schema_version
              << " olei_count=" << config.olei_near_field.sensors.size()
              << " olei_model=" << config.olei_near_field.protocol.model
              << " olei_protocol=" << config.olei_near_field.protocol.version
              << " olei_rpm=" << config.olei_near_field.protocol.scan_frequency_rpm
              << " olei_udp_enabled="
              << (config.olei_near_field.udp_runtime.enabled ? "true" : "false")
              << '\n';
    std::cout << std::setprecision(15);
    for (const auto & transform : config.static_transforms) {
      std::cout << "BASE_TF child=" << transform.child_frame << " xyz_m="
                << transform.base_extrinsic.xyz_m[0] << ','
                << transform.base_extrinsic.xyz_m[1] << ','
                << transform.base_extrinsic.xyz_m[2] << " rpy_rad="
                << transform.base_extrinsic.rpy_rad[0] << ','
                << transform.base_extrinsic.rpy_rad[1] << ','
                << transform.base_extrinsic.rpy_rad[2] << '\n';
    }
    std::cout << "OFFLINE_ONLY no ROS, CAN, or network interface opened\n";
    return 0;
  } catch (const std::exception & error) {
    std::cerr << "INVALID: " << error.what() << '\n';
    return 1;
  }
}
