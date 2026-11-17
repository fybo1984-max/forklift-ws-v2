#include "tjy_forklift_sensors/installed_sensor_configuration.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>

#include <string>

namespace tjy_forklift_sensors
{

InstalledSensorConfiguration load_installed_sensor_configuration()
{
  const std::string directory =
    ament_index_cpp::get_package_share_directory("tjy_forklift_config") + "/config/";
  return {
    tjy_forklift_config::load_runtime_configuration(
      directory + "vehicle.yaml", directory + "mission.yaml"),
    parse_sensor_configuration_file(directory + "sensors.yaml")};
}

}  // namespace tjy_forklift_sensors
