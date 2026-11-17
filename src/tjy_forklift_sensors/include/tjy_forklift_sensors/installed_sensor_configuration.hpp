#ifndef TJY_FORKLIFT_SENSORS__INSTALLED_SENSOR_CONFIGURATION_HPP_
#define TJY_FORKLIFT_SENSORS__INSTALLED_SENSOR_CONFIGURATION_HPP_

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_sensors/sensor_config.hpp"

namespace tjy_forklift_sensors
{

// 正式传感器进程只通过这个接缝读取安装目录中的三份权威YAML。
// 测试和离线工具仍可直接使用各自的parse_*接口注入独立夹具。
struct InstalledSensorConfiguration
{
  tjy_forklift_config::RuntimeConfiguration runtime;
  SensorConfiguration sensors;
};

InstalledSensorConfiguration load_installed_sensor_configuration();

}  // namespace tjy_forklift_sensors

#endif  // TJY_FORKLIFT_SENSORS__INSTALLED_SENSOR_CONFIGURATION_HPP_
