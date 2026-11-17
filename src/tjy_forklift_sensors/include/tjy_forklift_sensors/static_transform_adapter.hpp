#ifndef TJY_FORKLIFT_SENSORS__STATIC_TRANSFORM_ADAPTER_HPP_
#define TJY_FORKLIFT_SENSORS__STATIC_TRANSFORM_ADAPTER_HPP_

#include <string>
#include <vector>

#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>

#include "tjy_forklift_sensors/sensor_config.hpp"

namespace tjy_forklift_sensors
{

// Converts the reviewed base-frame extrinsics (metres and intrinsic RPY
// radians) into ROS static transforms. It performs no ROS initialization or IO.
std::vector<geometry_msgs::msg::TransformStamped> make_static_transforms(
  const std::string & base_frame,
  const std::vector<StaticTransformSpec> & specifications,
  const builtin_interfaces::msg::Time & stamp);

}  // namespace tjy_forklift_sensors

#endif  // TJY_FORKLIFT_SENSORS__STATIC_TRANSFORM_ADAPTER_HPP_
