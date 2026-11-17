#include "tjy_forklift_sensors/d435i_tf_adapter.hpp"

#include <array>
#include <cmath>
#include <stdexcept>

namespace tjy_forklift_sensors
{

FrameTransform3d make_d435i_frame_transform(
  const geometry_msgs::msg::TransformStamped & transform,
  const std::string & expected_target_frame,
  const std::string & expected_source_frame)
{
  if (expected_target_frame.empty() || expected_source_frame.empty() ||
    transform.header.frame_id != expected_target_frame ||
    transform.child_frame_id != expected_source_frame)
  {
    throw std::invalid_argument("D435i TF frame identity mismatch");
  }

  const auto & translation = transform.transform.translation;
  const auto & quaternion = transform.transform.rotation;
  const std::array<double, 7> values{
    translation.x, translation.y, translation.z,
    quaternion.x, quaternion.y, quaternion.z, quaternion.w};
  for (const double value : values) {
    if (!std::isfinite(value)) {
      throw std::invalid_argument("D435i TF contains a non-finite value");
    }
  }

  const double norm = std::sqrt(
    quaternion.x * quaternion.x + quaternion.y * quaternion.y +
    quaternion.z * quaternion.z + quaternion.w * quaternion.w);
  if (!std::isfinite(norm) || norm <= 1.0e-12) {
    throw std::invalid_argument("D435i TF quaternion is invalid");
  }
  const double x = quaternion.x / norm;
  const double y = quaternion.y / norm;
  const double z = quaternion.z / norm;
  const double w = quaternion.w / norm;

  FrameTransform3d output;
  output.translation_m = {translation.x, translation.y, translation.z};
  output.rotation = {
    1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w),
    2.0 * (x * z + y * w),
    2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z),
    2.0 * (y * z - x * w),
    2.0 * (x * z - y * w), 2.0 * (y * z + x * w),
    1.0 - 2.0 * (x * x + y * y)};
  return output;
}

}  // namespace tjy_forklift_sensors
