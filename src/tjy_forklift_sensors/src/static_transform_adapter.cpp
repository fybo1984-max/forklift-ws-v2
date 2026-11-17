#include "tjy_forklift_sensors/static_transform_adapter.hpp"

#include <cmath>
#include <set>
#include <stdexcept>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace tjy_forklift_sensors
{
namespace
{

bool valid_frame(const std::string & frame)
{
  return !frame.empty() && frame.front() != '/' &&
         frame.find_first_of(" \t\r\n") == std::string::npos;
}

}  // namespace

std::vector<geometry_msgs::msg::TransformStamped> make_static_transforms(
  const std::string & base_frame,
  const std::vector<StaticTransformSpec> & specifications,
  const builtin_interfaces::msg::Time & stamp)
{
  if (!valid_frame(base_frame)) {
    throw std::invalid_argument("static TF parent must be a relative ROS frame");
  }
  if (specifications.empty()) {
    throw std::invalid_argument("at least one reviewed static transform is required");
  }

  std::set<std::string> child_frames;
  std::vector<geometry_msgs::msg::TransformStamped> transforms;
  transforms.reserve(specifications.size());
  for (const auto & specification : specifications) {
    if (!valid_frame(specification.child_frame) ||
      specification.child_frame == base_frame ||
      !child_frames.emplace(specification.child_frame).second)
    {
      throw std::invalid_argument("static TF child frames must be valid, unique and differ from parent");
    }
    for (const double value : specification.base_extrinsic.xyz_m) {
      if (!std::isfinite(value)) {
        throw std::invalid_argument("static TF translation must be finite metres");
      }
    }
    for (const double value : specification.base_extrinsic.rpy_rad) {
      if (!std::isfinite(value)) {
        throw std::invalid_argument("static TF rotation must be finite radians");
      }
    }

    geometry_msgs::msg::TransformStamped transform;
    transform.header.stamp = stamp;
    transform.header.frame_id = base_frame;
    transform.child_frame_id = specification.child_frame;
    transform.transform.translation.x = specification.base_extrinsic.xyz_m[0];
    transform.transform.translation.y = specification.base_extrinsic.xyz_m[1];
    transform.transform.translation.z = specification.base_extrinsic.xyz_m[2];
    tf2::Quaternion rotation;
    rotation.setRPY(
      specification.base_extrinsic.rpy_rad[0],
      specification.base_extrinsic.rpy_rad[1],
      specification.base_extrinsic.rpy_rad[2]);
    rotation.normalize();
    transform.transform.rotation = tf2::toMsg(rotation);
    transforms.push_back(std::move(transform));
  }
  return transforms;
}

}  // namespace tjy_forklift_sensors
