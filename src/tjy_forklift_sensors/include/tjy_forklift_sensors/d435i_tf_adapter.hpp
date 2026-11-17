#ifndef TJY_FORKLIFT_SENSORS__D435I_TF_ADAPTER_HPP_
#define TJY_FORKLIFT_SENSORS__D435I_TF_ADAPTER_HPP_

#include <string>

#include <geometry_msgs/msg/transform_stamped.hpp>

#include "tjy_forklift_sensors/d435i_pallet_detector.hpp"

namespace tjy_forklift_sensors
{

// 将tf2给出的精确source->target变换转换为纯检测核心的接口。这里核验坐标系
// 身份和四元数，检测核心不再猜测相机轴约定，也不再丢弃内部平移。
FrameTransform3d make_d435i_frame_transform(
  const geometry_msgs::msg::TransformStamped & transform,
  const std::string & expected_target_frame,
  const std::string & expected_source_frame);

}  // namespace tjy_forklift_sensors

#endif  // TJY_FORKLIFT_SENSORS__D435I_TF_ADAPTER_HPP_
