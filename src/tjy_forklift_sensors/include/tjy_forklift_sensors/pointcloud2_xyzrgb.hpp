#ifndef TJY_FORKLIFT_SENSORS__POINTCLOUD2_XYZRGB_HPP_
#define TJY_FORKLIFT_SENSORS__POINTCLOUD2_XYZRGB_HPP_

#include <cstddef>
#include <vector>

#include <sensor_msgs/msg/point_cloud2.hpp>

#include "tjy_forklift_sensors/d435i_pallet_detector.hpp"

namespace tjy_forklift_sensors
{

// Convert the exact D435i PointCloud2 contract without assuming contiguous
// rows. Coordinates are metres in the message optical frame. The conversion
// has a configured point bound and rejects ambiguous field layouts.
std::vector<PointXyzRgb> pointcloud2_to_xyzrgb(
  const sensor_msgs::msg::PointCloud2 & cloud,
  std::size_t maximum_points);

}  // namespace tjy_forklift_sensors

#endif  // TJY_FORKLIFT_SENSORS__POINTCLOUD2_XYZRGB_HPP_
