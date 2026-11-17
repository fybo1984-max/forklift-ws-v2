#include "tjy_forklift_sensors/pointcloud2_xyzrgb.hpp"

#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>

#include <sensor_msgs/msg/point_field.hpp>

namespace tjy_forklift_sensors
{
namespace
{

const sensor_msgs::msg::PointField & required_field(
  const sensor_msgs::msg::PointCloud2 & cloud, const char * name)
{
  const sensor_msgs::msg::PointField * match = nullptr;
  for (const auto & field : cloud.fields) {
    if (field.name != name) {
      continue;
    }
    if (match != nullptr) {
      throw std::invalid_argument(std::string("PointCloud2 duplicates field ") + name);
    }
    match = &field;
  }
  if (match == nullptr) {
    throw std::invalid_argument(std::string("PointCloud2 is missing field ") + name);
  }
  if (match->datatype != sensor_msgs::msg::PointField::FLOAT32 || match->count != 1U) {
    throw std::invalid_argument(std::string("PointCloud2 field must be scalar float32: ") + name);
  }
  return *match;
}

float read_float32(const std::uint8_t * bytes)
{
  float value = 0.0F;
  static_assert(sizeof(value) == 4U, "IEEE float32 is required");
  std::memcpy(&value, bytes, sizeof(value));
  return value;
}

std::uint32_t read_u32(const std::uint8_t * bytes)
{
  std::uint32_t value = 0U;
  std::memcpy(&value, bytes, sizeof(value));
  return value;
}

}  // namespace

std::vector<PointXyzRgb> pointcloud2_to_xyzrgb(
  const sensor_msgs::msg::PointCloud2 & cloud,
  std::size_t maximum_points)
{
  if (maximum_points == 0U) {
    throw std::invalid_argument("PointCloud2 point bound must be positive");
  }
  // The admitted RealSense host is little-endian. Refusing byte swapping keeps
  // packed RGB interpretation explicit instead of silently changing colours.
  if (cloud.is_bigendian) {
    throw std::invalid_argument("big-endian PointCloud2 is outside the D435i contract");
  }
  if (cloud.width == 0U || cloud.height == 0U || cloud.point_step == 0U) {
    throw std::invalid_argument("PointCloud2 dimensions and point_step must be positive");
  }
  const auto width = static_cast<std::size_t>(cloud.width);
  const auto height = static_cast<std::size_t>(cloud.height);
  if (height > std::numeric_limits<std::size_t>::max() / width) {
    throw std::invalid_argument("PointCloud2 point count overflow");
  }
  const auto point_count = width * height;
  if (point_count > maximum_points) {
    throw std::invalid_argument("PointCloud2 point count exceeds configured bound");
  }
  const auto point_step = static_cast<std::size_t>(cloud.point_step);
  if (width > std::numeric_limits<std::size_t>::max() / point_step) {
    throw std::invalid_argument("PointCloud2 row size overflow");
  }
  const auto minimum_row_step = width * point_step;
  const auto row_step = static_cast<std::size_t>(cloud.row_step);
  if (row_step < minimum_row_step || height >
    std::numeric_limits<std::size_t>::max() / row_step ||
    cloud.data.size() != height * row_step)
  {
    throw std::invalid_argument("PointCloud2 row_step or payload size is inconsistent");
  }

  const auto & x = required_field(cloud, "x");
  const auto & y = required_field(cloud, "y");
  const auto & z = required_field(cloud, "z");
  const auto & rgb = required_field(cloud, "rgb");
  for (const auto * field : {&x, &y, &z, &rgb}) {
    if (static_cast<std::size_t>(field->offset) + 4U > point_step) {
      throw std::invalid_argument("PointCloud2 field extends beyond point_step");
    }
  }

  std::vector<PointXyzRgb> output;
  output.reserve(point_count);
  for (std::size_t row = 0U; row < height; ++row) {
    for (std::size_t column = 0U; column < width; ++column) {
      const auto * record = cloud.data.data() + row * row_step + column * point_step;
      const auto packed = read_u32(record + rgb.offset);
      output.push_back({
        static_cast<double>(read_float32(record + x.offset)),
        static_cast<double>(read_float32(record + y.offset)),
        static_cast<double>(read_float32(record + z.offset)),
        static_cast<std::uint8_t>((packed >> 16U) & 0xffU),
        static_cast<std::uint8_t>((packed >> 8U) & 0xffU),
        static_cast<std::uint8_t>(packed & 0xffU)});
    }
  }
  return output;
}

}  // namespace tjy_forklift_sensors
