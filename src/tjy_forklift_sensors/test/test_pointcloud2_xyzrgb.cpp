#include <gtest/gtest.h>

#include <cstdint>
#include <cstring>
#include <stdexcept>

#include <sensor_msgs/msg/point_field.hpp>

#include "tjy_forklift_sensors/pointcloud2_xyzrgb.hpp"

namespace sensors = tjy_forklift_sensors;

namespace
{

sensor_msgs::msg::PointCloud2 cloud()
{
  sensor_msgs::msg::PointCloud2 output;
  output.height = 1U;
  output.width = 1U;
  output.is_bigendian = false;
  output.point_step = 16U;
  output.row_step = 16U;
  output.data.resize(16U);
  for (std::uint32_t index = 0U; index < 4U; ++index) {
    sensor_msgs::msg::PointField field;
    field.name = index == 0U ? "x" : index == 1U ? "y" : index == 2U ? "z" : "rgb";
    field.offset = index * 4U;
    field.datatype = sensor_msgs::msg::PointField::FLOAT32;
    field.count = 1U;
    output.fields.push_back(field);
  }
  const float x = 0.1F;
  const float y = -0.2F;
  const float z = 1.5F;
  const std::uint32_t rgb = (25U << 16U) | (100U << 8U) | 190U;
  std::memcpy(output.data.data(), &x, 4U);
  std::memcpy(output.data.data() + 4U, &y, 4U);
  std::memcpy(output.data.data() + 8U, &z, 4U);
  std::memcpy(output.data.data() + 12U, &rgb, 4U);
  return output;
}

}  // namespace

TEST(PointCloud2XyzRgb, ConvertsReviewedLittleEndianLayout)
{
  const auto points = sensors::pointcloud2_to_xyzrgb(cloud(), 10U);
  ASSERT_EQ(points.size(), 1U);
  EXPECT_NEAR(points.front().x_m, 0.1, 1e-6);
  EXPECT_NEAR(points.front().y_m, -0.2, 1e-6);
  EXPECT_NEAR(points.front().z_m, 1.5, 1e-6);
  EXPECT_EQ(points.front().red, 25U);
  EXPECT_EQ(points.front().green, 100U);
  EXPECT_EQ(points.front().blue, 190U);
}

TEST(PointCloud2XyzRgb, RejectsMissingColorAndZeroBound)
{
  auto input = cloud();
  input.fields.pop_back();
  EXPECT_THROW(sensors::pointcloud2_to_xyzrgb(input, 10U), std::invalid_argument);

  input = cloud();
  EXPECT_THROW(sensors::pointcloud2_to_xyzrgb(input, 0U), std::invalid_argument);
}

TEST(PointCloud2XyzRgb, RejectsInconsistentPayload)
{
  auto input = cloud();
  input.data.pop_back();
  EXPECT_THROW(sensors::pointcloud2_to_xyzrgb(input, 10U), std::invalid_argument);
}
