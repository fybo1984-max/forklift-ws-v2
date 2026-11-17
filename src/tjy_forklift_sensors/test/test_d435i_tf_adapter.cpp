#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>

#include <geometry_msgs/msg/transform_stamped.hpp>

#include "tjy_forklift_sensors/d435i_tf_adapter.hpp"

namespace sensors = tjy_forklift_sensors;

namespace
{

geometry_msgs::msg::TransformStamped transform_message()
{
  geometry_msgs::msg::TransformStamped output;
  output.header.frame_id = "base_footprint";
  output.child_frame_id = "d435i_depth_optical_frame";
  output.transform.translation.x = 0.62185;
  output.transform.translation.y = -0.002;
  output.transform.translation.z = 0.114;
  const double half_yaw = 0.25 * 3.14159265358979323846;
  output.transform.rotation.z = std::sin(half_yaw);
  output.transform.rotation.w = std::cos(half_yaw);
  return output;
}

}  // namespace

TEST(D435iTfAdapter, PreservesFullTranslationAndNormalizesQuaternion)
{
  auto message = transform_message();
  message.transform.rotation.z *= 2.0;
  message.transform.rotation.w *= 2.0;
  const auto transform = sensors::make_d435i_frame_transform(
    message, "base_footprint", "d435i_depth_optical_frame");

  EXPECT_DOUBLE_EQ(transform.translation_m[0], 0.62185);
  EXPECT_DOUBLE_EQ(transform.translation_m[1], -0.002);
  EXPECT_DOUBLE_EQ(transform.translation_m[2], 0.114);
  EXPECT_NEAR(transform.rotation[0], 0.0, 1.0e-12);
  EXPECT_NEAR(transform.rotation[1], -1.0, 1.0e-12);
  EXPECT_NEAR(transform.rotation[3], 1.0, 1.0e-12);
  EXPECT_NEAR(transform.rotation[4], 0.0, 1.0e-12);
  EXPECT_NEAR(transform.rotation[8], 1.0, 1.0e-12);
}

TEST(D435iTfAdapter, RejectsWrongFrameAndInvalidQuaternion)
{
  auto message = transform_message();
  EXPECT_THROW(
    sensors::make_d435i_frame_transform(
      message, "map", "d435i_depth_optical_frame"),
    std::invalid_argument);

  message.transform.rotation.x = 0.0;
  message.transform.rotation.y = 0.0;
  message.transform.rotation.z = 0.0;
  message.transform.rotation.w = 0.0;
  EXPECT_THROW(
    sensors::make_d435i_frame_transform(
      message, "base_footprint", "d435i_depth_optical_frame"),
    std::invalid_argument);

  message = transform_message();
  message.transform.translation.x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(
    sensors::make_d435i_frame_transform(
      message, "base_footprint", "d435i_depth_optical_frame"),
    std::invalid_argument);
}
