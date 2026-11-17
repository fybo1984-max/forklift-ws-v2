#include <limits>

#include <gtest/gtest.h>

#include "tjy_forklift_sensors/h30_imu_conditioner.hpp"
#include "tjy_forklift_sensors/sensor_config.hpp"

namespace sensors = tjy_forklift_sensors;

namespace
{

sensor_msgs::msg::Imu valid_message()
{
  sensor_msgs::msg::Imu message;
  message.header.stamp.sec = 42;
  message.header.stamp.nanosec = 123U;
  message.header.frame_id = "imu_link";
  message.orientation.x = 0.1;
  message.orientation.y = 0.2;
  message.orientation.z = 0.3;
  message.orientation.w = 0.9;
  message.angular_velocity.x = 1.0;
  message.angular_velocity.y = -2.0;
  message.angular_velocity.z = 3.0;
  message.linear_acceleration.x = 0.4;
  message.linear_acceleration.y = -0.5;
  message.linear_acceleration.z = 9.7;
  for (std::size_t index = 0; index < 9U; ++index) {
    message.orientation_covariance[index] = static_cast<double>(index);
    message.angular_velocity_covariance[index] = 10.0 + static_cast<double>(index);
    message.linear_acceleration_covariance[index] = 20.0 + static_cast<double>(index);
  }
  return message;
}

}  // namespace

TEST(H30ImuConditioner, UsesAuthoritativeV2BiasAndPreservesAllOtherFields)
{
  const auto configuration = sensors::parse_sensor_configuration_file(TJY_SENSOR_CONFIG_PATH);
  const auto raw = valid_message();
  const auto result = sensors::condition_h30_imu(
    raw, configuration.h30_imu.frame_id,
    configuration.h30_imu.insertion_gyro_bias_radps);

  ASSERT_TRUE(result.publishable());
  EXPECT_EQ(result.status, sensors::H30ConditionStatus::kAccepted);
  EXPECT_EQ(result.message.header, raw.header);
  EXPECT_EQ(result.message.orientation, raw.orientation);
  EXPECT_EQ(result.message.linear_acceleration, raw.linear_acceleration);
  EXPECT_EQ(result.message.orientation_covariance, raw.orientation_covariance);
  EXPECT_EQ(result.message.angular_velocity_covariance, raw.angular_velocity_covariance);
  EXPECT_EQ(result.message.linear_acceleration_covariance, raw.linear_acceleration_covariance);
  EXPECT_DOUBLE_EQ(
    result.message.angular_velocity.x,
    raw.angular_velocity.x - configuration.h30_imu.insertion_gyro_bias_radps[0]);
  EXPECT_DOUBLE_EQ(
    result.message.angular_velocity.y,
    raw.angular_velocity.y - configuration.h30_imu.insertion_gyro_bias_radps[1]);
  EXPECT_DOUBLE_EQ(
    result.message.angular_velocity.z,
    raw.angular_velocity.z - configuration.h30_imu.insertion_gyro_bias_radps[2]);
  EXPECT_DOUBLE_EQ(raw.angular_velocity.x, 1.0);
  EXPECT_DOUBLE_EQ(raw.angular_velocity.y, -2.0);
  EXPECT_DOUBLE_EQ(raw.angular_velocity.z, 3.0);
}

TEST(H30ImuConditioner, RejectsUnexpectedFrameWithoutOutput)
{
  auto raw = valid_message();
  raw.header.frame_id = "other_imu";
  const auto result = sensors::condition_h30_imu(raw, "imu_link", {0.0, 0.0, 0.0});
  EXPECT_FALSE(result.publishable());
  EXPECT_EQ(result.status, sensors::H30ConditionStatus::kFrameMismatch);
}

TEST(H30ImuConditioner, RejectsNonFiniteMeasurementsAndCovariances)
{
  auto non_finite_vector = valid_message();
  non_finite_vector.angular_velocity.z = std::numeric_limits<double>::quiet_NaN();
  auto result = sensors::condition_h30_imu(
    non_finite_vector, "imu_link", {0.0, 0.0, 0.0});
  EXPECT_FALSE(result.publishable());
  EXPECT_EQ(result.status, sensors::H30ConditionStatus::kNonFiniteInput);

  auto non_finite_covariance = valid_message();
  non_finite_covariance.linear_acceleration_covariance[4] =
    std::numeric_limits<double>::infinity();
  result = sensors::condition_h30_imu(
    non_finite_covariance, "imu_link", {0.0, 0.0, 0.0});
  EXPECT_FALSE(result.publishable());
  EXPECT_EQ(result.status, sensors::H30ConditionStatus::kNonFiniteInput);
}

TEST(H30ImuConditioner, RejectsNonFiniteBiasAndOverflow)
{
  const auto raw = valid_message();
  auto result = sensors::condition_h30_imu(
    raw, "imu_link", {0.0, std::numeric_limits<double>::quiet_NaN(), 0.0});
  EXPECT_FALSE(result.publishable());
  EXPECT_EQ(result.status, sensors::H30ConditionStatus::kNonFiniteBias);

  auto extreme = valid_message();
  extreme.angular_velocity.x = std::numeric_limits<double>::max();
  result = sensors::condition_h30_imu(
    extreme, "imu_link", {-std::numeric_limits<double>::max(), 0.0, 0.0});
  EXPECT_FALSE(result.publishable());
  EXPECT_EQ(result.status, sensors::H30ConditionStatus::kNonFiniteOutput);
}

TEST(H30ImuConditioner, ExposesStableFailureNamesForRuntimeDiagnostics)
{
  EXPECT_STREQ(
    sensors::h30_condition_status_name(sensors::H30ConditionStatus::kFrameMismatch),
    "frame_mismatch");
  EXPECT_STREQ(
    sensors::h30_condition_status_name(sensors::H30ConditionStatus::kNonFiniteInput),
    "non_finite_input");
}
