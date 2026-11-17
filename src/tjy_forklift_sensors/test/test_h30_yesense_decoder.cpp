#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <vector>

#include "tjy_forklift_sensors/h30_yesense_decoder.hpp"

namespace sensors = tjy_forklift_sensors;

namespace
{

void put_u16(std::vector<std::uint8_t> & bytes, std::uint16_t value)
{
  bytes.push_back(static_cast<std::uint8_t>(value & 0xffU));
  bytes.push_back(static_cast<std::uint8_t>((value >> 8U) & 0xffU));
}

void put_u32(std::vector<std::uint8_t> & bytes, std::uint32_t value)
{
  for (unsigned shift = 0U; shift < 32U; shift += 8U) {
    bytes.push_back(static_cast<std::uint8_t>((value >> shift) & 0xffU));
  }
}

void put_s32(std::vector<std::uint8_t> & bytes, std::int32_t value)
{
  put_u32(bytes, static_cast<std::uint32_t>(value));
}

void add_vector_tlv(
  std::vector<std::uint8_t> & payload, std::uint8_t id,
  std::int32_t x, std::int32_t y, std::int32_t z)
{
  payload.push_back(id);
  payload.push_back(12U);
  put_s32(payload, x);
  put_s32(payload, y);
  put_s32(payload, z);
}

std::vector<std::uint8_t> frame(bool include_quaternion = true)
{
  std::vector<std::uint8_t> payload;
  add_vector_tlv(payload, 0x10U, 1000000, -2000000, 9810000);
  add_vector_tlv(payload, 0x20U, 1000000, -2000000, 3000000);
  if (include_quaternion) {
    payload.push_back(0x41U);
    payload.push_back(16U);
    put_s32(payload, 1000000);
    put_s32(payload, 0);
    put_s32(payload, 0);
    put_s32(payload, 0);
  }
  payload.push_back(0x51U);
  payload.push_back(4U);
  put_u32(payload, 123456U);

  std::vector<std::uint8_t> output{0x59U, 0x53U};
  put_u16(output, 42U);
  output.push_back(static_cast<std::uint8_t>(payload.size()));
  output.insert(output.end(), payload.begin(), payload.end());
  std::uint8_t ck1 = 0U;
  std::uint8_t ck2 = 0U;
  for (std::size_t index = 2U; index < output.size(); ++index) {
    ck1 = static_cast<std::uint8_t>(ck1 + output[index]);
    ck2 = static_cast<std::uint8_t>(ck2 + ck1);
  }
  output.push_back(ck1);
  output.push_back(ck2);
  return output;
}

}  // namespace

TEST(H30YesenseDecoder, ReassemblesNoiseAndFragmentedEvidenceBackedFrame)
{
  sensors::H30YesenseDecoder decoder;
  auto bytes = frame();
  std::vector<std::uint8_t> first{0x00U, 0x59U, 0x00U};
  first.insert(first.end(), bytes.begin(), bytes.begin() + 9);
  auto first_result = decoder.consume(first);
  EXPECT_TRUE(first_result.samples.empty());
  EXPECT_TRUE(first_result.failures.empty());

  std::vector<std::uint8_t> remainder(bytes.begin() + 9, bytes.end());
  auto result = decoder.consume(remainder);
  ASSERT_EQ(result.samples.size(), 1U);
  EXPECT_TRUE(result.failures.empty());
  const auto & sample = result.samples.front();
  EXPECT_EQ(sample.tid, 42U);
  EXPECT_DOUBLE_EQ(sample.linear_acceleration_mps2[0], 1.0);
  EXPECT_DOUBLE_EQ(sample.linear_acceleration_mps2[1], -2.0);
  EXPECT_DOUBLE_EQ(sample.linear_acceleration_mps2[2], 9.81);
  constexpr double kPi = 3.14159265358979323846;
  EXPECT_NEAR(sample.angular_velocity_radps[0], kPi / 180.0, 1e-12);
  EXPECT_NEAR(sample.angular_velocity_radps[1], -2.0 * kPi / 180.0, 1e-12);
  EXPECT_NEAR(sample.angular_velocity_radps[2], 3.0 * kPi / 180.0, 1e-12);
  EXPECT_TRUE(sample.has_orientation);
  EXPECT_DOUBLE_EQ(sample.orientation_xyzw[3], 1.0);
  ASSERT_TRUE(sample.device_sample_timestamp.has_value());
  EXPECT_EQ(*sample.device_sample_timestamp, 123456U);
  EXPECT_EQ(decoder.buffered_bytes(), 0U);
}

TEST(H30YesenseDecoder, RejectsChecksumAndMalformedOrIncompleteMeasurements)
{
  sensors::H30YesenseDecoder decoder;
  ASSERT_EQ(decoder.consume(frame()).samples.size(), 1U);
  auto bad_checksum = frame();
  bad_checksum.back() ^= 0x80U;
  auto result = decoder.consume(bad_checksum);
  ASSERT_FALSE(result.failures.empty());
  EXPECT_EQ(result.failures.front().reason, sensors::H30DecodeRejectReason::kChecksum);

  auto missing_gyro = frame(false);
  // Convert the gyro TLV id to an unknown but structurally valid field.
  missing_gyro[5U + 14U] = 0x90U;
  std::uint8_t ck1 = 0U;
  std::uint8_t ck2 = 0U;
  for (std::size_t index = 2U; index + 2U < missing_gyro.size(); ++index) {
    ck1 = static_cast<std::uint8_t>(ck1 + missing_gyro[index]);
    ck2 = static_cast<std::uint8_t>(ck2 + ck1);
  }
  missing_gyro[missing_gyro.size() - 2U] = ck1;
  missing_gyro.back() = ck2;
  result = decoder.consume(missing_gyro);
  ASSERT_FALSE(result.failures.empty());
  EXPECT_EQ(
    result.failures.back().reason,
    sensors::H30DecodeRejectReason::kRequiredMeasurement);
}

TEST(H30YesenseDecoder, IgnoresFalseHeaderBeforeFirstValidFrame)
{
  sensors::H30YesenseDecoder decoder;
  std::vector<std::uint8_t> bytes{0x59U, 0x53U, 0x01U, 0x00U, 0x00U, 0x00U, 0x00U};
  const auto valid = frame();
  bytes.insert(bytes.end(), valid.begin(), valid.end());

  const auto result = decoder.consume(bytes);
  EXPECT_TRUE(result.failures.empty());
  ASSERT_EQ(result.samples.size(), 1U);
  EXPECT_EQ(result.samples.front().tid, 42U);
}

TEST(H30YesenseDecoder, MarksOrientationUnavailableWithoutInventingAttitude)
{
  sensors::H30YesenseDecoder decoder;
  auto result = decoder.consume(frame(false));
  ASSERT_EQ(result.samples.size(), 1U);
  EXPECT_FALSE(result.samples.front().has_orientation);
  builtin_interfaces::msg::Time stamp;
  stamp.sec = 100;
  auto message = sensors::h30_sample_to_imu(result.samples.front(), stamp, "imu_link");
  EXPECT_EQ(message.header.frame_id, "imu_link");
  EXPECT_EQ(message.header.stamp.sec, 100);
  EXPECT_DOUBLE_EQ(message.orientation_covariance[0], -1.0);
}
