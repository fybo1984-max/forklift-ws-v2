#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "tjy_forklift_sensors/olei_v2_decoder.hpp"
#include "tjy_forklift_sensors/sensor_config.hpp"

namespace sensors = tjy_forklift_sensors;

namespace
{

using namespace std::chrono_literals;

std::string baseline()
{
  std::ifstream stream(TJY_SENSOR_CONFIG_PATH);
  if (!stream) {
    throw std::runtime_error("cannot read test sensor configuration");
  }
  std::ostringstream output;
  output << stream.rdbuf();
  return output.str();
}

void put_u16(std::vector<std::uint8_t> & bytes, std::size_t offset, std::uint16_t value)
{
  bytes[offset] = static_cast<std::uint8_t>(value & 0xFFU);
  bytes[offset + 1U] = static_cast<std::uint8_t>((value >> 8U) & 0xFFU);
}

void put_u32(std::vector<std::uint8_t> & bytes, std::size_t offset, std::uint32_t value)
{
  bytes[offset] = static_cast<std::uint8_t>(value & 0xFFU);
  bytes[offset + 1U] = static_cast<std::uint8_t>((value >> 8U) & 0xFFU);
  bytes[offset + 2U] = static_cast<std::uint8_t>((value >> 16U) & 0xFFU);
  bytes[offset + 3U] = static_cast<std::uint8_t>((value >> 24U) & 0xFFU);
}

std::vector<std::uint8_t> packet(
  std::uint16_t first_index, std::uint16_t count, std::uint32_t uptime_ms,
  std::uint16_t base_distance_mm = 1000U, std::uint16_t scan_frequency = 900U)
{
  constexpr std::size_t kHeaderSize = 40U;
  constexpr std::size_t kPointSize = 8U;
  std::vector<std::uint8_t> output(
    kHeaderSize + static_cast<std::size_t>(count) * kPointSize, 0U);
  put_u32(output, 0U, 0xFEF0010FU);
  put_u16(output, 4U, 0x0200U);
  output[6U] = 1U;
  output[7U] = 'O';
  output[8U] = 'L';
  output[9U] = 'E';
  const std::string model = "VBD1-10";
  std::copy(model.begin(), model.end(), output.begin() + 10);
  put_u16(output, 22U, 1U);
  put_u16(output, 24U, 2U);
  put_u16(output, 26U, 3U);
  put_u32(output, 28U, uptime_ms);
  put_u16(output, 32U, scan_frequency);
  for (std::uint16_t point = 0U; point < count; ++point) {
    const auto index = static_cast<std::uint16_t>(first_index + point);
    const std::size_t offset = kHeaderSize + static_cast<std::size_t>(point) * kPointSize;
    put_u16(output, offset, static_cast<std::uint16_t>(index * 20U));
    put_u16(output, offset + 2U, static_cast<std::uint16_t>(base_distance_mm + index));
    put_u16(output, offset + 4U, static_cast<std::uint16_t>(10U + index));
    put_u16(output, offset + 6U, 0U);
  }
  return output;
}

builtin_interfaces::msg::Time stamp(std::int32_t seconds, std::uint32_t nanoseconds = 0U)
{
  builtin_interfaces::msg::Time output;
  output.sec = seconds;
  output.nanosec = nanoseconds;
  return output;
}

sensors::SensorConfiguration config()
{
  return sensors::parse_sensor_configuration_text(baseline());
}

const sensors::OleiSensorConfig & named_sensor(
  const sensors::SensorConfiguration & source, const std::string & name)
{
  const auto found = std::find_if(
    source.olei_near_field.sensors.begin(), source.olei_near_field.sensors.end(),
    [&name](const auto & sensor) {return sensor.name == name;});
  if (found == source.olei_near_field.sensors.end()) {
    throw std::runtime_error("missing OLEI fixture sensor");
  }
  return *found;
}

std::chrono::steady_clock::duration timeout(const sensors::SensorConfiguration & source)
{
  return std::chrono::duration_cast<std::chrono::steady_clock::duration>(
    std::chrono::duration<double>(source.olei_near_field.source_timeout_s));
}

}  // namespace

TEST(OleiV2Decoder, TypedConfigurationOwnsProtocolAndAllThreeEndpoints)
{
  const auto parsed = config();
  const auto & protocol = parsed.olei_near_field.protocol;
  EXPECT_EQ(protocol.model, "VBD1-10");
  EXPECT_EQ(protocol.version, 2U);
  EXPECT_EQ(protocol.scan_frequency_rpm, 900U);
  EXPECT_EQ(protocol.scan_frequency_tolerance_rpm, 15U);
  EXPECT_EQ(protocol.points_per_scan, 1800U);
  EXPECT_EQ(protocol.distance_ratio, 1U);
  EXPECT_DOUBLE_EQ(protocol.range_min_m, 0.20);
  EXPECT_DOUBLE_EQ(protocol.range_max_m, 10.0);
  EXPECT_EQ(protocol.timestamp_mode, "uptime_ms");

  const auto & left = named_sensor(parsed, "front_left");
  const auto & right = named_sensor(parsed, "front_right");
  const auto & fork = named_sensor(parsed, "fork");
  EXPECT_EQ(left.network.device_ip, "192.168.0.17");
  EXPECT_EQ(left.network.destination_ports.at(0), 2371U);
  EXPECT_EQ(left.frame_id, "olei_front_left");
  EXPECT_EQ(left.topic, "/forklift/olei/front_left/scan");
  EXPECT_EQ(left.health_topic, "/forklift/olei/front_left/health");
  EXPECT_TRUE(left.inverted);
  EXPECT_EQ(right.network.device_ip, "192.168.0.16");
  EXPECT_EQ(right.network.destination_ports.at(0), 2370U);
  EXPECT_EQ(right.health_topic, "/forklift/olei/front_right/health");
  EXPECT_TRUE(right.inverted);
  EXPECT_EQ(fork.network.device_ip, "192.168.0.18");
  EXPECT_EQ(fork.network.destination_ports.at(0), 2372U);
  EXPECT_EQ(fork.health_topic, "/forklift/olei/fork/health");
  EXPECT_FALSE(fork.inverted);
}

TEST(OleiV2Decoder, AcceptsMeasuredSpeedVariationAndDirectionBit)
{
  const auto protocol = config().olei_near_field.protocol;
  for (const auto rpm : {893U, 900U, 906U}) {
    const auto result = sensors::decode_olei_v2_datagram(
      packet(0U, 1U, 1U, 1000U, static_cast<std::uint16_t>(rpm)), protocol);
    ASSERT_TRUE(result.packet.has_value()) << result.detail;
    EXPECT_EQ(result.packet->header.scan_frequency_rpm, rpm);
    EXPECT_FALSE(result.packet->header.reverse_rotation);
  }

  const auto reverse = sensors::decode_olei_v2_datagram(
    packet(0U, 1U, 1U, 1000U, static_cast<std::uint16_t>(0x8000U | 906U)), protocol);
  ASSERT_TRUE(reverse.packet.has_value()) << reverse.detail;
  EXPECT_EQ(reverse.packet->header.scan_frequency_rpm, 906U);
  EXPECT_TRUE(reverse.packet->header.reverse_rotation);
}

TEST(OleiV2Decoder, RejectsSpeedOutsideConfiguredTolerance)
{
  const auto protocol = config().olei_near_field.protocol;
  EXPECT_EQ(
    sensors::decode_olei_v2_datagram(
      packet(0U, 1U, 1U, 1000U, 884U), protocol).reason,
    sensors::OleiV2RejectReason::kScanFrequency);
  EXPECT_EQ(
    sensors::decode_olei_v2_datagram(
      packet(0U, 1U, 1U, 1000U, 916U), protocol).reason,
    sensors::OleiV2RejectReason::kScanFrequency);
}

TEST(OleiV2Decoder, DecodesReviewedLittleEndianHeaderAndPointLayout)
{
  const auto parsed = config();
  const auto result = sensors::decode_olei_v2_datagram(
    packet(100U, 3U, 123456U, 500U), parsed.olei_near_field.protocol);
  ASSERT_TRUE(result.packet.has_value()) << result.detail;
  EXPECT_EQ(result.reason, sensors::OleiV2RejectReason::kNone);
  EXPECT_EQ(result.packet->header.magic, 0xFEF0010FU);
  EXPECT_EQ(result.packet->header.wire_version, 0x0200U);
  EXPECT_EQ(result.packet->header.model, "VBD1-10");
  EXPECT_EQ(result.packet->header.device_uptime_ms, 123456U);
  EXPECT_EQ(result.packet->header.scan_frequency_rpm, 900U);
  EXPECT_FALSE(result.packet->header.reverse_rotation);
  ASSERT_EQ(result.packet->points.size(), 3U);
  EXPECT_EQ(result.packet->points[0].angle_raw, 2000U);
  EXPECT_EQ(result.packet->points[0].distance_raw, 600U);
  EXPECT_EQ(result.packet->points[2].intensity_raw, 112U);
}

TEST(OleiV2Decoder, RejectsMalformedLengthIdentityVersionAndHealth)
{
  const auto protocol = config().olei_near_field.protocol;
  auto short_packet = packet(0U, 1U, 1U);
  short_packet.resize(40U);
  EXPECT_EQ(
    sensors::decode_olei_v2_datagram(short_packet, protocol).reason,
    sensors::OleiV2RejectReason::kPacketTooShort);

  auto odd_length = packet(0U, 1U, 1U);
  odd_length.push_back(0U);
  EXPECT_EQ(
    sensors::decode_olei_v2_datagram(odd_length, protocol).reason,
    sensors::OleiV2RejectReason::kPacketLength);

  auto wrong_magic = packet(0U, 1U, 1U);
  wrong_magic[0U] ^= 0x01U;
  EXPECT_EQ(
    sensors::decode_olei_v2_datagram(wrong_magic, protocol).reason,
    sensors::OleiV2RejectReason::kMagic);

  auto wrong_version = packet(0U, 1U, 1U);
  put_u16(wrong_version, 4U, 0x0300U);
  EXPECT_EQ(
    sensors::decode_olei_v2_datagram(wrong_version, protocol).reason,
    sensors::OleiV2RejectReason::kVersion);

  auto wrong_model = packet(0U, 1U, 1U);
  wrong_model[10U] = 'X';
  EXPECT_EQ(
    sensors::decode_olei_v2_datagram(wrong_model, protocol).reason,
    sensors::OleiV2RejectReason::kModel);

  auto wrong_ratio = packet(0U, 1U, 1U);
  wrong_ratio[6U] = 2U;
  EXPECT_EQ(
    sensors::decode_olei_v2_datagram(wrong_ratio, protocol).reason,
    sensors::OleiV2RejectReason::kDistanceRatio);

  auto wrong_rpm = packet(0U, 1U, 1U);
  put_u16(wrong_rpm, 32U, 600U);
  EXPECT_EQ(
    sensors::decode_olei_v2_datagram(wrong_rpm, protocol).reason,
    sensors::OleiV2RejectReason::kScanFrequency);

  auto device_error = packet(0U, 1U, 1U);
  device_error[35U] = 1U;
  EXPECT_EQ(
    sensors::decode_olei_v2_datagram(device_error, protocol).reason,
    sensors::OleiV2RejectReason::kDeviceError);
}

TEST(OleiV2Decoder, RejectsOffGridDuplicatedAndMissingAngles)
{
  const auto protocol = config().olei_near_field.protocol;
  auto off_grid = packet(0U, 2U, 1U);
  put_u16(off_grid, 40U, 1U);
  EXPECT_EQ(
    sensors::decode_olei_v2_datagram(off_grid, protocol).reason,
    sensors::OleiV2RejectReason::kAngleBounds);

  auto duplicate = packet(0U, 2U, 1U);
  put_u16(duplicate, 48U, 0U);
  EXPECT_EQ(
    sensors::decode_olei_v2_datagram(duplicate, protocol).reason,
    sensors::OleiV2RejectReason::kAngleStep);

  auto gap = packet(0U, 2U, 1U);
  put_u16(gap, 48U, 40U);
  EXPECT_EQ(
    sensors::decode_olei_v2_datagram(gap, protocol).reason,
    sensors::OleiV2RejectReason::kAngleStep);
}

TEST(OleiV2Decoder, SynchronizesOnlyAtZeroAndBuildsCanonicalInvertedLaserScan)
{
  const auto parsed = config();
  sensors::OleiV2ScanAssembler assembler(
    parsed.olei_near_field.protocol, named_sensor(parsed, "front_left"),
    timeout(parsed));
  EXPECT_EQ(assembler.sensor_config().network.device_ip, "192.168.0.17");
  EXPECT_EQ(assembler.sensor_config().network.destination_ports.at(0), 2371U);
  EXPECT_EQ(assembler.sensor_config().topic, "/forklift/olei/front_left/scan");
  const auto start = sensors::OleiV2ScanAssembler::TimePoint(10s);

  const auto syncing = assembler.consume(
    packet(600U, 600U, 1000U), stamp(100, 1U), start);
  EXPECT_EQ(syncing.state, sensors::OleiV2AssemblyState::kSynchronizing);
  EXPECT_FALSE(syncing.scan.has_value());

  auto first = packet(0U, 600U, 1100U);
  put_u16(first, 42U, 200U);
  EXPECT_EQ(
    assembler.consume(first, stamp(100, 1000000U), start + 1ms).state,
    sensors::OleiV2AssemblyState::kCollecting);
  EXPECT_EQ(
    assembler.consume(
      packet(600U, 600U, 1120U), stamp(100, 2000000U), start + 2ms).state,
    sensors::OleiV2AssemblyState::kCollecting);
  auto last = packet(1200U, 600U, 1140U);
  put_u16(last, 40U + 599U * 8U + 2U, 1000U);
  const auto ready = assembler.consume(
    last, stamp(100, 3000000U), start + 3ms);
  ASSERT_EQ(ready.state, sensors::OleiV2AssemblyState::kScanReady);
  ASSERT_TRUE(ready.scan.has_value());
  EXPECT_EQ(ready.scan_revision, 1U);
  const auto & scan = *ready.scan;
  EXPECT_EQ(scan.header.frame_id, "olei_front_left");
  EXPECT_EQ(scan.header.stamp.sec, 100);
  EXPECT_EQ(scan.header.stamp.nanosec, 1000000U);
  EXPECT_EQ(scan.ranges.size(), 1800U);
  EXPECT_EQ(scan.intensities.size(), 1800U);
  EXPECT_NEAR(scan.angle_min, -std::acos(-1.0), 1e-6);
  EXPECT_NEAR(scan.angle_increment, 2.0 * std::acos(-1.0) / 1800.0, 1e-9);
  EXPECT_NEAR(
    scan.angle_max, std::acos(-1.0) - scan.angle_increment, 1e-6);
  EXPECT_NEAR(scan.scan_time, 1.0 / 15.0, 1e-7);
  EXPECT_NEAR(scan.time_increment, scan.scan_time / 1800.0F, 1e-10);
  EXPECT_FLOAT_EQ(scan.range_min, 0.20F);
  EXPECT_FLOAT_EQ(scan.range_max, 10.0F);
  // front_left is inverted: the final raw point becomes LaserScan index zero.
  EXPECT_FLOAT_EQ(scan.ranges.front(), 1.0F);
  EXPECT_FLOAT_EQ(scan.ranges.back(), 0.2F);
  EXPECT_FLOAT_EQ(scan.intensities.front(), 1809.0F);
  EXPECT_FLOAT_EQ(scan.intensities.back(), 10.0F);
}

TEST(OleiV2Decoder, NormalizesInvalidRangesAndPreservesNonInvertedForkOrder)
{
  const auto parsed = config();
  sensors::OleiV2ScanAssembler assembler(
    parsed.olei_near_field.protocol, named_sensor(parsed, "fork"), timeout(parsed));
  const auto start = sensors::OleiV2ScanAssembler::TimePoint(20s);
  auto full = packet(0U, 1800U, 2000U, 1000U);
  put_u16(full, 42U, 0U);
  put_u16(full, 40U + 1U * 8U + 2U, 199U);
  put_u16(full, 40U + 2U * 8U + 2U, 200U);
  put_u16(full, 40U + 3U * 8U + 2U, 10000U);
  put_u16(full, 40U + 4U * 8U + 2U, 10001U);
  const auto ready = assembler.consume(full, stamp(200), start);
  ASSERT_EQ(ready.state, sensors::OleiV2AssemblyState::kScanReady);
  ASSERT_TRUE(ready.scan.has_value());
  EXPECT_TRUE(std::isinf(ready.scan->ranges[0]));
  EXPECT_TRUE(std::isinf(ready.scan->ranges[1]));
  EXPECT_FLOAT_EQ(ready.scan->ranges[2], 0.2F);
  EXPECT_FLOAT_EQ(ready.scan->ranges[3], 10.0F);
  EXPECT_TRUE(std::isinf(ready.scan->ranges[4]));
  EXPECT_FLOAT_EQ(ready.scan->intensities[0], 10.0F);
  EXPECT_FLOAT_EQ(ready.scan->intensities[1799], 1809.0F);
}

// A lost UDP datagram must discard the incomplete revolution. Only a new
// ordered, complete revolution may restore scan output; missing rays are never clear.
TEST(OleiV2Decoder, ForwardPacketGapDiscardsPartialScanAndRecoversAtBoundary)
{
  const auto parsed = config();
  sensors::OleiV2ScanAssembler assembler(
    parsed.olei_near_field.protocol, named_sensor(parsed, "fork"), timeout(parsed));
  const auto start = sensors::OleiV2ScanAssembler::TimePoint(30s);
  ASSERT_EQ(
    assembler.consume(packet(0U, 600U, 3000U), stamp(300), start).state,
    sensors::OleiV2AssemblyState::kCollecting);
  const auto gap = assembler.consume(
    packet(1200U, 600U, 3040U), stamp(300, 40000000U), start + 40ms);
  EXPECT_EQ(gap.state, sensors::OleiV2AssemblyState::kSynchronizing);
  EXPECT_FALSE(gap.scan.has_value());
  EXPECT_EQ(gap.scan_revision, 0U);
  EXPECT_FALSE(assembler.fault_latched());

  EXPECT_EQ(assembler.consume(
      packet(0U, 600U, 3067U), stamp(300, 67000000U), start + 67ms).state,
    sensors::OleiV2AssemblyState::kCollecting);
  EXPECT_EQ(assembler.consume(
      packet(600U, 600U, 3087U), stamp(300, 87000000U), start + 87ms).state,
    sensors::OleiV2AssemblyState::kCollecting);
  const auto complete = assembler.consume(
    packet(1200U, 600U, 3107U), stamp(300, 107000000U), start + 107ms);
  ASSERT_TRUE(complete.scan.has_value());
  EXPECT_EQ(complete.scan_revision, 1U);
  EXPECT_EQ(complete.scan->ranges.size(), 1800U);
  EXPECT_EQ(complete.scan->header.stamp.nanosec, 67000000U);
}

TEST(OleiV2Decoder, MissingBoundaryOrTailWaitsForFollowingCompleteRevolution)
{
  const auto parsed = config();
  const auto start = sensors::OleiV2ScanAssembler::TimePoint(30s);
  for (const bool missing_tail : {false, true}) {
    SCOPED_TRACE(missing_tail);
    sensors::OleiV2ScanAssembler assembler(
      parsed.olei_near_field.protocol, named_sensor(parsed, "fork"), timeout(parsed));
    ASSERT_EQ(assembler.consume(
        packet(0U, missing_tail ? 600U : 1800U, 3000U), stamp(300), start).state,
      missing_tail ? sensors::OleiV2AssemblyState::kCollecting :
      sensors::OleiV2AssemblyState::kScanReady);
    // Skip the tail of this scan, or the zero-angle packet of the next one.
    const auto lost = assembler.consume(
      packet(missing_tail ? 0U : 600U, 600U, 3087U),
      stamp(300, 87000000U), start + 87ms);
    EXPECT_EQ(lost.state, sensors::OleiV2AssemblyState::kSynchronizing);
    EXPECT_FALSE(lost.scan.has_value());
    EXPECT_FALSE(assembler.fault_latched());
    const auto next = assembler.consume(
      packet(0U, 1800U, 3134U), stamp(300, 134000000U), start + 134ms);
    EXPECT_EQ(next.state, sensors::OleiV2AssemblyState::kScanReady);
    EXPECT_EQ(next.scan_revision, missing_tail ? 1U : 2U);
  }
}

TEST(OleiV2Decoder, OverlappingOrReplayedNonzeroPacketStillLatchesFault)
{
  const auto parsed = config();
  sensors::OleiV2ScanAssembler assembler(
    parsed.olei_near_field.protocol, named_sensor(parsed, "fork"), timeout(parsed));
  const auto start = sensors::OleiV2ScanAssembler::TimePoint(30s);
  assembler.consume(packet(0U, 600U, 3000U), stamp(300), start);
  const auto replay = assembler.consume(
    packet(599U, 600U, 3010U), stamp(300, 10000000U), start + 10ms);
  EXPECT_EQ(replay.state, sensors::OleiV2AssemblyState::kFault);
  EXPECT_EQ(replay.reason, sensors::OleiV2RejectReason::kPacketSequence);
  EXPECT_TRUE(assembler.fault_latched());
  EXPECT_FALSE(assembler.consume(
      packet(0U, 1800U, 3100U), stamp(300, 100000000U), start + 100ms).scan.has_value());
}

TEST(OleiV2Decoder, ClockContradictionsLatchButScanTimeoutResynchronizes)
{
  const auto parsed = config();
  const auto & sensor = named_sensor(parsed, "fork");
  const auto start = sensors::OleiV2ScanAssembler::TimePoint(40s);

  sensors::OleiV2ScanAssembler source_regression(
    parsed.olei_near_field.protocol, sensor, timeout(parsed));
  ASSERT_EQ(
    source_regression.consume(
      packet(0U, 600U, 5000U), stamp(400, 2U), start).state,
    sensors::OleiV2AssemblyState::kCollecting);
  EXPECT_EQ(
    source_regression.consume(
      packet(600U, 600U, 5010U), stamp(400, 1U), start + 1ms).reason,
    sensors::OleiV2RejectReason::kSourceStampRegression);

  sensors::OleiV2ScanAssembler device_regression(
    parsed.olei_near_field.protocol, sensor, timeout(parsed));
  ASSERT_EQ(
    device_regression.consume(
      packet(0U, 600U, 6000U), stamp(500), start).state,
    sensors::OleiV2AssemblyState::kCollecting);
  EXPECT_EQ(
    device_regression.consume(
      packet(600U, 600U, 5999U), stamp(500, 1U), start + 1ms).reason,
    sensors::OleiV2RejectReason::kDeviceTimeRegression);

  sensors::OleiV2ScanAssembler clock_regression(
    parsed.olei_near_field.protocol, sensor, timeout(parsed));
  ASSERT_EQ(
    clock_regression.consume(
      packet(0U, 600U, 7000U), stamp(600), start + 1ms).state,
    sensors::OleiV2AssemblyState::kCollecting);
  EXPECT_EQ(
    clock_regression.consume(
      packet(600U, 600U, 7010U), stamp(600, 1U), start).reason,
    sensors::OleiV2RejectReason::kSteadyClockRegression);

  sensors::OleiV2ScanAssembler timed_out(
    parsed.olei_near_field.protocol, sensor, timeout(parsed));
  ASSERT_EQ(
    timed_out.consume(
      packet(0U, 600U, 8000U), stamp(700), start).state,
    sensors::OleiV2AssemblyState::kCollecting);
  EXPECT_EQ(
    timed_out.consume(
      packet(600U, 600U, 8010U), stamp(700, 1U), start + 300ms).state,
    sensors::OleiV2AssemblyState::kSynchronizing);
  EXPECT_FALSE(timed_out.fault_latched());
  EXPECT_EQ(
    timed_out.consume(
      packet(1200U, 600U, 8020U), stamp(700, 2U), start + 301ms).state,
    sensors::OleiV2AssemblyState::kSynchronizing);
  EXPECT_EQ(
    timed_out.consume(
      packet(0U, 600U, 8030U), stamp(700, 3U), start + 302ms).state,
    sensors::OleiV2AssemblyState::kCollecting);
  EXPECT_EQ(
    timed_out.consume(
      packet(600U, 600U, 8040U), stamp(700, 4U), start + 303ms).state,
    sensors::OleiV2AssemblyState::kCollecting);
  EXPECT_EQ(
    timed_out.consume(
      packet(1200U, 600U, 8050U), stamp(700, 5U), start + 304ms).state,
    sensors::OleiV2AssemblyState::kScanReady);

  sensors::OleiV2ScanAssembler device_jump(
    parsed.olei_near_field.protocol, sensor, timeout(parsed));
  ASSERT_EQ(
    device_jump.consume(
      packet(0U, 600U, 9000U), stamp(800), start).state,
    sensors::OleiV2AssemblyState::kCollecting);
  EXPECT_EQ(
    device_jump.consume(
      packet(600U, 600U, 9300U), stamp(800, 1U), start + 1ms).state,
    sensors::OleiV2AssemblyState::kSynchronizing);
  EXPECT_FALSE(device_jump.fault_latched());

  sensors::OleiV2ScanAssembler source_jump(
    parsed.olei_near_field.protocol, sensor, timeout(parsed));
  ASSERT_EQ(
    source_jump.consume(
      packet(0U, 600U, 10000U), stamp(900), start).state,
    sensors::OleiV2AssemblyState::kCollecting);
  EXPECT_EQ(
    source_jump.consume(
      packet(600U, 600U, 10010U), stamp(901), start + 1ms).state,
    sensors::OleiV2AssemblyState::kSynchronizing);
  EXPECT_FALSE(source_jump.fault_latched());
}
