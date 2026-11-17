#include "tjy_forklift_safety/olei_scan_adapter.hpp"

#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <utility>

#include <gtest/gtest.h>

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_sensors/sensor_config.hpp"

namespace safety = tjy_forklift_safety;
namespace config = tjy_forklift_config;
namespace sensors = tjy_forklift_sensors;
using namespace std::chrono_literals;

namespace
{

builtin_interfaces::msg::Time ros_time(std::int32_t seconds, std::uint32_t nanoseconds = 0U)
{
  builtin_interfaces::msg::Time result;
  result.sec = seconds;
  result.nanosec = nanoseconds;
  return result;
}

sensor_msgs::msg::LaserScan scan(
  const std::string & frame, const builtin_interfaces::msg::Time & stamp,
  float angle_rad = 0.0F, float range_m = std::numeric_limits<float>::infinity())
{
  sensor_msgs::msg::LaserScan result;
  result.header.frame_id = frame;
  result.header.stamp = stamp;
  result.angle_min = angle_rad;
  result.angle_max = angle_rad;
  result.angle_increment = 0.0F;
  result.range_min = 0.20F;
  result.range_max = 10.0F;
  result.ranges = {range_m};
  return result;
}

struct TestConfig
{
  sensors::SensorConfiguration sensors =
    sensors::parse_sensor_configuration_file(TJY_SENSOR_CONFIG_PATH);
  config::VehicleConfiguration vehicle =
    config::parse_vehicle_configuration_file(TJY_VEHICLE_CONFIG_PATH);
};

void update_clear_other_sensors(
  safety::OleiScanAdapter & adapter, const builtin_interfaces::msg::Time & stamp,
  safety::OleiScanAdapter::TimePoint steady_now,
  safety::SensorIndex skipped)
{
  for (const auto & specification : adapter.subscriptions()) {
    if (specification.sensor == skipped) {
      continue;
    }
    ASSERT_TRUE(adapter.update(
        specification.sensor, scan(specification.frame_id, stamp),
        stamp, steady_now).accepted);
  }
}

}  // namespace

TEST(OleiScanAdapter, SubscriptionContractComesFromSensorsYaml)
{
  const TestConfig source;
  safety::OleiScanAdapter adapter(source.sensors, source.vehicle);

  const auto & subscriptions = adapter.subscriptions();
  EXPECT_EQ(subscriptions[0].name, "front_left");
  EXPECT_EQ(subscriptions[0].topic, "/forklift/olei/front_left/scan");
  EXPECT_EQ(subscriptions[0].frame_id, "olei_front_left");
  EXPECT_TRUE(subscriptions[0].driver_inverted);
  EXPECT_EQ(subscriptions[1].name, "front_right");
  EXPECT_TRUE(subscriptions[1].driver_inverted);
  EXPECT_EQ(subscriptions[2].name, "fork");
  EXPECT_FALSE(subscriptions[2].driver_inverted);
}

TEST(OleiScanAdapter, ThreeFreshClearScansPermitMotion)
{
  const TestConfig source;
  safety::OleiScanAdapter adapter(source.sensors, source.vehicle);
  const auto now = safety::OleiScanAdapter::TimePoint{1000s};
  const auto stamp = ros_time(100);

  for (const auto & specification : adapter.subscriptions()) {
    const auto update = adapter.update(
      specification.sensor, scan(specification.frame_id, stamp), stamp, now);
    ASSERT_TRUE(update.accepted);
    EXPECT_EQ(update.input_ray_count, 1U);
    EXPECT_EQ(update.finite_in_range_count, 0U);
  }

  const auto decision = adapter.evaluate(
    now, safety::TravelDirection::kForward, safety::LoadState::kEmpty);
  EXPECT_TRUE(decision.motion_permitted);
  EXPECT_EQ(decision.hard_hold_mask, 0U);
  EXPECT_TRUE(decision.sensor_fresh[0]);
  EXPECT_TRUE(decision.sensor_fresh[1]);
  EXPECT_TRUE(decision.sensor_fresh[2]);
}

TEST(OleiScanAdapter, FrameMismatchImmediatelyRevokesPreviousObservation)
{
  const TestConfig source;
  safety::OleiScanAdapter adapter(source.sensors, source.vehicle);
  const auto now = safety::OleiScanAdapter::TimePoint{1000s};
  const auto first_stamp = ros_time(100);
  for (const auto & specification : adapter.subscriptions()) {
    ASSERT_TRUE(adapter.update(
        specification.sensor, scan(specification.frame_id, first_stamp),
        first_stamp, now).accepted);
  }
  ASSERT_TRUE(adapter.evaluate(
      now, safety::TravelDirection::kForward,
      safety::LoadState::kEmpty).motion_permitted);

  const auto next_stamp = ros_time(100, 1000000U);
  const auto rejected = adapter.update(
    safety::SensorIndex::kFrontRight, scan("wrong_frame", next_stamp),
    next_stamp, now + 1ms);
  EXPECT_FALSE(rejected.accepted);
  EXPECT_EQ(rejected.reason, safety::ScanRejectReason::kFrameMismatch);
  const auto held = adapter.evaluate(
    now + 1ms, safety::TravelDirection::kForward, safety::LoadState::kEmpty);
  EXPECT_FALSE(held.motion_permitted);
  EXPECT_EQ(held.hard_hold_mask, safety::kFrontRightStaleHold);
}

TEST(OleiScanAdapter, SourceAgeUsesYamlTimeoutInsteadOfCallbackReceipt)
{
  const TestConfig source;
  safety::OleiScanAdapter adapter(source.sensors, source.vehicle);
  const auto received_at = safety::OleiScanAdapter::TimePoint{1000s};
  const auto ros_now = ros_time(100);
  const auto stale_source = ros_time(99, 500000000U);
  update_clear_other_sensors(
    adapter, ros_now, received_at, safety::SensorIndex::kFrontLeft);
  ASSERT_TRUE(adapter.update(
      safety::SensorIndex::kFrontLeft,
      scan("olei_front_left", stale_source), ros_now, received_at).accepted);

  const auto decision = adapter.evaluate(
    received_at, safety::TravelDirection::kForward, safety::LoadState::kEmpty);
  EXPECT_FALSE(decision.motion_permitted);
  EXPECT_EQ(decision.hard_hold_mask, safety::kFrontLeftStaleHold);
}

TEST(OleiScanAdapter, FixedSensorSectorFiltersOnlyConfiguredAngleAndRange)
{
  const TestConfig source;
  safety::OleiScanAdapter adapter(source.sensors, source.vehicle);
  const auto now = safety::OleiScanAdapter::TimePoint{1000s};
  const auto stamp = ros_time(100);
  update_clear_other_sensors(
    adapter, stamp, now, safety::SensorIndex::kFrontLeft);

  constexpr float kAngle120Deg = static_cast<float>(120.0 * 3.14159265358979323846 / 180.0);
  const auto filtered = adapter.update(
    safety::SensorIndex::kFrontLeft,
    scan("olei_front_left", stamp, kAngle120Deg, 0.61F), stamp, now);
  ASSERT_TRUE(filtered.accepted);
  EXPECT_EQ(filtered.finite_in_range_count, 1U);
  EXPECT_EQ(filtered.fixed_echo_filtered_count, 1U);
  EXPECT_EQ(filtered.output_point_count, 0U);

  const auto decision = adapter.evaluate(
    now, safety::TravelDirection::kStationary, safety::LoadState::kEmpty);
  EXPECT_TRUE(decision.motion_permitted);
}

TEST(OleiScanAdapter, BaseFrameFixedEchoBoxRunsAfterExtrinsicTransform)
{
  TestConfig source;
  auto & right = source.sensors.olei_near_field.sensors[1];
  right.extrinsic.xyz_m = {0.0, 0.0, 0.0};
  right.extrinsic.rpy_rad = {0.0, 0.0, 0.0};
  right.fixed_echo_sectors.clear();
  right.fixed_echo_boxes_base = {{1.0, 1.2, -0.1, 0.1}};
  safety::OleiScanAdapter adapter(source.sensors, source.vehicle);
  const auto now = safety::OleiScanAdapter::TimePoint{1000s};
  const auto stamp = ros_time(100);
  update_clear_other_sensors(
    adapter, stamp, now, safety::SensorIndex::kFrontRight);

  const auto filtered = adapter.update(
    safety::SensorIndex::kFrontRight,
    scan("olei_front_right", stamp, 0.0F, 1.1F), stamp, now);
  ASSERT_TRUE(filtered.accepted);
  EXPECT_EQ(filtered.fixed_echo_filtered_count, 1U);
  EXPECT_EQ(filtered.output_point_count, 0U);
}

TEST(OleiScanAdapter, FiltersMeasuredFrontRightEchoAndAdjacentQuantizedRays)
{
  const TestConfig source;
  for (const double degrees : {119.6, 119.8, 120.0}) {
    for (const float range : {0.54F, 0.55F, 0.56F}) {
      SCOPED_TRACE(degrees);
      SCOPED_TRACE(range);
      safety::OleiScanAdapter adapter(source.sensors, source.vehicle);
      const auto now = safety::OleiScanAdapter::TimePoint{1000s};
      const auto stamp = ros_time(100);
      update_clear_other_sensors(adapter, stamp, now, safety::SensorIndex::kFrontRight);
      const auto result = adapter.update(safety::SensorIndex::kFrontRight,
        scan("olei_front_right", stamp,
          static_cast<float>(degrees * 3.14159265358979323846 / 180.0), range), stamp, now);
      ASSERT_TRUE(result.accepted);
      EXPECT_EQ(result.fixed_echo_filtered_count, 1U);
      EXPECT_EQ(result.output_point_count, 0U);
      EXPECT_TRUE(adapter.evaluate(now, safety::TravelDirection::kForward,
        safety::LoadState::kLoaded).motion_permitted);
    }
  }
}

TEST(OleiScanAdapter, FrontObstacleBeyondMeasuredEchoBoxStillHolds)
{
  const TestConfig source;
  safety::OleiScanAdapter adapter(source.sensors, source.vehicle);
  const auto now = safety::OleiScanAdapter::TimePoint{1000s};
  const auto stamp = ros_time(100);
  update_clear_other_sensors(adapter, stamp, now, safety::SensorIndex::kFrontRight);
  const auto result = adapter.update(safety::SensorIndex::kFrontRight,
    scan("olei_front_right", stamp,
      static_cast<float>(119.8 * 3.14159265358979323846 / 180.0), 0.57F), stamp, now);
  ASSERT_TRUE(result.accepted);
  EXPECT_EQ(result.fixed_echo_filtered_count, 0U);
  const auto decision = adapter.evaluate(now, safety::TravelDirection::kForward,
    safety::LoadState::kLoaded);
  EXPECT_FALSE(decision.motion_permitted);
  EXPECT_EQ(decision.hard_hold_mask, safety::kFrontObstacleHold);
}

TEST(OleiScanAdapter, FiltersFieldConfirmedShorterFrontRightEchoBand)
{
  const TestConfig source;
  // 2026-11-16停车点连续35帧，现场确认该处空旷。只覆盖新增的短距离回波带。
  for (const auto & ray : {std::pair<double, float>{112.8, 1.662F},
      {115.6, 1.571F}, {118.4, 1.507F}})
  {
    SCOPED_TRACE(ray.first);
    safety::OleiScanAdapter adapter(source.sensors, source.vehicle);
    const auto now = safety::OleiScanAdapter::TimePoint{1000s};
    const auto stamp = ros_time(100);
    update_clear_other_sensors(adapter, stamp, now, safety::SensorIndex::kFrontRight);
    const auto result = adapter.update(safety::SensorIndex::kFrontRight,
      scan("olei_front_right", stamp,
        static_cast<float>(ray.first * 3.14159265358979323846 / 180.0), ray.second),
      stamp, now);
    ASSERT_TRUE(result.accepted);
    EXPECT_EQ(result.fixed_echo_filtered_count, 1U);
    EXPECT_EQ(result.output_point_count, 0U);
    EXPECT_TRUE(adapter.evaluate(now, safety::TravelDirection::kForward,
      safety::LoadState::kLoaded).motion_permitted);
  }
}

TEST(OleiScanAdapter, ObstaclesOutsideShorterEchoBandStillHold)
{
  const TestConfig source;
  for (const auto & ray : {std::pair<double, float>{116.0, 1.48F},
      {118.6, 1.54F}, {112.4, 1.30F}})
  {
    SCOPED_TRACE(ray.first);
    safety::OleiScanAdapter adapter(source.sensors, source.vehicle);
    const auto now = safety::OleiScanAdapter::TimePoint{1000s};
    const auto stamp = ros_time(100);
    update_clear_other_sensors(adapter, stamp, now, safety::SensorIndex::kFrontRight);
    const auto result = adapter.update(safety::SensorIndex::kFrontRight,
      scan("olei_front_right", stamp,
        static_cast<float>(ray.first * 3.14159265358979323846 / 180.0), ray.second),
      stamp, now);
    ASSERT_TRUE(result.accepted);
    EXPECT_EQ(result.fixed_echo_filtered_count, 0U);
    EXPECT_EQ(result.output_point_count, 1U);
    EXPECT_FALSE(adapter.evaluate(now, safety::TravelDirection::kForward,
      safety::LoadState::kLoaded).motion_permitted);
  }
}

TEST(OleiScanAdapter, FiltersMeasuredFrontRightVehicleEchoAtBoxLowerEdge)
{
  const TestConfig source;
  safety::OleiScanAdapter adapter(source.sensors, source.vehicle);
  const auto now = safety::OleiScanAdapter::TimePoint{1000s};
  const auto stamp = ros_time(100);
  update_clear_other_sensors(
    adapter, stamp, now, safety::SensorIndex::kFrontRight);

  constexpr float kMeasuredAngle =
    static_cast<float>(121.6 * 3.14159265358979323846 / 180.0);
  const auto filtered = adapter.update(
    safety::SensorIndex::kFrontRight,
    scan("olei_front_right", stamp, kMeasuredAngle, 0.406F), stamp, now);
  ASSERT_TRUE(filtered.accepted);
  EXPECT_EQ(filtered.fixed_echo_filtered_count, 1U);
  EXPECT_EQ(filtered.output_point_count, 0U);
}

TEST(OleiScanAdapter, TransformedPointFeedsDirectionalGuardAndRevision)
{
  TestConfig source;
  auto & left = source.sensors.olei_near_field.sensors[0];
  left.extrinsic.xyz_m = {0.0, 0.0, 0.0};
  left.extrinsic.rpy_rad = {0.0, 0.0, 0.0};
  left.fixed_echo_sectors.clear();
  safety::OleiScanAdapter adapter(source.sensors, source.vehicle);
  const auto now = safety::OleiScanAdapter::TimePoint{1000s};
  const auto stamp = ros_time(100);
  update_clear_other_sensors(
    adapter, stamp, now, safety::SensorIndex::kFrontLeft);
  ASSERT_TRUE(adapter.update(
      safety::SensorIndex::kFrontLeft,
      scan("olei_front_left", stamp, 0.0F, 1.5F), stamp, now).accepted);

  const auto held = adapter.evaluate(
    now, safety::TravelDirection::kForward, safety::LoadState::kEmpty);
  EXPECT_FALSE(held.motion_permitted);
  EXPECT_EQ(held.hard_hold_mask, safety::kFrontObstacleHold);
  EXPECT_GT(held.gate_revision, 0U);
}

TEST(OleiScanAdapter, ExactTargetPalletPointIsFiltered)
{
  TestConfig source;
  auto & left = source.sensors.olei_near_field.sensors[0];
  left.extrinsic.xyz_m = {0.0, 0.0, 0.0};
  left.extrinsic.rpy_rad = {0.0, 0.0, 0.0};
  left.fixed_echo_sectors.clear();
  safety::OleiScanAdapter adapter(source.sensors, source.vehicle);
  const auto now = safety::OleiScanAdapter::TimePoint{1000s};
  const auto stamp_value = ros_time(100);
  update_clear_other_sensors(
    adapter, stamp_value, now, safety::SensorIndex::kFrontLeft);
  const safety::TargetPalletExclusion target{1.5, 0.0, 0.0, 0.61, 0.71};
  const auto update = adapter.update(
    safety::SensorIndex::kFrontLeft,
    scan("olei_front_left", stamp_value, 0.0F, 1.5F),
    stamp_value, now, target);
  ASSERT_TRUE(update.accepted);
  EXPECT_EQ(update.target_pallet_filtered_count, 1U);
  EXPECT_EQ(update.output_point_count, 0U);
  EXPECT_TRUE(adapter.evaluate(
      now, safety::TravelDirection::kForward,
      safety::LoadState::kEmpty).motion_permitted);
}

TEST(OleiScanAdapter, DuplicateOrFutureSourceStampFailsClosed)
{
  const TestConfig source;
  safety::OleiScanAdapter adapter(source.sensors, source.vehicle);
  const auto now = safety::OleiScanAdapter::TimePoint{1000s};
  const auto stamp = ros_time(100);
  ASSERT_TRUE(adapter.update(
      safety::SensorIndex::kFork, scan("olei_fork", stamp), stamp, now).accepted);

  const auto duplicate = adapter.update(
    safety::SensorIndex::kFork, scan("olei_fork", stamp), stamp, now + 1ms);
  EXPECT_FALSE(duplicate.accepted);
  EXPECT_EQ(duplicate.reason, safety::ScanRejectReason::kSourceStampRegressed);

  safety::OleiScanAdapter future_adapter(source.sensors, source.vehicle);
  const auto future = future_adapter.update(
    safety::SensorIndex::kFrontLeft, scan("olei_front_left", ros_time(101)),
    stamp, now);
  EXPECT_FALSE(future.accepted);
  EXPECT_EQ(future.reason, safety::ScanRejectReason::kSourceStampInFuture);
}

TEST(OleiScanAdapter, EmptyScanCannotClaimClearSpace)
{
  const TestConfig source;
  safety::OleiScanAdapter adapter(source.sensors, source.vehicle);
  const auto now = safety::OleiScanAdapter::TimePoint{1000s};
  const auto stamp = ros_time(100);
  auto empty = scan("olei_fork", stamp);
  empty.ranges.clear();

  const auto rejected = adapter.update(
    safety::SensorIndex::kFork, empty, stamp, now);
  EXPECT_FALSE(rejected.accepted);
  EXPECT_EQ(rejected.reason, safety::ScanRejectReason::kInvalidScanGeometry);
  const auto held = adapter.evaluate(
    now, safety::TravelDirection::kForward, safety::LoadState::kEmpty);
  EXPECT_NE(held.hard_hold_mask & safety::kForkStaleHold, 0U);
}

TEST(OleiScanAdapter, ConfigurationContradictionsAreRejected)
{
  TestConfig source;
  source.sensors.olei_near_field.localization_source = true;
  EXPECT_THROW(
    safety::OleiScanAdapter(source.sensors, source.vehicle), std::invalid_argument);

  TestConfig mismatched_margin;
  mismatched_margin.sensors.olei_near_field.vehicle_self_filter_margin_m = 0.06;
  EXPECT_THROW(
    safety::OleiScanAdapter(mismatched_margin.sensors, mismatched_margin.vehicle),
    std::invalid_argument);
}
