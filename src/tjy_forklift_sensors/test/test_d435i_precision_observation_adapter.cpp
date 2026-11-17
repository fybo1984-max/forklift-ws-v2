#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>

#include "tjy_forklift_interfaces/msg/pallet_face_observation.hpp"
#include "tjy_forklift_sensors/d435i_precision_observation_adapter.hpp"
#include "tjy_forklift_sensors/sensor_config.hpp"

namespace sensors = tjy_forklift_sensors;

namespace
{

using namespace std::chrono_literals;
using Face = tjy_forklift_interfaces::msg::PalletFaceObservation;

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

Face sample(
  std::int32_t seconds, std::uint64_t revision,
  double longitudinal = -1.20, double lateral = 0.01,
  double heading = 0.005)
{
  Face output;
  output.header.frame_id = "base_footprint";
  output.header.stamp.sec = seconds;
  output.observation_revision = revision;
  output.longitudinal_m = longitudinal;
  output.lateral_m = lateral;
  output.yaw_rad = heading;
  output.valid = true;
  output.status_detail = "accepted";
  return output;
}

sensors::D435iPrecisionAdapterConfig enabled_config()
{
  return {
    true,
    "base_footprint",
    600ms,
    sensors::D435iDesiredFaceTarget{-1.25, 0.0, 0.0}};
}

}  // namespace

TEST(D435iPrecisionObservationAdapter, ExplicitDisabledGateRejectsObservations)
{
  auto parsed = sensors::parse_sensor_configuration_text(baseline());
  parsed.d435i.precision_docking_enabled = false;
  const auto config = sensors::make_d435i_precision_adapter_config(parsed);
  EXPECT_FALSE(config.enabled);
  EXPECT_EQ(config.expected_frame_id, "base_footprint");
  EXPECT_EQ(config.source_timeout, 600ms);
  ASSERT_TRUE(config.desired_face.has_value());
  EXPECT_DOUBLE_EQ(config.desired_face->longitudinal_m, -0.555);
  EXPECT_DOUBLE_EQ(config.desired_face->lateral_m, 0.0);
  EXPECT_DOUBLE_EQ(config.desired_face->yaw_rad, 0.0);

  sensors::D435iPrecisionObservationAdapter adapter(config);
  adapter.set_lifecycle_active(true, sensors::D435iPrecisionObservationAdapter::TimePoint(1s));
  EXPECT_EQ(adapter.snapshot().state, sensors::PrecisionObservationState::kDisabled);
  EXPECT_FALSE(adapter.observe(
    sample(1, 1U), sensors::D435iPrecisionObservationAdapter::TimePoint(1100ms)));
  EXPECT_FALSE(adapter.snapshot().message.valid);

  auto incomplete = config;
  incomplete.enabled = true;
  incomplete.desired_face.reset();
  EXPECT_THROW(
    {
      sensors::D435iPrecisionObservationAdapter invalid_adapter(incomplete);
      static_cast<void>(invalid_adapter);
    },
    std::invalid_argument);
}

TEST(D435iPrecisionObservationAdapter, ConvertsTypedFacePoseAndExpiresAtLeaseBoundary)
{
  sensors::D435iPrecisionObservationAdapter adapter(enabled_config());
  const auto start = sensors::D435iPrecisionObservationAdapter::TimePoint(10s);
  adapter.set_lifecycle_active(true, start);
  const auto awaiting_revision = adapter.snapshot().message.observation_revision;
  ASSERT_TRUE(adapter.observe(sample(100, 7U), start + 10ms));
  const auto fresh = adapter.snapshot();
  EXPECT_EQ(fresh.state, sensors::PrecisionObservationState::kFresh);
  EXPECT_TRUE(fresh.message.valid);
  EXPECT_GT(fresh.message.observation_revision, awaiting_revision);
  EXPECT_NEAR(fresh.message.longitudinal_error_m, 0.05, 1e-12);
  EXPECT_DOUBLE_EQ(fresh.message.lateral_error_m, 0.01);
  EXPECT_DOUBLE_EQ(fresh.message.heading_error_rad, 0.005);

  EXPECT_EQ(adapter.tick(start + 609ms).state, sensors::PrecisionObservationState::kFresh);
  const auto stale = adapter.tick(start + 610ms);
  EXPECT_EQ(stale.state, sensors::PrecisionObservationState::kStale);
  EXPECT_FALSE(stale.message.valid);
  EXPECT_GT(stale.message.observation_revision, fresh.message.observation_revision);
  EXPECT_DOUBLE_EQ(stale.message.longitudinal_error_m, 0.0);
}

TEST(D435iPrecisionObservationAdapter, DetectorRejectionWithdrawsGeometryAndCanRecover)
{
  sensors::D435iPrecisionObservationAdapter adapter(enabled_config());
  const auto now = sensors::D435iPrecisionObservationAdapter::TimePoint(20s);
  adapter.set_lifecycle_active(true, now);
  ASSERT_TRUE(adapter.observe(sample(200, 1U), now + 1ms));

  auto rejected = sample(201, 2U);
  rejected.valid = false;
  rejected.status_detail = "insufficient visible width";
  EXPECT_FALSE(adapter.observe(rejected, now + 2ms));
  EXPECT_EQ(adapter.snapshot().state, sensors::PrecisionObservationState::kSourceUnavailable);
  EXPECT_FALSE(adapter.snapshot().message.valid);
  EXPECT_EQ(adapter.snapshot().message.status_detail, "insufficient visible width");

  EXPECT_TRUE(adapter.observe(sample(202, 3U), now + 3ms));
  EXPECT_EQ(adapter.snapshot().state, sensors::PrecisionObservationState::kFresh);
}

TEST(D435iPrecisionObservationAdapter, ReplayMisframeAndInvalidNumbersLatchFault)
{
  const auto now = sensors::D435iPrecisionObservationAdapter::TimePoint(30s);
  sensors::D435iPrecisionObservationAdapter replay(enabled_config());
  replay.set_lifecycle_active(true, now);
  ASSERT_TRUE(replay.observe(sample(300, 10U), now + 1ms));
  EXPECT_FALSE(replay.observe(sample(301, 10U), now + 2ms));
  EXPECT_EQ(replay.snapshot().state, sensors::PrecisionObservationState::kFault);

  sensors::D435iPrecisionObservationAdapter frame(enabled_config());
  frame.set_lifecycle_active(true, now);
  auto wrong_frame = sample(302, 1U);
  wrong_frame.header.frame_id = "d435i_link";
  EXPECT_FALSE(frame.observe(wrong_frame, now + 1ms));
  EXPECT_EQ(frame.snapshot().state, sensors::PrecisionObservationState::kFault);

  sensors::D435iPrecisionObservationAdapter invalid(enabled_config());
  invalid.set_lifecycle_active(true, now);
  auto non_finite = sample(303, 1U);
  non_finite.lateral_m = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(invalid.observe(non_finite, now + 1ms));
  EXPECT_EQ(invalid.snapshot().state, sensors::PrecisionObservationState::kFault);
}

TEST(D435iPrecisionObservationAdapter, ClockRegressionAndReactivationFailClosed)
{
  const auto now = sensors::D435iPrecisionObservationAdapter::TimePoint(40s);
  sensors::D435iPrecisionObservationAdapter regressed(enabled_config());
  regressed.set_lifecycle_active(true, now);
  ASSERT_TRUE(regressed.observe(sample(400, 1U), now + 10ms));
  EXPECT_EQ(regressed.tick(now).state, sensors::PrecisionObservationState::kFault);

  sensors::D435iPrecisionObservationAdapter reactivated(enabled_config());
  reactivated.set_lifecycle_active(true, now);
  ASSERT_TRUE(reactivated.observe(sample(401, 1U), now + 1ms));
  reactivated.set_lifecycle_active(false, now + 2ms);
  reactivated.set_lifecycle_active(true, now + 3ms);
  EXPECT_EQ(
    reactivated.snapshot().state,
    sensors::PrecisionObservationState::kAwaitingObservation);
  EXPECT_FALSE(reactivated.observe(sample(402, 1U), now + 4ms));
  EXPECT_EQ(reactivated.snapshot().state, sensors::PrecisionObservationState::kFault);
}
