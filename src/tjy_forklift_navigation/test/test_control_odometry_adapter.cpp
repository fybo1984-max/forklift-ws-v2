#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "tjy_forklift_navigation/control_odometry_adapter.hpp"

namespace navigation = tjy_forklift_navigation;
namespace interfaces = tjy_forklift_interfaces::msg;
using namespace std::chrono_literals;

namespace
{

navigation::ControlOdometryConfig config()
{
  return {"base_footprint", 0.875911, std::acos(-1.0) / 4.0, 0.30, 500ms};
}

interfaces::HardwareFeedback healthy(
  std::uint64_t feedback_revision, double wheel_speed_mps,
  double steering_angle_rad, std::int32_t stamp_nanosec = 1)
{
  interfaces::HardwareFeedback output;
  output.header.frame_id = "base_footprint";
  output.header.stamp.sec = 1;
  output.header.stamp.nanosec = static_cast<std::uint32_t>(stamp_nanosec);
  output.traction_valid = true;
  output.traction_speed_mps = wheel_speed_mps;
  output.steering_valid = true;
  output.steering_angle_rad = steering_angle_rad;
  output.controller_fault_valid = true;
  output.drive_lift_link_state = interfaces::HardwareFeedback::LINK_ERROR_ACTIVE;
  output.steering_link_state = interfaces::HardwareFeedback::LINK_ERROR_ACTIVE;
  output.feedback_revision = feedback_revision;
  output.health_revision = feedback_revision;
  return output;
}

}  // namespace

TEST(ControlOdometryAdapter, DerivesBaseTwistFromDrivenWheelAndSteering)
{
  navigation::ControlOdometryAdapter adapter(config());
  const auto start = navigation::ControlOdometryAdapter::TimePoint{} + 1s;
  const double steering = 10.0 * std::acos(-1.0) / 180.0;
  const auto forward = adapter.observe(healthy(1U, 0.20, steering), start);
  ASSERT_TRUE(forward.publish);
  EXPECT_NEAR(forward.linear_x_mps, 0.20 * std::cos(steering), 1.0e-12);
  EXPECT_NEAR(
    forward.angular_z_rad_s,
    forward.linear_x_mps * std::tan(steering) / 0.875911, 1.0e-12);

  const auto reverse = adapter.observe(
    healthy(2U, -0.20, steering, 2), start + 10ms);
  ASSERT_TRUE(reverse.publish);
  EXPECT_LT(reverse.linear_x_mps, 0.0);
  EXPECT_LT(reverse.angular_z_rad_s, 0.0);
}

TEST(ControlOdometryAdapter, HealthAndEnvelopeHoldsRecoverOnlyOnNewFeedback)
{
  navigation::ControlOdometryAdapter adapter(config());
  const auto start = navigation::ControlOdometryAdapter::TimePoint{} + 1s;
  auto held = healthy(1U, 0.10, 0.0);
  held.transient_health_reasons = 1U;
  EXPECT_FALSE(adapter.observe(held, start).publish);

  auto recovered = healthy(2U, 0.10, 0.0, 2);
  EXPECT_TRUE(adapter.observe(recovered, start + 1ms).publish);

  auto docking_angle = healthy(3U, 0.0, std::acos(-1.0) / 2.0, 3);
  const auto outside = adapter.observe(docking_angle, start + 2ms);
  EXPECT_FALSE(outside.publish);
  EXPECT_EQ(outside.issue, navigation::ControlOdometryIssue::kSteeringEnvelope);
  EXPECT_TRUE(adapter.observe(healthy(4U, 0.0, 0.0, 4), start + 3ms).publish);

  auto unavailable = healthy(5U, 0.0, 0.0, 5);
  unavailable.steering_link_state = interfaces::HardwareFeedback::LINK_BUS_OFF;
  const auto link_hold = adapter.observe(unavailable, start + 4ms);
  EXPECT_FALSE(link_hold.publish);
  EXPECT_EQ(link_hold.issue, navigation::ControlOdometryIssue::kLinkUnavailable);
}

TEST(ControlOdometryAdapter, FreshnessValidityMayChangeAtSameFeedbackRevision)
{
  navigation::ControlOdometryAdapter adapter(config());
  const auto start = navigation::ControlOdometryAdapter::TimePoint{} + 1s;
  ASSERT_TRUE(adapter.observe(healthy(1U, 0.10, 0.0), start).publish);

  auto stale = healthy(1U, 0.10, 0.0, 2);
  stale.health_revision = 2U;
  stale.traction_valid = false;
  stale.transient_health_reasons = 1U;
  stale.transient_stale_feedback_mask = 1U;
  const auto held = adapter.observe(stale, start + 100ms);
  EXPECT_FALSE(held.publish);
  EXPECT_FALSE(held.fault_latched);

  // Validity is owned by health_revision, not by the raw feedback revision.
  // A health-only recovery may therefore restore the still-fresh measurement.
  auto recovered_sample = healthy(1U, 0.10, 0.0, 3);
  recovered_sample.health_revision = 3U;
  const auto recovered = adapter.observe(recovered_sample, start + 200ms);
  EXPECT_TRUE(recovered.publish);
  EXPECT_FALSE(recovered.fault_latched);
}

TEST(ControlOdometryAdapter, DuplicateRevisionCannotRenewFeedbackLease)
{
  navigation::ControlOdometryAdapter adapter(config());
  const auto start = navigation::ControlOdometryAdapter::TimePoint{} + 1s;
  const auto sample = healthy(1U, 0.10, 0.0);
  ASSERT_TRUE(adapter.observe(sample, start).publish);
  auto duplicate = sample;
  duplicate.header.stamp.nanosec = 2U;
  EXPECT_TRUE(adapter.observe(duplicate, start + 400ms).publish);
  const auto stale = adapter.evaluate(start + 500ms);
  EXPECT_FALSE(stale.publish);
  EXPECT_EQ(stale.issue, navigation::ControlOdometryIssue::kNoFreshFeedback);
}

TEST(ControlOdometryAdapter, LinkWarningAndMonotonicCountersDoNotRequireGateRevision)
{
  navigation::ControlOdometryAdapter adapter(config());
  const auto start = navigation::ControlOdometryAdapter::TimePoint{} + 1s;
  auto initial = healthy(1U, 0.10, 0.0);
  initial.drive_lift_counters = {1U, 2U, 3U};
  ASSERT_TRUE(adapter.observe(initial, start).publish);

  auto warning = initial;
  warning.header.stamp.nanosec = 2U;
  warning.drive_lift_link_state = interfaces::HardwareFeedback::LINK_ERROR_WARNING;
  warning.drive_lift_counters = {2U, 2U, 3U};
  const auto allowed = adapter.observe(warning, start + 1ms);
  EXPECT_TRUE(allowed.publish);
  EXPECT_FALSE(allowed.fault_latched);

  auto regressed = warning;
  regressed.header.stamp.nanosec = 3U;
  regressed.drive_lift_counters[0] = 1U;
  const auto rejected = adapter.observe(regressed, start + 2ms);
  EXPECT_FALSE(rejected.publish);
  EXPECT_TRUE(rejected.fault_latched);
}

TEST(ControlOdometryAdapter, ConflictingDuplicateAndRegressionsLatchFault)
{
  navigation::ControlOdometryAdapter conflict(config());
  const auto start = navigation::ControlOdometryAdapter::TimePoint{} + 1s;
  ASSERT_TRUE(conflict.observe(healthy(2U, 0.10, 0.0), start).publish);
  EXPECT_FALSE(conflict.observe(healthy(2U, 0.20, 0.0, 2), start + 1ms).publish);
  const auto after_new_sample = conflict.observe(
    healthy(3U, 0.20, 0.0, 3), start + 2ms);
  EXPECT_FALSE(after_new_sample.publish);
  EXPECT_TRUE(after_new_sample.fault_latched);

  navigation::ControlOdometryAdapter regression(config());
  ASSERT_TRUE(regression.observe(healthy(2U, 0.0, 0.0), start + 2ms).publish);
  const auto regressed = regression.observe(
    healthy(1U, 0.0, 0.0, 2), start + 3ms);
  EXPECT_FALSE(regressed.publish);
  EXPECT_TRUE(regressed.fault_latched);
}

TEST(ControlOdometryAdapter, RejectsMalformedSamplesWithoutPublishingFakeZero)
{
  navigation::ControlOdometryAdapter adapter(config());
  const auto start = navigation::ControlOdometryAdapter::TimePoint{} + 1s;
  auto malformed = healthy(1U, 0.0, 0.0);
  malformed.traction_speed_mps = std::numeric_limits<double>::infinity();
  const auto result = adapter.observe(malformed, start);
  EXPECT_FALSE(result.publish);
  EXPECT_TRUE(result.fault_latched);
  EXPECT_EQ(result.issue, navigation::ControlOdometryIssue::kMalformedFeedback);
  EXPECT_DOUBLE_EQ(result.linear_x_mps, 0.0);
  EXPECT_DOUBLE_EQ(result.angular_z_rad_s, 0.0);
}

TEST(ControlOdometryAdapter, RejectsUnsafeConfiguration)
{
  auto invalid = config();
  invalid.feedback_timeout = 0ns;
  EXPECT_THROW(
    navigation::ControlOdometryAdapter bad(invalid), std::invalid_argument);
  invalid = config();
  invalid.maximum_steering_angle_rad = std::acos(-1.0) / 2.0;
  EXPECT_THROW(
    navigation::ControlOdometryAdapter bad(invalid), std::invalid_argument);
}

TEST(ControlOdometryAdapter, EmptyStartupFeedbackWaitsForFirstMeasurement)
{
  navigation::ControlOdometryAdapter adapter(config());
  const auto start = navigation::ControlOdometryAdapter::TimePoint{} + 1s;
  interfaces::HardwareFeedback boot;
  boot.header.frame_id = "base_footprint";
  boot.header.stamp.sec = 1;
  const auto waiting = adapter.observe(boot, start);
  EXPECT_FALSE(waiting.publish);
  EXPECT_FALSE(waiting.fault_latched);
  EXPECT_TRUE(adapter.observe(healthy(1U, 0.0, 0.0, 1), start + 3ms).publish);
}

TEST(ControlOdometryAdapter, FirstChannelArrivalCanChangeValidityWithoutHealthTransition)
{
  navigation::ControlOdometryAdapter adapter(config());
  const auto start = navigation::ControlOdometryAdapter::TimePoint{} + 1s;
  auto partial = healthy(1U, 0.0, 0.0);
  partial.steering_valid = false;
  EXPECT_FALSE(adapter.observe(partial, start).publish);
  auto complete = healthy(2U, 0.0, 0.0, 2);
  complete.health_revision = partial.health_revision;
  EXPECT_TRUE(adapter.observe(complete, start + 3ms).publish);
  auto contradictory = complete;
  contradictory.steering_valid = false;
  EXPECT_TRUE(adapter.observe(contradictory, start + 4ms).fault_latched);
}
