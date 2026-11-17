#include <chrono>
#include <limits>

#include <gtest/gtest.h>

#include "tjy_forklift_hardware/safety_context_adapter.hpp"

namespace hw = tjy_forklift_hardware;
namespace interfaces = tjy_forklift_interfaces::msg;
using namespace std::chrono_literals;

namespace
{

interfaces::MissionLoadState load(
  std::uint64_t epoch, std::uint64_t revision, std::uint8_t state)
{
  interfaces::MissionLoadState result;
  result.header.frame_id = "base_footprint";
  result.task_epoch = epoch;
  result.mission_revision = revision;
  result.load_state = state;
  return result;
}

hw::IntentEnvelope motion(
  hw::IntentSource source, std::uint64_t epoch, std::uint64_t sequence,
  double linear_x_mps)
{
  return {source, epoch, sequence, hw::BaseMotionIntent{linear_x_mps, 0.0}};
}

}  // namespace

TEST(SafetyContextAdapter, UsesOnlyOwnerAcceptedIntentAndDurableLoadState)
{
  const hw::MonotonicTime start{};
  hw::SafetyContextAdapter adapter("base_footprint", 250ms);

  auto context = adapter.message(start);
  EXPECT_TRUE(context.source_valid);
  EXPECT_EQ(context.direction, interfaces::SafetyContext::DIRECTION_UNKNOWN);
  EXPECT_EQ(context.load_state, interfaces::SafetyContext::LOAD_UNKNOWN);
  ASSERT_TRUE(adapter.observe_authority(
      hw::ControlAuthority::kNavigation, 4U, true, start + 1ms));
  ASSERT_TRUE(adapter.observe_mission_load(
      load(1U, 0U, interfaces::MissionLoadState::LOAD_EMPTY), start + 2ms));
  const auto accepted = motion(hw::IntentSource::kNavigation, 4U, 1U, 0.2);
  ASSERT_TRUE(adapter.observe_intent(
      accepted, hw::SubmitResult::kAccepted, start + 3ms));

  context = adapter.message(start + 4ms);
  EXPECT_EQ(context.direction, interfaces::SafetyContext::DIRECTION_FORWARD);
  EXPECT_EQ(context.load_state, interfaces::SafetyContext::LOAD_EMPTY);
  EXPECT_TRUE(context.source_valid);
  const auto active_revision = context.context_revision;

  // Owner idempotence does not renew the intent lease. Mission heartbeat does
  // renew its separate load lease without changing context_revision.
  ASSERT_TRUE(adapter.observe_intent(
      accepted, hw::SubmitResult::kIdempotent, start + 200ms));
  ASSERT_TRUE(adapter.observe_mission_load(
      load(1U, 0U, interfaces::MissionLoadState::LOAD_EMPTY), start + 200ms));
  context = adapter.message(start + 253ms);
  EXPECT_EQ(context.direction, interfaces::SafetyContext::DIRECTION_UNKNOWN);
  EXPECT_EQ(context.load_state, interfaces::SafetyContext::LOAD_EMPTY);
  EXPECT_GT(context.context_revision, active_revision);
}

TEST(SafetyContextAdapter, AuthorityHandoffNeedsANewMatchingAcceptedIntent)
{
  const hw::MonotonicTime start{};
  hw::SafetyContextAdapter adapter("base_footprint", 250ms);
  ASSERT_TRUE(adapter.observe_authority(
      hw::ControlAuthority::kNavigation, 1U, true, start));
  ASSERT_TRUE(adapter.observe_intent(
      motion(hw::IntentSource::kNavigation, 1U, 1U, 0.1),
      hw::SubmitResult::kAccepted, start + 1ms));
  EXPECT_EQ(
    adapter.message(start + 2ms).direction,
    interfaces::SafetyContext::DIRECTION_FORWARD);

  ASSERT_TRUE(adapter.observe_authority(
      hw::ControlAuthority::kDocking, 2U, true, start + 3ms));
  EXPECT_EQ(
    adapter.message(start + 4ms).direction,
    interfaces::SafetyContext::DIRECTION_UNKNOWN);
  ASSERT_TRUE(adapter.observe_intent(
      motion(hw::IntentSource::kDocking, 2U, 1U, -0.04),
      hw::SubmitResult::kAccepted, start + 5ms));
  EXPECT_EQ(
    adapter.message(start + 6ms).direction,
    interfaces::SafetyContext::DIRECTION_REVERSE);
}

TEST(SafetyContextAdapter, IgnoresDelayedIntentFromPreviousAuthorityEpoch)
{
  const hw::MonotonicTime start{};
  hw::SafetyContextAdapter adapter("base_footprint", 250ms);
  ASSERT_TRUE(adapter.observe_authority(
      hw::ControlAuthority::kNavigation, 1U, true, start));
  ASSERT_TRUE(adapter.observe_intent(
      motion(hw::IntentSource::kNavigation, 1U, 1U, 0.1),
      hw::SubmitResult::kAccepted, start + 1ms));
  ASSERT_TRUE(adapter.observe_authority(
      hw::ControlAuthority::kDocking, 2U, true, start + 2ms));

  EXPECT_TRUE(adapter.observe_intent(
      motion(hw::IntentSource::kNavigation, 1U, 2U, 0.0),
      hw::SubmitResult::kRejectedNoAuthority, start + 3ms));
  EXPECT_FALSE(adapter.fault_latched());
  EXPECT_EQ(
    adapter.message(start + 4ms).direction,
    interfaces::SafetyContext::DIRECTION_UNKNOWN);
}

TEST(SafetyContextAdapter, NoneAuthorityIsKnownStationary)
{
  const hw::MonotonicTime start{};
  hw::SafetyContextAdapter adapter("base_footprint", 250ms);
  ASSERT_TRUE(adapter.observe_authority(
      hw::ControlAuthority::kNone, 1U, true, start));
  const auto context = adapter.message(start);
  EXPECT_EQ(
    context.direction, interfaces::SafetyContext::DIRECTION_STATIONARY);
  EXPECT_TRUE(context.source_valid);
}

TEST(SafetyContextAdapter, RejectedOrContradictoryOwnerEvidenceLatchesFault)
{
  const hw::MonotonicTime start{};
  hw::SafetyContextAdapter adapter("base_footprint", 250ms);
  ASSERT_TRUE(adapter.observe_authority(
      hw::ControlAuthority::kNavigation, 1U, true, start));
  EXPECT_FALSE(adapter.observe_intent(
      motion(hw::IntentSource::kDocking, 1U, 1U, -0.1),
      hw::SubmitResult::kRejectedSource, start + 1ms));
  auto context = adapter.message(start + 2ms);
  EXPECT_FALSE(context.source_valid);
  EXPECT_NE(
    context.source_fault_mask & interfaces::SafetyContext::SOURCE_FAULT_INTENT,
    0U);
  EXPECT_EQ(context.direction, interfaces::SafetyContext::DIRECTION_UNKNOWN);

  // Later nominal evidence cannot erase an owner/input contradiction.
  EXPECT_FALSE(adapter.observe_authority(
      hw::ControlAuthority::kDocking, 2U, true, start + 3ms));
  EXPECT_TRUE(adapter.fault_latched());
}

TEST(SafetyContextAdapter, ImpossibleAcceptedPayloadIsAnInternalOwnerContradiction)
{
  const hw::MonotonicTime start{};
  hw::SafetyContextAdapter adapter("base_footprint", 250ms);
  ASSERT_TRUE(adapter.observe_authority(
      hw::ControlAuthority::kNavigation, 1U, true, start));
  auto invalid = motion(hw::IntentSource::kNavigation, 1U, 1U,
      std::numeric_limits<double>::quiet_NaN());
  EXPECT_FALSE(adapter.observe_intent(
      invalid, hw::SubmitResult::kAccepted, start + 1ms));
  EXPECT_NE(
    adapter.message(start + 2ms).source_fault_mask &
    interfaces::SafetyContext::SOURCE_FAULT_INTENT, 0U);
}

TEST(SafetyContextAdapter, PredecodeFaultIsVisibleToTheSafetyConsumer)
{
  const hw::MonotonicTime start{};
  hw::SafetyContextAdapter adapter("base_footprint", 250ms);
  EXPECT_FALSE(adapter.report_source_fault(
      interfaces::SafetyContext::SOURCE_FAULT_AUTHORITY, start));
  const auto context = adapter.message(start);
  EXPECT_FALSE(context.source_valid);
  EXPECT_NE(
    context.source_fault_mask &
    interfaces::SafetyContext::SOURCE_FAULT_AUTHORITY, 0U);
  EXPECT_GT(context.context_revision, 0U);
}

TEST(SafetyContextAdapter, MissionRegressionConflictAndClockRegressionFailClosed)
{
  const hw::MonotonicTime start{};
  hw::SafetyContextAdapter load_adapter("base_footprint", 250ms);
  ASSERT_TRUE(load_adapter.observe_mission_load(
      load(3U, 7U, interfaces::MissionLoadState::LOAD_LOADED), start + 1ms));
  EXPECT_FALSE(load_adapter.observe_mission_load(
      load(3U, 6U, interfaces::MissionLoadState::LOAD_LOADED), start + 2ms));
  auto context = load_adapter.message(start + 3ms);
  EXPECT_FALSE(context.source_valid);
  EXPECT_NE(
    context.source_fault_mask &
    interfaces::SafetyContext::SOURCE_FAULT_LOAD_STATE, 0U);

  hw::SafetyContextAdapter conflict("base_footprint", 250ms);
  ASSERT_TRUE(conflict.observe_mission_load(
      load(3U, 7U, interfaces::MissionLoadState::LOAD_EMPTY), start + 1ms));
  EXPECT_FALSE(conflict.observe_mission_load(
      load(3U, 7U, interfaces::MissionLoadState::LOAD_LOADED), start + 2ms));

  hw::SafetyContextAdapter clock("base_footprint", 250ms);
  ASSERT_TRUE(clock.observe_authority(
      hw::ControlAuthority::kNone, 1U, true, start + 2ms));
  EXPECT_FALSE(clock.observe_mission_load(
      load(1U, 0U, interfaces::MissionLoadState::LOAD_EMPTY), start + 1ms));
  EXPECT_NE(
    clock.message(start + 3ms).source_fault_mask &
    interfaces::SafetyContext::SOURCE_FAULT_CLOCK, 0U);
}

TEST(SafetyContextAdapter, RejectsInvalidConstruction)
{
  EXPECT_THROW(
    static_cast<void>(hw::SafetyContextAdapter("", 250ms)),
    std::invalid_argument);
  EXPECT_THROW(
    static_cast<void>(hw::SafetyContextAdapter("base_footprint", 0ns)),
    std::invalid_argument);
}
