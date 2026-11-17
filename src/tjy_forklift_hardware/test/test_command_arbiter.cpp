#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>

#include "tjy_forklift_hardware/command_arbiter.hpp"

namespace hw = tjy_forklift_hardware;
using namespace std::chrono_literals;

namespace
{

const hw::MonotonicTime kStart{};

hw::GateSnapshot ready_gates()
{
  return {true, true, true, true, 0U, 1U, true};
}

hw::IntentEnvelope navigation(std::uint64_t sequence, double speed = 0.2)
{
  return {
    hw::IntentSource::kNavigation, 1U, sequence,
    hw::BaseMotionIntent{speed, 0.0}};
}

hw::CommandArbiter ready_navigation_arbiter()
{
  hw::CommandArbiter arbiter({100ms});
  EXPECT_TRUE(arbiter.set_authority(hw::ControlAuthority::kNavigation, 1U));
  EXPECT_EQ(
    arbiter.evaluate(ready_gates(), kStart).blocker,
    hw::DecisionBlocker::kAuthorityHandoff);
  return arbiter;
}

TEST(CommandArbiter, ConstructorRejectsNonPositiveTimeout)
{
  EXPECT_THROW(hw::CommandArbiter({0ns}), std::invalid_argument);
  EXPECT_THROW(hw::CommandArbiter({-1ns}), std::invalid_argument);
}

TEST(CommandArbiter, StartsParkedAndRequiresStationaryAuthorityHandoff)
{
  hw::CommandArbiter arbiter({100ms});
  auto initial = arbiter.evaluate(ready_gates(), kStart);
  EXPECT_EQ(initial.kind, hw::DecisionKind::kPark);
  EXPECT_EQ(initial.blocker, hw::DecisionBlocker::kNoAuthority);

  ASSERT_TRUE(arbiter.set_authority(hw::ControlAuthority::kNavigation, 1U));
  auto moving_feedback = ready_gates();
  moving_feedback.stationary = false;
  EXPECT_EQ(
    arbiter.evaluate(moving_feedback, kStart).blocker,
    hw::DecisionBlocker::kAuthorityHandoff);
  EXPECT_EQ(
    arbiter.evaluate(ready_gates(), kStart + 1ms).blocker,
    hw::DecisionBlocker::kAuthorityHandoff);
  EXPECT_EQ(
    arbiter.evaluate(ready_gates(), kStart + 2ms).blocker,
    hw::DecisionBlocker::kNoFreshIntent);
}

TEST(CommandArbiter, IntentReceivedBeforeFirstHandoffCannotExecuteAfterIt)
{
  hw::CommandArbiter arbiter({100ms});
  ASSERT_TRUE(arbiter.set_authority(hw::ControlAuthority::kNavigation, 1U));
  ASSERT_EQ(arbiter.submit(navigation(1U), kStart), hw::SubmitResult::kAccepted);

  // A complete hold pulse may have occurred before the arbiter established its
  // first gate-sequence baseline. Handoff invalidation still prevents replay.
  auto after_pulse = ready_gates();
  after_pulse.gate_sequence = 3U;
  EXPECT_EQ(
    arbiter.evaluate(after_pulse, kStart + 1ms).blocker,
    hw::DecisionBlocker::kAuthorityHandoff);
  EXPECT_EQ(
    arbiter.evaluate(after_pulse, kStart + 2ms).blocker,
    hw::DecisionBlocker::kNoFreshIntent);
  EXPECT_EQ(arbiter.submit(navigation(1U), kStart + 3ms), hw::SubmitResult::kIdempotent);
  EXPECT_EQ(
    arbiter.evaluate(after_pulse, kStart + 4ms).blocker,
    hw::DecisionBlocker::kNoFreshIntent);
  EXPECT_EQ(arbiter.submit(navigation(2U), kStart + 5ms), hw::SubmitResult::kAccepted);
  EXPECT_EQ(
    arbiter.evaluate(after_pulse, kStart + 6ms).kind,
    hw::DecisionKind::kBaseMotion);
}

TEST(CommandArbiter, SelectsOnlyFreshCurrentAuthorityIntent)
{
  auto arbiter = ready_navigation_arbiter();
  EXPECT_EQ(arbiter.submit(navigation(1U), kStart + 1ms), hw::SubmitResult::kAccepted);
  auto selected = arbiter.evaluate(ready_gates(), kStart + 99ms);
  EXPECT_EQ(selected.kind, hw::DecisionKind::kBaseMotion);
  EXPECT_EQ(selected.sequence, 1U);

  auto boundary = arbiter.evaluate(ready_gates(), kStart + 101ms);
  EXPECT_EQ(boundary.kind, hw::DecisionKind::kPark);
  EXPECT_EQ(boundary.blocker, hw::DecisionBlocker::kNoFreshIntent);
}

TEST(CommandArbiter, EqualSequenceIsIdempotentButCannotRefreshAge)
{
  auto arbiter = ready_navigation_arbiter();
  const auto intent = navigation(4U);
  ASSERT_EQ(arbiter.submit(intent, kStart), hw::SubmitResult::kAccepted);
  EXPECT_EQ(arbiter.submit(intent, kStart + 90ms), hw::SubmitResult::kIdempotent);
  EXPECT_EQ(
    arbiter.evaluate(ready_gates(), kStart + 100ms).blocker,
    hw::DecisionBlocker::kNoFreshIntent);
}

TEST(CommandArbiter, ReplayAndChangedDuplicateLatchConflict)
{
  for (const bool changed_duplicate : {false, true}) {
    auto arbiter = ready_navigation_arbiter();
    ASSERT_EQ(arbiter.submit(navigation(2U), kStart), hw::SubmitResult::kAccepted);
    const auto result = changed_duplicate ?
      arbiter.submit(navigation(2U, 0.1), kStart + 1ms) :
      arbiter.submit(navigation(1U), kStart + 1ms);
    EXPECT_EQ(
      result, changed_duplicate ? hw::SubmitResult::kRejectedConflict :
      hw::SubmitResult::kRejectedReplay);
    EXPECT_TRUE(arbiter.conflict_latched());
    EXPECT_EQ(
      arbiter.evaluate(ready_gates(), kStart + 2ms).blocker,
      hw::DecisionBlocker::kConflictLatched);
  }
}

TEST(CommandArbiter, CompetingMovementSourceLatchesInsteadOfWinning)
{
  auto arbiter = ready_navigation_arbiter();
  ASSERT_EQ(arbiter.submit(navigation(1U), kStart), hw::SubmitResult::kAccepted);
  const hw::IntentEnvelope docking{
    hw::IntentSource::kDocking, 1U, 1U, hw::BaseMotionIntent{0.03, 0.0}};
  EXPECT_EQ(arbiter.submit(docking, kStart + 1ms), hw::SubmitResult::kRejectedSource);
  EXPECT_TRUE(arbiter.conflict_latched());
  EXPECT_EQ(
    arbiter.evaluate(ready_gates(), kStart + 2ms).kind,
    hw::DecisionKind::kPark);
}

TEST(CommandArbiter, DelayedPreviousEpochIntentIsDroppedDuringAuthorityHandoff)
{
  auto arbiter = ready_navigation_arbiter();
  ASSERT_EQ(arbiter.submit(navigation(1U), kStart), hw::SubmitResult::kAccepted);
  ASSERT_TRUE(arbiter.set_authority(hw::ControlAuthority::kDocking, 2U));

  // Nav2发布队列里旧权限代的最后一个PARK可能晚于权限确认到达。它没有
  // 当前执行权，必须被安静丢弃，不能阻断新的Pivot动作。
  const hw::IntentEnvelope delayed_navigation_park{
    hw::IntentSource::kNavigation, 1U, 2U, hw::ParkIntent{}};
  EXPECT_EQ(
    arbiter.submit(delayed_navigation_park, kStart + 1ms),
    hw::SubmitResult::kRejectedNoAuthority);
  EXPECT_FALSE(arbiter.conflict_latched());

  const hw::IntentEnvelope docking_park{
    hw::IntentSource::kDocking, 2U, 1U, hw::ParkIntent{}};
  EXPECT_EQ(
    arbiter.submit(docking_park, kStart + 2ms), hw::SubmitResult::kAccepted);
}

TEST(CommandArbiter, SafetyHoldInvalidatesCachedMotionAndRequiresNewSequence)
{
  auto arbiter = ready_navigation_arbiter();
  ASSERT_EQ(arbiter.submit(navigation(1U), kStart), hw::SubmitResult::kAccepted);
  auto held = ready_gates();
  held.hard_hold_mask = 1U;
  EXPECT_EQ(
    arbiter.evaluate(held, kStart + 1ms).blocker,
    hw::DecisionBlocker::kHardHold);
  EXPECT_EQ(
    arbiter.evaluate(ready_gates(), kStart + 2ms).blocker,
    hw::DecisionBlocker::kNoFreshIntent);
  EXPECT_EQ(arbiter.submit(navigation(1U), kStart + 3ms), hw::SubmitResult::kIdempotent);
  EXPECT_EQ(
    arbiter.evaluate(ready_gates(), kStart + 4ms).blocker,
    hw::DecisionBlocker::kNoFreshIntent);
  EXPECT_EQ(arbiter.submit(navigation(2U), kStart + 5ms), hw::SubmitResult::kAccepted);
  EXPECT_EQ(
    arbiter.evaluate(ready_gates(), kStart + 6ms).kind,
    hw::DecisionKind::kBaseMotion);
}

TEST(CommandArbiter, UnobservedHoldPulseStillInvalidatesByGateSequence)
{
  auto arbiter = ready_navigation_arbiter();
  ASSERT_EQ(arbiter.submit(navigation(1U), kStart + 1ms), hw::SubmitResult::kAccepted);
  EXPECT_EQ(
    arbiter.evaluate(ready_gates(), kStart + 2ms).kind,
    hw::DecisionKind::kBaseMotion);

  // Sequence 2 represented hold assertion and sequence 3 its clearing. The
  // arbiter did not evaluate during the pulse, but must still reject its cache.
  auto after_pulse = ready_gates();
  after_pulse.gate_sequence = 3U;
  EXPECT_EQ(
    arbiter.evaluate(after_pulse, kStart + 3ms).blocker,
    hw::DecisionBlocker::kGateTransition);
  EXPECT_EQ(
    arbiter.evaluate(after_pulse, kStart + 4ms).blocker,
    hw::DecisionBlocker::kNoFreshIntent);
  EXPECT_EQ(arbiter.submit(navigation(1U), kStart + 5ms), hw::SubmitResult::kIdempotent);
  EXPECT_EQ(
    arbiter.evaluate(after_pulse, kStart + 6ms).blocker,
    hw::DecisionBlocker::kNoFreshIntent);
}

TEST(CommandArbiter, OwnerAndSafetyFailuresAlwaysReturnPark)
{
  auto arbiter = ready_navigation_arbiter();
  ASSERT_EQ(arbiter.submit(navigation(1U), kStart), hw::SubmitResult::kAccepted);
  auto no_owner = ready_gates();
  no_owner.dual_owner_ready = false;
  EXPECT_EQ(
    arbiter.evaluate(no_owner, kStart + 1ms).blocker,
    hw::DecisionBlocker::kOwnerNotReady);

  ASSERT_EQ(arbiter.submit(navigation(2U), kStart + 2ms), hw::SubmitResult::kAccepted);
  auto stale_safety = ready_gates();
  stale_safety.safety_permit_fresh = false;
  EXPECT_EQ(
    arbiter.evaluate(stale_safety, kStart + 3ms).blocker,
    hw::DecisionBlocker::kSafetyPermitStale);
}

TEST(CommandArbiter, ExplicitParkIsARealDecision)
{
  auto arbiter = ready_navigation_arbiter();
  const hw::IntentEnvelope park{
    hw::IntentSource::kNavigation, 1U, 1U, hw::ParkIntent{}};
  ASSERT_EQ(arbiter.submit(park, kStart), hw::SubmitResult::kAccepted);
  const auto decision = arbiter.evaluate(ready_gates(), kStart + 1ms);
  EXPECT_EQ(decision.kind, hw::DecisionKind::kPark);
  EXPECT_EQ(decision.blocker, hw::DecisionBlocker::kExplicitPark);
  EXPECT_EQ(decision.sequence, 1U);
}

TEST(CommandArbiter, OnlyDockingAuthorityMayRequestPivot)
{
  hw::CommandArbiter docking({100ms});
  ASSERT_TRUE(docking.set_authority(hw::ControlAuthority::kDocking, 1U));
  ASSERT_EQ(
    docking.evaluate(ready_gates(), kStart).blocker,
    hw::DecisionBlocker::kAuthorityHandoff);
  const hw::IntentEnvelope pivot{
    hw::IntentSource::kDocking, 1U, 1U,
    hw::DockingPivotIntent{1.5707963267948966, 0.05}};
  ASSERT_EQ(docking.submit(pivot, kStart + 1ms), hw::SubmitResult::kAccepted);
  EXPECT_EQ(
    docking.evaluate(ready_gates(), kStart + 2ms).kind,
    hw::DecisionKind::kDockingPivot);

  auto navigation_arbiter = ready_navigation_arbiter();
  auto wrong_source = pivot;
  wrong_source.source = hw::IntentSource::kNavigation;
  EXPECT_EQ(
    navigation_arbiter.submit(wrong_source, kStart + 1ms),
    hw::SubmitResult::kRejectedPayload);
}

TEST(CommandArbiter, PayloadDomainsAndFiniteNumbersFailClosed)
{
  auto navigation_arbiter = ready_navigation_arbiter();
  const hw::IntentEnvelope wrong_domain{
    hw::IntentSource::kNavigation, 1U, 1U, hw::ForkHeightIntent{0.2, 0.01}};
  EXPECT_EQ(
    navigation_arbiter.submit(wrong_domain, kStart),
    hw::SubmitResult::kRejectedPayload);

  auto invalid = navigation(2U);
  invalid.payload = hw::BaseMotionIntent{
    std::numeric_limits<double>::quiet_NaN(), 0.0};
  EXPECT_EQ(
    navigation_arbiter.submit(invalid, kStart + 1ms),
    hw::SubmitResult::kRejectedPayload);
  EXPECT_TRUE(navigation_arbiter.conflict_latched());
}

TEST(CommandArbiter, SteeringAndForkIntentsRequireFreshStationaryFeedback)
{
  hw::CommandArbiter docking({100ms});
  ASSERT_TRUE(docking.set_authority(hw::ControlAuthority::kDocking, 1U));
  docking.evaluate(ready_gates(), kStart);
  const hw::IntentEnvelope steering{
    hw::IntentSource::kDocking, 1U, 1U,
    hw::SteeringPreparationIntent{0.5}};
  ASSERT_EQ(docking.submit(steering, kStart + 1ms), hw::SubmitResult::kAccepted);
  auto moving = ready_gates();
  moving.stationary = false;
  EXPECT_EQ(
    docking.evaluate(moving, kStart + 2ms).blocker,
    hw::DecisionBlocker::kStationaryRequired);
  EXPECT_EQ(
    docking.evaluate(ready_gates(), kStart + 3ms).kind,
    hw::DecisionKind::kSteeringPreparation);

  hw::CommandArbiter fork({100ms});
  ASSERT_TRUE(fork.set_authority(hw::ControlAuthority::kForkHeight, 1U));
  fork.evaluate(ready_gates(), kStart);
  const hw::IntentEnvelope height{
    hw::IntentSource::kForkHeight, 1U, 1U,
    hw::ForkHeightIntent{0.2, 0.005}};
  ASSERT_EQ(fork.submit(height, kStart + 1ms), hw::SubmitResult::kAccepted);
  EXPECT_EQ(fork.evaluate(ready_gates(), kStart + 2ms).kind, hw::DecisionKind::kForkHeight);
}

TEST(CommandArbiter, IndependentSteeringMayBypassOnlyOwnerGrantedH2InitializationHold)
{
  hw::CommandArbiter docking({100ms});
  ASSERT_TRUE(docking.set_authority(hw::ControlAuthority::kDocking, 1U));
  docking.evaluate(ready_gates(), kStart);
  const hw::IntentEnvelope steering{
    hw::IntentSource::kDocking, 1U, 1U,
    hw::SteeringPreparationIntent{0.25}};
  ASSERT_EQ(docking.submit(steering, kStart + 1ms), hw::SubmitResult::kAccepted);

  auto h2_initializing = ready_gates();
  h2_initializing.hard_hold_mask = 1U;
  h2_initializing.steering_preparation_permitted = true;
  EXPECT_EQ(
    docking.evaluate(h2_initializing, kStart + 2ms).kind,
    hw::DecisionKind::kSteeringPreparation);

  hw::CommandArbiter blocked({100ms});
  ASSERT_TRUE(blocked.set_authority(hw::ControlAuthority::kDocking, 1U));
  blocked.evaluate(ready_gates(), kStart);
  ASSERT_EQ(blocked.submit(steering, kStart + 1ms), hw::SubmitResult::kAccepted);
  h2_initializing.steering_preparation_permitted = false;
  EXPECT_EQ(
    blocked.evaluate(h2_initializing, kStart + 2ms).blocker,
    hw::DecisionBlocker::kHardHold);
}

TEST(CommandArbiter, HigherEpochRecoversConflictOnlyThroughHandoff)
{
  auto arbiter = ready_navigation_arbiter();
  ASSERT_EQ(arbiter.submit(navigation(2U), kStart), hw::SubmitResult::kAccepted);
  EXPECT_EQ(
    arbiter.submit(navigation(1U), kStart + 1ms),
    hw::SubmitResult::kRejectedReplay);
  ASSERT_TRUE(arbiter.conflict_latched());

  EXPECT_TRUE(arbiter.set_authority(hw::ControlAuthority::kDocking, 2U));
  EXPECT_FALSE(arbiter.conflict_latched());
  EXPECT_EQ(
    arbiter.evaluate(ready_gates(), kStart + 2ms).blocker,
    hw::DecisionBlocker::kAuthorityHandoff);
  const hw::IntentEnvelope docking{
    hw::IntentSource::kDocking, 2U, 1U, hw::BaseMotionIntent{0.03, 0.0}};
  ASSERT_EQ(arbiter.submit(docking, kStart + 3ms), hw::SubmitResult::kAccepted);
  EXPECT_EQ(
    arbiter.evaluate(ready_gates(), kStart + 4ms).kind,
    hw::DecisionKind::kBaseMotion);
}

TEST(CommandArbiter, InvalidOrStaleAuthorityChangesFailClosed)
{
  auto arbiter = ready_navigation_arbiter();
  EXPECT_FALSE(arbiter.set_authority(hw::ControlAuthority::kDocking, 1U));
  EXPECT_TRUE(arbiter.conflict_latched());

  EXPECT_TRUE(arbiter.set_authority(hw::ControlAuthority::kNavigation, 2U));
  EXPECT_FALSE(arbiter.set_authority(static_cast<hw::ControlAuthority>(255), 3U));
  EXPECT_TRUE(arbiter.internal_fault_latched());
  EXPECT_EQ(
    arbiter.evaluate(ready_gates(), kStart + 1ms).blocker,
    hw::DecisionBlocker::kInternalFault);
}

TEST(CommandArbiter, PersistentHoldDoesNotExitOrLoseAuthorityEpoch)
{
  auto arbiter = ready_navigation_arbiter();
  ASSERT_EQ(arbiter.submit(navigation(1U), kStart), hw::SubmitResult::kAccepted);
  auto held = ready_gates();
  held.hard_hold_mask = 4U;
  for (std::int64_t cycle = 1; cycle <= 10000; ++cycle) {
    const auto decision = arbiter.evaluate(held, kStart + cycle * 1ms);
    ASSERT_EQ(decision.kind, hw::DecisionKind::kPark);
    ASSERT_EQ(decision.blocker, hw::DecisionBlocker::kHardHold);
  }
  EXPECT_EQ(arbiter.authority(), hw::ControlAuthority::kNavigation);
  EXPECT_EQ(arbiter.authority_epoch(), 1U);
}

TEST(CommandArbiter, MonotonicTimeRegressionLatchesPark)
{
  auto arbiter = ready_navigation_arbiter();
  ASSERT_EQ(arbiter.submit(navigation(1U), kStart + 10ms), hw::SubmitResult::kAccepted);
  EXPECT_EQ(
    arbiter.evaluate(ready_gates(), kStart + 9ms).blocker,
    hw::DecisionBlocker::kInternalFault);
  EXPECT_TRUE(arbiter.internal_fault_latched());
  EXPECT_TRUE(arbiter.set_authority(hw::ControlAuthority::kDocking, 2U));
  EXPECT_TRUE(arbiter.internal_fault_latched());
  EXPECT_EQ(
    arbiter.evaluate(ready_gates(), kStart + 11ms).blocker,
    hw::DecisionBlocker::kInternalFault);
}

TEST(CommandArbiter, DecreasingGateSequenceLatchesInternalFault)
{
  auto arbiter = ready_navigation_arbiter();
  auto later = ready_gates();
  later.gate_sequence = 4U;
  EXPECT_EQ(
    arbiter.evaluate(later, kStart + 1ms).blocker,
    hw::DecisionBlocker::kGateTransition);
  auto regressed = ready_gates();
  regressed.gate_sequence = 3U;
  EXPECT_EQ(
    arbiter.evaluate(regressed, kStart + 2ms).blocker,
    hw::DecisionBlocker::kInternalFault);
  EXPECT_TRUE(arbiter.internal_fault_latched());
}

}  // namespace
