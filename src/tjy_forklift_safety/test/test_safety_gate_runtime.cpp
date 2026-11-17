#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>

#include <gtest/gtest.h>

#include "tjy_forklift_safety/safety_gate_runtime.hpp"

namespace safety = tjy_forklift_safety;
namespace interfaces = tjy_forklift_interfaces::msg;
using namespace std::chrono_literals;

namespace
{

interfaces::SafetyContext context(
  std::uint8_t direction, std::uint8_t load, std::uint64_t revision)
{
  interfaces::SafetyContext result;
  result.header.frame_id = "base_footprint";
  result.direction = direction;
  result.load_state = load;
  result.source_valid = true;
  result.context_revision = revision;
  return result;
}

interfaces::HardwareFeedback feedback(
  bool valid, double speed_mps, std::uint64_t revision)
{
  interfaces::HardwareFeedback result;
  result.header.frame_id = "base_footprint";
  result.traction_valid = valid;
  result.traction_speed_mps = speed_mps;
  result.feedback_revision = revision;
  return result;
}

safety::NearFieldSafetyGateContribution clear_near_field(
  std::uint64_t revision = 1U)
{
  safety::NearFieldSafetyGateContribution result;
  result.motion_permitted = true;
  result.gate_revision = revision;
  result.sensor_fresh = {true, true, true};
  return result;
}

}  // namespace

TEST(SafetyContextInbox, MissingAndStaleContextUseConservativeGeometry)
{
  safety::SafetyContextInbox inbox("base_footprint", 250ms);
  const auto start = safety::SafetyContextInbox::TimePoint{};
  auto decision = inbox.evaluate(start);
  EXPECT_FALSE(decision.fresh);
  EXPECT_EQ(decision.direction, safety::TravelDirection::kStationary);
  EXPECT_EQ(decision.load_state, safety::LoadState::kLoaded);

  ASSERT_TRUE(inbox.observe(
      context(
        interfaces::SafetyContext::DIRECTION_FORWARD,
        interfaces::SafetyContext::LOAD_EMPTY, 1U),
      start + 1ms));
  decision = inbox.evaluate(start + 1ms);
  EXPECT_TRUE(decision.fresh);
  EXPECT_EQ(decision.direction, safety::TravelDirection::kForward);
  EXPECT_EQ(decision.load_state, safety::LoadState::kEmpty);
  const auto fresh_revision = decision.revision;

  decision = inbox.evaluate(start + 251ms);
  EXPECT_FALSE(decision.fresh);
  EXPECT_EQ(decision.direction, safety::TravelDirection::kStationary);
  EXPECT_EQ(decision.load_state, safety::LoadState::kLoaded);
  EXPECT_GT(decision.revision, fresh_revision);
}

TEST(SafetyContextInbox, InvalidOrConflictingContextLatchesFault)
{
  safety::SafetyContextInbox inbox("base_footprint", 250ms);
  const auto start = safety::SafetyContextInbox::TimePoint{};
  ASSERT_TRUE(inbox.observe(
      context(
        interfaces::SafetyContext::DIRECTION_FORWARD,
        interfaces::SafetyContext::LOAD_EMPTY, 1U), start));
  EXPECT_FALSE(inbox.observe(
      context(
        interfaces::SafetyContext::DIRECTION_REVERSE,
        interfaces::SafetyContext::LOAD_EMPTY, 1U), start + 1ms));
  auto decision = inbox.evaluate(start + 1ms);
  EXPECT_TRUE(decision.fault_latched);
  EXPECT_FALSE(decision.fresh);

  safety::SafetyContextInbox invalid("base_footprint", 250ms);
  EXPECT_FALSE(invalid.observe(context(99U, 99U, 1U), start));
  EXPECT_TRUE(invalid.evaluate(start).fault_latched);

  safety::SafetyContextInbox wrong_frame("base_footprint", 250ms);
  auto framed = context(
    interfaces::SafetyContext::DIRECTION_FORWARD,
    interfaces::SafetyContext::LOAD_EMPTY, 1U);
  framed.header.frame_id = "map";
  EXPECT_FALSE(wrong_frame.observe(framed, start));
  EXPECT_TRUE(wrong_frame.evaluate(start).fault_latched);

  safety::SafetyContextInbox source_fault("base_footprint", 250ms);
  auto failed = context(
    interfaces::SafetyContext::DIRECTION_UNKNOWN,
    interfaces::SafetyContext::LOAD_UNKNOWN, 1U);
  failed.source_valid = false;
  failed.source_fault_mask =
    interfaces::SafetyContext::SOURCE_FAULT_INTENT;
  EXPECT_FALSE(source_fault.observe(failed, start));
  EXPECT_TRUE(source_fault.evaluate(start).fault_latched);
}

TEST(HardwareStationaryInbox, UsesExactFreshDecodedZeroWithoutThreshold)
{
  safety::HardwareStationaryInbox inbox("base_footprint", 250ms, 0ms);
  const auto start = safety::HardwareStationaryInbox::TimePoint{};
  ASSERT_TRUE(inbox.observe(feedback(true, 0.0, 1U), start));
  auto decision = inbox.evaluate(start);
  EXPECT_TRUE(decision.fresh);
  EXPECT_TRUE(decision.stationary);

  ASSERT_TRUE(inbox.observe(feedback(true, 0.0001297674209770115, 2U), start + 1ms));
  decision = inbox.evaluate(start + 1ms);
  EXPECT_TRUE(decision.fresh);
  EXPECT_FALSE(decision.stationary);

  decision = inbox.evaluate(start + 251ms);
  EXPECT_FALSE(decision.fresh);
  EXPECT_FALSE(decision.stationary);
}

TEST(HardwareStationaryInbox, BadFrameRevisionOrFiniteValueLatchesFault)
{
  const auto start = safety::HardwareStationaryInbox::TimePoint{};
  safety::HardwareStationaryInbox frame_inbox("base_footprint", 250ms, 0ms);
  auto wrong_frame = feedback(true, 0.0, 1U);
  wrong_frame.header.frame_id = "map";
  EXPECT_FALSE(frame_inbox.observe(wrong_frame, start));
  EXPECT_TRUE(frame_inbox.evaluate(start).fault_latched);

  safety::HardwareStationaryInbox revision_inbox("base_footprint", 250ms, 0ms);
  ASSERT_TRUE(revision_inbox.observe(feedback(true, 0.0, 2U), start));
  EXPECT_FALSE(revision_inbox.observe(feedback(true, 0.0, 1U), start + 1ms));
  EXPECT_TRUE(revision_inbox.evaluate(start + 1ms).fault_latched);

  safety::HardwareStationaryInbox finite_inbox("base_footprint", 250ms, 0ms);
  EXPECT_FALSE(finite_inbox.observe(
      feedback(true, std::numeric_limits<double>::quiet_NaN(), 1U), start));
  EXPECT_TRUE(finite_inbox.evaluate(start).fault_latched);
}

TEST(HardwareStationaryInbox, ZeroCrossingDoesNotConfirmParkBeforeWheelReboundEnds)
{
  safety::HardwareStationaryInbox inbox("base_footprint", 250ms, 500ms);
  const auto start = safety::HardwareStationaryInbox::TimePoint{};
  // Manual return CAN evidence: zero -> +96 rpm after 60 ms -> zero.
  // Exact nonzero feedback revokes stationary immediately, without a deadband.
  ASSERT_TRUE(inbox.observe(feedback(true, 0.0, 1U), start));
  EXPECT_FALSE(inbox.evaluate(start).stationary);
  ASSERT_TRUE(inbox.observe(feedback(true, 0.0124576724, 2U), start + 60ms));
  EXPECT_FALSE(inbox.evaluate(start + 60ms).stationary);
  std::uint64_t revision = 3U;
  for (int ms = 120; ms <= 600; ms += 60) {
    ASSERT_TRUE(inbox.observe(feedback(true, 0.0, revision++), start + std::chrono::milliseconds(ms)));
    EXPECT_FALSE(inbox.evaluate(start + std::chrono::milliseconds(ms)).stationary);
  }
  ASSERT_TRUE(inbox.observe(feedback(true, 0.0, revision++), start + 620ms));
  EXPECT_TRUE(inbox.evaluate(start + 620ms).stationary);
  ASSERT_TRUE(inbox.observe(feedback(true, -0.000001, revision++), start + 621ms));
  EXPECT_FALSE(inbox.evaluate(start + 621ms).stationary);
  ASSERT_TRUE(inbox.observe(feedback(true, 0.0, revision++), start + 622ms));
  EXPECT_FALSE(inbox.evaluate(start + 622ms).stationary);
}

TEST(HardwareStationaryInbox, ReplayedFeedbackAndUnobservedGapCannotProveStablePark)
{
  safety::HardwareStationaryInbox inbox("base_footprint", 250ms, 500ms);
  const auto start = safety::HardwareStationaryInbox::TimePoint{};
  ASSERT_TRUE(inbox.observe(feedback(true, 0.0, 1U), start));
  for (int ms = 100; ms <= 600; ms += 100) {
    inbox.observe(feedback(true, 0.0, 1U), start + std::chrono::milliseconds(ms));
    EXPECT_FALSE(inbox.evaluate(start + std::chrono::milliseconds(ms)).stationary);
  }
  EXPECT_FALSE(inbox.evaluate(start + 600ms).fresh);
  // A newer sample cannot bridge a gap merely because no timer ran during it.
  ASSERT_TRUE(inbox.observe(feedback(true, 0.0, 2U), start + 1000ms));
  EXPECT_FALSE(inbox.evaluate(start + 1000ms).stationary);
  EXPECT_FALSE(inbox.evaluate(start + 1000ms).fault_latched);
}

TEST(SafetyGateComposer, JoinsNearFieldContextStationaryAndLifecycle)
{
  safety::SafetyGateComposer composer("base_footprint");
  safety::SafetyContextDecision context_decision;
  context_decision.direction = safety::TravelDirection::kForward;
  context_decision.load_state = safety::LoadState::kEmpty;
  context_decision.fresh = true;
  context_decision.revision = 1U;
  safety::StationaryFeedbackDecision stationary{true, true, false, 1U};

  auto gate = composer.compose(
    clear_near_field(), context_decision, stationary, true, false);
  EXPECT_FALSE(gate.motion_permitted);
  EXPECT_TRUE(gate.stationary_feedback_fresh);
  EXPECT_TRUE(gate.stationary);
  EXPECT_NE(gate.hard_hold_mask & safety::kSafetyLifecycleInactiveHold, 0U);
  const auto inactive_revision = gate.gate_revision;

  gate = composer.compose(clear_near_field(), context_decision, stationary, true, true);
  EXPECT_TRUE(gate.motion_permitted);
  EXPECT_EQ(gate.hard_hold_mask, 0U);
  EXPECT_GT(gate.gate_revision, inactive_revision);
  const auto active_revision = gate.gate_revision;

  // Repeated heartbeats keep the same safety revision, so the owner does not
  // invalidate an otherwise fresh motion intent every publication period.
  gate = composer.compose(clear_near_field(), context_decision, stationary, true, true);
  EXPECT_EQ(gate.gate_revision, active_revision);

  context_decision.direction = safety::TravelDirection::kReverse;
  ++context_decision.revision;
  gate = composer.compose(clear_near_field(), context_decision, stationary, true, true);
  EXPECT_TRUE(gate.motion_permitted);
  // Direction selects which OLEI envelope is recomputed. If that recompute
  // remains clear, changing direction alone is not an owner interlock.
  EXPECT_EQ(gate.gate_revision, active_revision);
}

TEST(SafetyGateComposer, NormalMotionTelemetryDoesNotCreateSafetyTransition)
{
  safety::SafetyGateComposer composer("base_footprint");
  safety::SafetyContextDecision context_decision;
  context_decision.direction = safety::TravelDirection::kForward;
  context_decision.load_state = safety::LoadState::kEmpty;
  context_decision.fresh = true;
  context_decision.revision = 1U;
  safety::StationaryFeedbackDecision stationary{true, true, false, 1U};

  auto gate = composer.compose(
    clear_near_field(), context_decision, stationary, true, true);
  ASSERT_TRUE(gate.motion_permitted);
  const auto admitted_revision = gate.gate_revision;

  // Pivot admission changes both the intended swept direction and RPM==0
  // telemetry. Neither is itself a hazard; the recomputed near-field result
  // remains the authority for obstacle holds.
  context_decision.direction = safety::TravelDirection::kStationary;
  ++context_decision.revision;
  stationary.stationary = false;
  ++stationary.revision;
  gate = composer.compose(
    clear_near_field(), context_decision, stationary, true, true);
  EXPECT_TRUE(gate.motion_permitted);
  EXPECT_FALSE(gate.stationary);
  EXPECT_EQ(gate.gate_revision, admitted_revision);

  auto obstacle = clear_near_field(2U);
  obstacle.motion_permitted = false;
  obstacle.hard_hold_mask = safety::kFrontObstacleHold;
  gate = composer.compose(obstacle, context_decision, stationary, true, true);
  EXPECT_FALSE(gate.motion_permitted);
  EXPECT_GT(gate.gate_revision, admitted_revision);
}

TEST(SafetyGateComposer, ContextAndRuntimeContradictionsFailClosed)
{
  safety::SafetyGateComposer composer("base_footprint");
  safety::SafetyContextDecision context_decision;
  context_decision.fault_latched = true;
  context_decision.revision = 1U;
  safety::StationaryFeedbackDecision stationary{true, true, false, 1U};

  auto gate = composer.compose(
    clear_near_field(), context_decision, stationary, true, true);
  EXPECT_FALSE(gate.motion_permitted);
  EXPECT_NE(gate.hard_hold_mask & safety::kSafetyContextFaultHold, 0U);

  auto contradictory = clear_near_field(2U);
  contradictory.hard_hold_mask = 1U << 20U;
  gate = composer.compose(contradictory, context_decision, stationary, true, true);
  EXPECT_TRUE(composer.fault_latched());
  EXPECT_FALSE(gate.motion_permitted);
  EXPECT_NE(gate.hard_hold_mask & safety::kSafetyRuntimeFaultHold, 0U);
  EXPECT_EQ(gate.hard_hold_mask & (1U << 20U), 0U);
}

TEST(SafetyGateComposer, MissingIndependentOleiHealthCannotPermitMotion)
{
  safety::SafetyGateComposer composer("base_footprint");
  safety::SafetyContextDecision context_decision;
  context_decision.direction = safety::TravelDirection::kForward;
  context_decision.load_state = safety::LoadState::kEmpty;
  context_decision.fresh = true;
  context_decision.revision = 1U;
  const safety::StationaryFeedbackDecision stationary{true, true, false, 1U};

  const auto gate = composer.compose(
    clear_near_field(), context_decision, stationary, false, true);
  EXPECT_FALSE(gate.motion_permitted);
  EXPECT_NE(gate.hard_hold_mask & safety::kSafetySensorHealthHold, 0U);
}

TEST(SafetyGateComposer, MonitorOnlyOleiCannotStopTheReviewedBaselineCycle)
{
  safety::SafetyGateComposer composer("base_footprint");
  auto near = clear_near_field();
  near.motion_permitted = false;
  near.hard_hold_mask = safety::kFrontObstacleHold | safety::kForkStaleHold;
  safety::SafetyContextDecision context;
  context.fresh = true;
  safety::StationaryFeedbackDecision stationary;
  stationary.fresh = true;

  const auto gate = composer.compose(
    near, context, stationary, false, true, false);
  EXPECT_TRUE(gate.motion_permitted);
  EXPECT_EQ(gate.hard_hold_mask, 0U);
  EXPECT_FALSE(composer.fault_latched());
}

TEST(SafetyGateComposer, MonitorOnlyOleiIgnoresItsDirectionContextFault)
{
  safety::SafetyGateComposer composer("base_footprint");
  safety::SafetyContextDecision context;
  context.fault_latched = true;
  context.revision = 1U;
  const safety::StationaryFeedbackDecision stationary{true, true, false, 1U};

  const auto gate = composer.compose(
    clear_near_field(), context, stationary, false, true, false);
  EXPECT_TRUE(gate.motion_permitted);
  EXPECT_EQ(gate.hard_hold_mask & safety::kSafetyContextFaultHold, 0U);
  EXPECT_TRUE(gate.stationary_feedback_fresh);
  EXPECT_TRUE(gate.stationary);
}

TEST(SafetyGateRuntime, RejectsNonPositiveTimeoutsAndEmptyFrame)
{
  EXPECT_THROW(
    static_cast<void>(safety::SafetyContextInbox("base_footprint", 0ns)),
    std::invalid_argument);
  EXPECT_THROW(
    static_cast<void>(safety::SafetyContextInbox("", 1ms)),
    std::invalid_argument);
  EXPECT_THROW(
    static_cast<void>(safety::HardwareStationaryInbox("", 1ms, 0ms)),
    std::invalid_argument);
  EXPECT_THROW(
    static_cast<void>(safety::SafetyGateComposer("")), std::invalid_argument);
}
