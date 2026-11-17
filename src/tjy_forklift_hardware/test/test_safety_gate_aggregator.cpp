#include <gtest/gtest.h>

#include <cstdint>

#include "tjy_forklift_hardware/safety_gate_aggregator.hpp"

namespace hw = tjy_forklift_hardware;

namespace
{

hw::HealthDecision healthy(std::uint64_t revision = 0U)
{
  hw::HealthDecision result;
  result.safe_hold = false;
  result.gate_revision = revision;
  return result;
}

hw::SafetyGateInput ready_input()
{
  hw::SafetyGateInput input;
  input.dual_owner_ready = true;
  input.safety_permit_fresh = true;
  input.stationary_feedback_fresh = true;
  input.stationary = true;
  input.hardware_health = healthy();
  return input;
}

TEST(SafetyGateAggregator, FirstHealthySampleEstablishesSequenceBaseline)
{
  hw::SafetyGateAggregator aggregator;
  const auto decision = aggregator.aggregate(ready_input());
  EXPECT_TRUE(decision.gates.dual_owner_ready);
  EXPECT_TRUE(decision.gates.safety_permit_fresh);
  EXPECT_TRUE(decision.gates.stationary_feedback_fresh);
  EXPECT_TRUE(decision.gates.stationary);
  EXPECT_EQ(decision.gates.hard_hold_mask, 0U);
  EXPECT_EQ(decision.gates.gate_sequence, 0U);
  EXPECT_FALSE(decision.internal_fault_latched);
}

TEST(SafetyGateAggregator, StationaryTelemetryDoesNotInvalidateMotionIntent)
{
  hw::SafetyGateAggregator aggregator;
  auto input = ready_input();
  aggregator.aggregate(input);
  input.stationary = false;
  auto changed = aggregator.aggregate(input);
  EXPECT_FALSE(changed.gates.stationary);
  EXPECT_EQ(changed.gates.gate_sequence, 0U);

  // A true safety interlock still advances the sequence and invalidates the
  // cached motion intent in CommandArbiter.
  input.external_hard_hold_mask = 0x04U;
  changed = aggregator.aggregate(input);
  EXPECT_EQ(changed.gates.gate_sequence, 1U);
  EXPECT_EQ(changed.gates.hard_hold_mask, 0x04U);
}

TEST(SafetyGateAggregator, HealthHoldMapsToReservedHardHold)
{
  hw::SafetyGateAggregator aggregator;
  auto input = ready_input();
  aggregator.aggregate(input);
  input.hardware_health.safe_hold = true;
  input.hardware_health.transient_reasons = hw::kFeedbackStale;
  input.hardware_health.transient_stale_feedback_mask = 0x01U;
  input.hardware_health.gate_revision = 1U;
  const auto held = aggregator.aggregate(input);
  EXPECT_NE(held.gates.hard_hold_mask & hw::kHardwareHealthHold, 0U);
  EXPECT_EQ(held.gates.gate_sequence, 1U);
  EXPECT_FALSE(held.internal_fault_latched);
}

TEST(SafetyGateAggregator, HealthPulseRevisionSurvivesIdenticalFinalState)
{
  hw::SafetyGateAggregator aggregator;
  auto input = ready_input();
  aggregator.aggregate(input);
  // The health supervisor observed stale assert then fresh clear between these
  // calls, so the final hold level is unchanged but its revision advanced twice.
  input.hardware_health.gate_revision = 2U;
  const auto after_pulse = aggregator.aggregate(input);
  EXPECT_EQ(after_pulse.gates.hard_hold_mask, 0U);
  EXPECT_EQ(after_pulse.gates.gate_sequence, 2U);
}

TEST(SafetyGateAggregator, ExternalPulseRevisionSurvivesIdenticalFinalState)
{
  hw::SafetyGateAggregator aggregator;
  auto input = ready_input();
  aggregator.aggregate(input);
  input.external_gate_revision = 3U;
  const auto after_pulse = aggregator.aggregate(input);
  EXPECT_EQ(after_pulse.gates.hard_hold_mask, 0U);
  EXPECT_EQ(after_pulse.gates.gate_sequence, 3U);
}

TEST(SafetyGateAggregator, SourceRevisionRegressionLatchesInternalHold)
{
  hw::SafetyGateAggregator aggregator;
  auto input = ready_input();
  input.external_gate_revision = 5U;
  input.hardware_health.gate_revision = 7U;
  aggregator.aggregate(input);
  input.external_gate_revision = 4U;
  auto fault = aggregator.aggregate(input);
  EXPECT_TRUE(fault.internal_fault_latched);
  EXPECT_NE(fault.gates.hard_hold_mask & hw::kGateAggregationFault, 0U);

  input.external_gate_revision = 6U;
  input.hardware_health.gate_revision = 8U;
  const auto later = aggregator.aggregate(input);
  EXPECT_TRUE(later.internal_fault_latched);
  EXPECT_NE(later.gates.hard_hold_mask & hw::kGateAggregationFault, 0U);
}

TEST(SafetyGateAggregator, ImpossibleHealthDecisionFailsClosed)
{
  hw::SafetyGateAggregator aggregator;
  auto input = ready_input();
  input.hardware_health.process_should_exit = true;
  const auto fault = aggregator.aggregate(input);
  EXPECT_TRUE(fault.internal_fault_latched);
  EXPECT_NE(fault.gates.hard_hold_mask & hw::kGateAggregationFault, 0U);
}

TEST(SafetyGateAggregator, CallerCannotUseReservedHoldBits)
{
  hw::SafetyGateAggregator aggregator;
  auto input = ready_input();
  input.external_hard_hold_mask = hw::kHardwareHealthHold;
  const auto fault = aggregator.aggregate(input);
  EXPECT_TRUE(fault.internal_fault_latched);
  EXPECT_NE(fault.gates.hard_hold_mask & hw::kGateAggregationFault, 0U);
  EXPECT_EQ(fault.gates.hard_hold_mask & hw::kHardwareHealthHold, 0U);
}

}  // namespace
