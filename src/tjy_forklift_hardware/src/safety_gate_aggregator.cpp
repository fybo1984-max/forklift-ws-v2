#include "tjy_forklift_hardware/safety_gate_aggregator.hpp"

#include <limits>

namespace tjy_forklift_hardware
{
namespace
{

constexpr std::uint32_t kKnownFeedbackMask = 0x0FU;

bool health_decision_is_consistent(const HealthDecision & health) noexcept
{
  const bool expected_hold =
    health.persistent_reasons != 0U || health.transient_reasons != 0U;
  if (health.process_should_exit || health.safe_hold != expected_hold ||
    (health.transient_stale_feedback_mask & ~kKnownFeedbackMask) != 0U ||
    (health.persistent_stale_feedback_mask & ~kKnownFeedbackMask) != 0U)
  {
    return false;
  }
  const bool transient_stale_reason =
    (health.transient_reasons & kFeedbackStale) != 0U;
  const bool persistent_stale_reason =
    (health.persistent_reasons & kFeedbackStale) != 0U;
  return transient_stale_reason == (health.transient_stale_feedback_mask != 0U) &&
         persistent_stale_reason == (health.persistent_stale_feedback_mask != 0U);
}

}  // namespace

void SafetyGateAggregator::latch_internal_fault() noexcept
{
  internal_fault_latched_ = true;
}

void SafetyGateAggregator::advance_sequence(std::uint64_t amount) noexcept
{
  if (amount == 0U) {
    return;
  }
  if (amount > std::numeric_limits<std::uint64_t>::max() - gate_sequence_) {
    gate_sequence_ = std::numeric_limits<std::uint64_t>::max();
    latch_internal_fault();
    return;
  }
  gate_sequence_ += amount;
}

SafetyGateDecision SafetyGateAggregator::aggregate(
  const SafetyGateInput & input) noexcept
{
  const bool was_internal_fault = internal_fault_latched_;
  if ((input.external_hard_hold_mask & kReservedGateHoldMask) != 0U ||
    !health_decision_is_consistent(input.hardware_health))
  {
    latch_internal_fault();
  }

  std::uint64_t revision_delta = 0U;
  if (previous_external_revision_.has_value()) {
    if (input.external_gate_revision < *previous_external_revision_) {
      latch_internal_fault();
    } else {
      revision_delta = input.external_gate_revision - *previous_external_revision_;
    }
  }
  if (previous_health_revision_.has_value()) {
    if (input.hardware_health.gate_revision < *previous_health_revision_) {
      latch_internal_fault();
    } else {
      const auto health_delta =
        input.hardware_health.gate_revision - *previous_health_revision_;
      if (health_delta > std::numeric_limits<std::uint64_t>::max() - revision_delta) {
        latch_internal_fault();
        revision_delta = std::numeric_limits<std::uint64_t>::max();
      } else {
        revision_delta += health_delta;
      }
    }
  }

  std::uint32_t hard_hold_mask = input.external_hard_hold_mask & ~kReservedGateHoldMask;
  if (input.owner_core_fault) {
    hard_hold_mask |= kOwnerCoreFault;
  }
  if (input.hardware_health.safe_hold) {
    hard_hold_mask |= kHardwareHealthHold;
  }
  if (internal_fault_latched_) {
    hard_hold_mask |= kGateAggregationFault;
  }
  ObservedState current{
    input.dual_owner_ready,
    input.safety_permit_fresh,
    input.stationary_feedback_fresh,
    input.stationary,
    hard_hold_mask};

  const bool state_changed = previous_state_.has_value() &&
    (previous_state_->dual_owner_ready != current.dual_owner_ready ||
    previous_state_->safety_permit_fresh != current.safety_permit_fresh ||
    previous_state_->hard_hold_mask != current.hard_hold_mask);
  if (revision_delta != 0U) {
    advance_sequence(revision_delta);
  } else if (state_changed || (!was_internal_fault && internal_fault_latched_)) {
    // Direct comparison protects callers that have not yet gained a revision
    // source. A proper producer revision is still needed to preserve pulses
    // that both assert and clear between aggregate() calls.
    advance_sequence(1U);
  }
  if (internal_fault_latched_) {
    current.hard_hold_mask |= kGateAggregationFault;
    hard_hold_mask |= kGateAggregationFault;
  }

  previous_state_ = current;
  previous_external_revision_ = input.external_gate_revision;
  previous_health_revision_ = input.hardware_health.gate_revision;

  GateSnapshot gates;
  gates.dual_owner_ready = input.dual_owner_ready;
  gates.safety_permit_fresh = input.safety_permit_fresh;
  gates.stationary_feedback_fresh = input.stationary_feedback_fresh;
  gates.stationary = input.stationary;
  gates.hard_hold_mask = hard_hold_mask;
  gates.gate_sequence = gate_sequence_;
  return {gates, internal_fault_latched_};
}

bool SafetyGateAggregator::internal_fault_latched() const noexcept
{
  return internal_fault_latched_;
}

std::uint64_t SafetyGateAggregator::gate_sequence() const noexcept
{
  return gate_sequence_;
}

}  // namespace tjy_forklift_hardware
