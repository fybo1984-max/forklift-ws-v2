#include "tjy_forklift_localization/localization_readiness.hpp"

#include <limits>

namespace tjy_forklift_localization
{

LocalizationReadinessGateLevel derive_localization_gate_level(
  const LocalizationFieldGateInputs & inputs) noexcept
{
  if (inputs.localization_field_acceptance_accepted &&
    inputs.authoritative_topology_accepted && inputs.c32_driver_accepted &&
    inputs.c32_projection_accepted && inputs.h30_runtime_accepted &&
    inputs.sole_owner_accepted)
  {
    return LocalizationReadinessGateLevel::kFieldAccepted;
  }
  return LocalizationReadinessGateLevel::kOfflineAccepted;
}

LocalizationReadinessReport LocalizationReadinessPublicationGate::compose(
  LocalizationReadinessGateLevel gate_level,
  LocalizationReadinessRuntimeState runtime_state,
  const LocalizationRuntimeEvidenceSnapshot & evidence) noexcept
{
  LocalizationReadinessReport next;
  next.gate_level = gate_level;
  next.runtime_state = runtime_state;
  next.source_evidence_revision = evidence.revision;
  next.healthy = runtime_state == LocalizationReadinessRuntimeState::kActive &&
    evidence.ready && evidence.issue_mask == kLocalizationRuntimeEvidenceNone &&
    evidence.cartographer_present && evidence.quality_node_present &&
    evidence.tracked_pose_fresh && evidence.quality_fresh && evidence.tf_fresh &&
    evidence.revision != 0U;
  // Localization neither owns the stop heartbeat nor authoritative hardware
  // feedback; asserting either bit would violate the coordinator contract.
  next.hold_heartbeat_confirmed = false;
  next.feedback_fresh = false;

  if (!previous_.has_value() || !same_semantics(next, *previous_)) {
    if (revision_ != std::numeric_limits<std::uint64_t>::max()) {
      ++revision_;
      next.evidence_revision = revision_;
      previous_ = next;
      return next;
    }
    // At the practically unreachable revision ceiling, retain the prior
    // report. Publishing changed content with the same revision would be a
    // contradiction and must never reach the bringup coordinator.
    return *previous_;
  }
  next.evidence_revision = revision_;
  previous_ = next;
  return next;
}

bool LocalizationReadinessPublicationGate::same_semantics(
  const LocalizationReadinessReport & left,
  const LocalizationReadinessReport & right) noexcept
{
  return left.gate_level == right.gate_level &&
         left.runtime_state == right.runtime_state &&
         left.healthy == right.healthy &&
         left.hold_heartbeat_confirmed == right.hold_heartbeat_confirmed &&
         left.feedback_fresh == right.feedback_fresh &&
         left.source_evidence_revision == right.source_evidence_revision;
}

}  // namespace tjy_forklift_localization
