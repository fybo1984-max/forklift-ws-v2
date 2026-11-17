#include "tjy_forklift_navigation/navigation_readiness.hpp"

#include <limits>

namespace tjy_forklift_navigation
{

NavigationReadinessGateLevel derive_navigation_gate_level(
  const NavigationFieldGateInputs & inputs) noexcept
{
  return inputs.navigation_field_acceptance_accepted &&
         inputs.authoritative_topology_accepted ?
         NavigationReadinessGateLevel::kFieldAccepted :
         NavigationReadinessGateLevel::kOfflineAccepted;
}

NavigationReadinessReport NavigationReadinessPublicationGate::compose(
  NavigationReadinessGateLevel gate_level,
  NavigationReadinessRuntimeState runtime_state,
  const NavigationRuntimeEvidenceSnapshot & evidence) noexcept
{
  NavigationReadinessReport next;
  next.gate_level = gate_level;
  next.runtime_state = runtime_state;
  next.source_evidence_revision = evidence.revision;
  next.healthy = runtime_state == NavigationReadinessRuntimeState::kActive &&
    evidence.ready && evidence.issue_mask == kNavigationRuntimeEvidenceNone &&
    evidence.required_mask != 0U &&
    (evidence.required_mask & ~kNavigationRuntimeAllMask) == 0U &&
    evidence.graph_mask == evidence.required_mask &&
    evidence.active_mask == evidence.required_mask &&
    evidence.odometry_fresh && evidence.revision != 0U;
  // PARK continuity and hardware feedback freshness are proven only by the
  // sole dual-CAN owner. Navigation must never impersonate those claims.
  next.hold_heartbeat_confirmed = false;
  next.feedback_fresh = false;

  if (!previous_.has_value() || !same_semantics(next, *previous_)) {
    if (revision_ != std::numeric_limits<std::uint64_t>::max()) {
      ++revision_;
      next.evidence_revision = revision_;
      previous_ = next;
      return next;
    }
    // A changed report cannot reuse a revision. At the unreachable ceiling,
    // keep the last consistent publication and remain fail closed upstream.
    return *previous_;
  }
  next.evidence_revision = revision_;
  previous_ = next;
  return next;
}

bool NavigationReadinessPublicationGate::same_semantics(
  const NavigationReadinessReport & left,
  const NavigationReadinessReport & right) noexcept
{
  return left.gate_level == right.gate_level &&
         left.runtime_state == right.runtime_state &&
         left.healthy == right.healthy &&
         left.hold_heartbeat_confirmed == right.hold_heartbeat_confirmed &&
         left.feedback_fresh == right.feedback_fresh &&
         left.source_evidence_revision == right.source_evidence_revision;
}

}  // namespace tjy_forklift_navigation
