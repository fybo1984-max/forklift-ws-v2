#include <gtest/gtest.h>

#include "tjy_forklift_navigation/navigation_readiness.hpp"

namespace navigation = tjy_forklift_navigation;

namespace
{

navigation::NavigationRuntimeEvidenceSnapshot ready_evidence()
{
  navigation::NavigationRuntimeEvidenceSnapshot evidence;
  evidence.ready = true;
  evidence.graph_mask = navigation::kNavigationRuntimeRequiredMask;
  evidence.active_mask = navigation::kNavigationRuntimeRequiredMask;
  evidence.required_mask = navigation::kNavigationRuntimeRequiredMask;
  evidence.odometry_fresh = true;
  evidence.issue_mask = navigation::kNavigationRuntimeEvidenceNone;
  evidence.revision = 9U;
  return evidence;
}

TEST(NavigationReadiness, DynamicKeepoutAggregateCanBeHealthy)
{
  navigation::NavigationReadinessPublicationGate gate;
  auto evidence = ready_evidence();
  evidence.required_mask |= navigation::kNavigationRuntimeKeepoutMask;
  evidence.graph_mask = evidence.required_mask;
  evidence.active_mask = evidence.required_mask;
  const auto report = gate.compose(
    navigation::NavigationReadinessGateLevel::kOfflineAccepted,
    navigation::NavigationReadinessRuntimeState::kActive, evidence);
  EXPECT_TRUE(report.healthy);
}

}  // namespace

TEST(NavigationReadiness, FieldGateRequiresModuleAndTopologyAcceptance)
{
  EXPECT_EQ(
    navigation::derive_navigation_gate_level({false, false}),
    navigation::NavigationReadinessGateLevel::kOfflineAccepted);
  EXPECT_EQ(
    navigation::derive_navigation_gate_level({true, false}),
    navigation::NavigationReadinessGateLevel::kOfflineAccepted);
  EXPECT_EQ(
    navigation::derive_navigation_gate_level({false, true}),
    navigation::NavigationReadinessGateLevel::kOfflineAccepted);
  EXPECT_EQ(
    navigation::derive_navigation_gate_level({true, true}),
    navigation::NavigationReadinessGateLevel::kFieldAccepted);
}

TEST(NavigationReadiness, HealthyRequiresActiveCompleteAggregateEvidence)
{
  navigation::NavigationReadinessPublicationGate gate;
  const auto evidence = ready_evidence();
  const auto inactive = gate.compose(
    navigation::NavigationReadinessGateLevel::kOfflineAccepted,
    navigation::NavigationReadinessRuntimeState::kInactive, evidence);
  EXPECT_FALSE(inactive.healthy);

  const auto active = gate.compose(
    navigation::NavigationReadinessGateLevel::kOfflineAccepted,
    navigation::NavigationReadinessRuntimeState::kActive, evidence);
  EXPECT_TRUE(active.healthy);
  EXPECT_FALSE(active.hold_heartbeat_confirmed);
  EXPECT_FALSE(active.feedback_fresh);
  EXPECT_EQ(active.source_evidence_revision, 9U);
  EXPECT_GT(active.evidence_revision, inactive.evidence_revision);
}

TEST(NavigationReadiness, PartialOrStaleEvidenceCannotBeHealthy)
{
  navigation::NavigationReadinessPublicationGate gate;
  auto evidence = ready_evidence();
  evidence.active_mask &= ~navigation::kNavigationRuntimeIntentMask;
  auto report = gate.compose(
    navigation::NavigationReadinessGateLevel::kFieldAccepted,
    navigation::NavigationReadinessRuntimeState::kActive, evidence);
  EXPECT_FALSE(report.healthy);

  evidence = ready_evidence();
  evidence.odometry_fresh = false;
  report = gate.compose(
    navigation::NavigationReadinessGateLevel::kFieldAccepted,
    navigation::NavigationReadinessRuntimeState::kActive, evidence);
  EXPECT_FALSE(report.healthy);
}

TEST(NavigationReadiness, IdenticalHeartbeatKeepsPublicationRevision)
{
  navigation::NavigationReadinessPublicationGate gate;
  const auto evidence = ready_evidence();
  const auto first = gate.compose(
    navigation::NavigationReadinessGateLevel::kFieldAccepted,
    navigation::NavigationReadinessRuntimeState::kActive, evidence);
  const auto repeated = gate.compose(
    navigation::NavigationReadinessGateLevel::kFieldAccepted,
    navigation::NavigationReadinessRuntimeState::kActive, evidence);
  EXPECT_EQ(repeated.evidence_revision, first.evidence_revision);

  auto newer = evidence;
  ++newer.revision;
  const auto changed = gate.compose(
    navigation::NavigationReadinessGateLevel::kFieldAccepted,
    navigation::NavigationReadinessRuntimeState::kActive, newer);
  EXPECT_GT(changed.evidence_revision, repeated.evidence_revision);
}
