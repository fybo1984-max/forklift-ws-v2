#include <gtest/gtest.h>

#include "tjy_forklift_localization/localization_readiness.hpp"

namespace localization = tjy_forklift_localization;

namespace
{

localization::LocalizationRuntimeEvidenceSnapshot ready_evidence()
{
  localization::LocalizationRuntimeEvidenceSnapshot output;
  output.ready = true;
  output.cartographer_present = true;
  output.quality_node_present = true;
  output.tracked_pose_fresh = true;
  output.quality_fresh = true;
  output.tf_fresh = true;
  output.issue_mask = localization::kLocalizationRuntimeEvidenceNone;
  output.revision = 7U;
  return output;
}

}  // namespace

TEST(LocalizationReadiness, FieldGateRequiresEveryReviewedYamlGate)
{
  localization::LocalizationFieldGateInputs gates;
  EXPECT_EQ(
    localization::derive_localization_gate_level(gates),
    localization::LocalizationReadinessGateLevel::kOfflineAccepted);

  gates = {true, true, true, true, true, true};
  EXPECT_EQ(
    localization::derive_localization_gate_level(gates),
    localization::LocalizationReadinessGateLevel::kFieldAccepted);

  gates.h30_runtime_accepted = false;
  EXPECT_EQ(
    localization::derive_localization_gate_level(gates),
    localization::LocalizationReadinessGateLevel::kOfflineAccepted);
}

TEST(LocalizationReadiness, HealthyRequiresActiveAndEveryAggregateEvidenceFact)
{
  localization::LocalizationReadinessPublicationGate gate;
  const auto evidence = ready_evidence();
  const auto inactive = gate.compose(
    localization::LocalizationReadinessGateLevel::kOfflineAccepted,
    localization::LocalizationReadinessRuntimeState::kInactive, evidence);
  EXPECT_FALSE(inactive.healthy);

  const auto active = gate.compose(
    localization::LocalizationReadinessGateLevel::kOfflineAccepted,
    localization::LocalizationReadinessRuntimeState::kActive, evidence);
  EXPECT_TRUE(active.healthy);
  EXPECT_FALSE(active.hold_heartbeat_confirmed);
  EXPECT_FALSE(active.feedback_fresh);
  EXPECT_LT(inactive.evidence_revision, active.evidence_revision);

  auto missing_tf = evidence;
  missing_tf.ready = false;
  missing_tf.tf_fresh = false;
  missing_tf.issue_mask = localization::kLocalizationRuntimeTfStale;
  ++missing_tf.revision;
  EXPECT_FALSE(gate.compose(
      localization::LocalizationReadinessGateLevel::kOfflineAccepted,
      localization::LocalizationReadinessRuntimeState::kActive,
      missing_tf).healthy);
}

TEST(LocalizationReadiness, IdenticalHeartbeatKeepsRevisionAndChangesAdvance)
{
  localization::LocalizationReadinessPublicationGate gate;
  const auto evidence = ready_evidence();
  const auto first = gate.compose(
    localization::LocalizationReadinessGateLevel::kOfflineAccepted,
    localization::LocalizationReadinessRuntimeState::kActive, evidence);
  const auto heartbeat = gate.compose(
    localization::LocalizationReadinessGateLevel::kOfflineAccepted,
    localization::LocalizationReadinessRuntimeState::kActive, evidence);
  EXPECT_EQ(first.evidence_revision, heartbeat.evidence_revision);

  auto newer = evidence;
  ++newer.revision;
  const auto changed = gate.compose(
    localization::LocalizationReadinessGateLevel::kOfflineAccepted,
    localization::LocalizationReadinessRuntimeState::kActive, newer);
  EXPECT_LT(heartbeat.evidence_revision, changed.evidence_revision);
}
