#include <chrono>

#include <gtest/gtest.h>

#include "tjy_forklift_localization/localization_runtime_evidence.hpp"

namespace
{

using namespace std::chrono_literals;
using Evidence = tjy_forklift_localization::LocalizationRuntimeEvidence;
using Config = tjy_forklift_localization::LocalizationRuntimeEvidenceConfig;

void observe_complete(Evidence & evidence, Evidence::TimePoint now)
{
  EXPECT_TRUE(evidence.observe_graph(true, true, now));
  EXPECT_TRUE(evidence.observe_tracked_pose(true, now));
  EXPECT_TRUE(evidence.observe_quality(true, 0U, 1U, now));
  EXPECT_TRUE(evidence.observe_tf(true, true, now));
}

TEST(LocalizationRuntimeEvidence, RequiresEveryFreshSourceAndActiveLifecycle)
{
  Evidence evidence(Config{300ms});
  const auto start = Evidence::TimePoint{} + 1s;

  const auto missing = evidence.evaluate(start, false);
  EXPECT_FALSE(missing.ready);
  EXPECT_NE(
    missing.issue_mask &
    tjy_forklift_localization::kLocalizationRuntimeCartographerMissing, 0U);

  observe_complete(evidence, start + 1ms);
  const auto inactive = evidence.evaluate(start + 2ms, false);
  EXPECT_FALSE(inactive.ready);
  EXPECT_EQ(
    inactive.issue_mask,
    tjy_forklift_localization::kLocalizationRuntimeLifecycleInactive);

  const auto ready = evidence.evaluate(start + 2ms, true);
  EXPECT_TRUE(ready.ready);
  EXPECT_EQ(ready.issue_mask, 0U);
  EXPECT_TRUE(ready.cartographer_present);
  EXPECT_TRUE(ready.quality_node_present);
  EXPECT_TRUE(ready.tracked_pose_fresh);
  EXPECT_TRUE(ready.quality_fresh);
  EXPECT_TRUE(ready.tf_fresh);
}

TEST(LocalizationRuntimeEvidence, MissingGraphMemberOrTfSourceCannotBecomeReady)
{
  Evidence evidence(Config{300ms});
  const auto start = Evidence::TimePoint{} + 1s;
  EXPECT_FALSE(evidence.observe_graph(true, false, start));
  EXPECT_TRUE(evidence.observe_tracked_pose(true, start));
  EXPECT_TRUE(evidence.observe_quality(true, 0U, 1U, start));
  EXPECT_FALSE(evidence.observe_tf(true, false, start));

  const auto snapshot = evidence.evaluate(start + 1ms, true);
  EXPECT_FALSE(snapshot.ready);
  EXPECT_NE(
    snapshot.issue_mask &
    tjy_forklift_localization::kLocalizationRuntimeQualityNodeMissing, 0U);
  EXPECT_NE(
    snapshot.issue_mask &
    tjy_forklift_localization::kLocalizationRuntimeTfStale, 0U);
}

TEST(LocalizationRuntimeEvidence, IdenticalHeartbeatsRefreshButLeaseExpiryHolds)
{
  Evidence evidence(Config{300ms});
  const auto start = Evidence::TimePoint{} + 1s;
  observe_complete(evidence, start);
  EXPECT_TRUE(evidence.evaluate(start + 1ms, true).ready);

  const auto heartbeat = start + 200ms;
  EXPECT_TRUE(evidence.observe_graph(true, true, heartbeat));
  EXPECT_TRUE(evidence.observe_tracked_pose(true, heartbeat));
  EXPECT_TRUE(evidence.observe_quality(true, 0U, 1U, heartbeat));
  EXPECT_TRUE(evidence.observe_tf(true, true, heartbeat));
  EXPECT_TRUE(evidence.evaluate(start + 499ms, true).ready);

  const auto stale = evidence.evaluate(start + 500ms, true);
  EXPECT_FALSE(stale.ready);
  EXPECT_NE(
    stale.issue_mask &
    tjy_forklift_localization::kLocalizationRuntimeTrackedPoseStale, 0U);
}

TEST(LocalizationRuntimeEvidence, RevisionContradictionAndClockRegressionLatch)
{
  Evidence evidence(Config{300ms});
  const auto start = Evidence::TimePoint{} + 1s;
  observe_complete(evidence, start);
  EXPECT_FALSE(evidence.observe_quality(false, 1U, 1U, start + 1ms));
  EXPECT_FALSE(evidence.observe_graph(true, true, start - 1ms));

  const auto snapshot = evidence.evaluate(start + 2ms, true);
  EXPECT_FALSE(snapshot.ready);
  EXPECT_NE(
    snapshot.issue_mask &
    tjy_forklift_localization::kLocalizationRuntimeEvidenceFault, 0U);
}

}  // namespace
