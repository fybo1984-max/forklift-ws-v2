#include <chrono>

#include <gtest/gtest.h>

#include "tjy_forklift_navigation/navigation_runtime_evidence.hpp"

namespace
{

using namespace std::chrono_literals;
using Evidence = tjy_forklift_navigation::NavigationRuntimeEvidence;
using Config = tjy_forklift_navigation::NavigationRuntimeEvidenceConfig;

void observe_ready(Evidence & evidence, Evidence::TimePoint start)
{
  EXPECT_TRUE(evidence.observe_graph(
      tjy_forklift_navigation::kNavigationRuntimeRequiredMask, start));
  EXPECT_FALSE(evidence.observe_child_states(
      tjy_forklift_navigation::kNavigationRuntimeUpstreamMask, 1U, start));
  EXPECT_TRUE(evidence.observe_child_states(
      tjy_forklift_navigation::kNavigationRuntimeRequiredMask, 2U, start + 1ms));
  EXPECT_TRUE(evidence.observe_odometry_status(
      true, 0U, 1U, 10U, 20U, start + 1ms));
}

TEST(NavigationRuntimeEvidence, RequiresEveryChildAndRealOdometryStatus)
{
  Evidence evidence(Config{300ms});
  const auto start = Evidence::TimePoint{} + 1s;
  observe_ready(evidence, start);

  const auto inactive = evidence.evaluate(start + 2ms, false);
  EXPECT_FALSE(inactive.ready);
  EXPECT_EQ(
    inactive.issue_mask,
    tjy_forklift_navigation::kNavigationRuntimeLifecycleInactive);
  const auto ready = evidence.evaluate(start + 2ms, true);
  EXPECT_TRUE(ready.ready);
  EXPECT_EQ(
    ready.graph_mask, tjy_forklift_navigation::kNavigationRuntimeRequiredMask);
  EXPECT_EQ(
    ready.active_mask, tjy_forklift_navigation::kNavigationRuntimeRequiredMask);
  EXPECT_TRUE(ready.odometry_fresh);
  EXPECT_TRUE(ready.keepout_status_fresh);
}

TEST(NavigationRuntimeEvidence, CompleteActiveRoundDoesNotRequirePollingIntermediateState)
{
  Evidence evidence(Config{300ms});
  const auto start = Evidence::TimePoint{} + 1s;
  EXPECT_TRUE(evidence.observe_graph(
      tjy_forklift_navigation::kNavigationRuntimeRequiredMask, start));
  EXPECT_TRUE(evidence.observe_child_states(
      tjy_forklift_navigation::kNavigationRuntimeRequiredMask, 1U, start));
  EXPECT_TRUE(evidence.observe_odometry_status(
      true, 0U, 1U, 1U, 1U, start));
  const auto snapshot = evidence.evaluate(start + 1ms, true);
  EXPECT_TRUE(snapshot.ready);
}

TEST(NavigationRuntimeEvidence, UpstreamLossWhileIntentActiveLatchesOrderFault)
{
  Evidence evidence(Config{300ms});
  const auto start = Evidence::TimePoint{} + 1s;
  observe_ready(evidence, start);
  const auto missing_planner =
    tjy_forklift_navigation::kNavigationRuntimeRequiredMask &
    ~tjy_forklift_navigation::navigation_child_bit(
      tjy_forklift_navigation::NavigationRuntimeChild::kPlannerServer);
  EXPECT_FALSE(evidence.observe_child_states(missing_planner, 3U, start + 2ms));
  const auto snapshot = evidence.evaluate(start + 3ms, true);
  EXPECT_FALSE(snapshot.ready);
  EXPECT_NE(
    snapshot.issue_mask & tjy_forklift_navigation::kNavigationRuntimeChildInactive,
    0U);
  EXPECT_NE(
    snapshot.issue_mask & tjy_forklift_navigation::kNavigationRuntimeActivationOrder,
    0U);
}

TEST(NavigationRuntimeEvidence, LatestCompleteActiveRoundDefinesCurrentReadiness)
{
  Evidence evidence(Config{300ms});
  const auto start = Evidence::TimePoint{} + 1s;
  EXPECT_TRUE(evidence.observe_graph(
      tjy_forklift_navigation::kNavigationRuntimeRequiredMask, start));
  EXPECT_FALSE(evidence.observe_child_states(
      tjy_forklift_navigation::kNavigationRuntimeUpstreamMask, 1U, start));
  EXPECT_FALSE(evidence.observe_child_states(
      tjy_forklift_navigation::navigation_child_bit(
        tjy_forklift_navigation::NavigationRuntimeChild::kControlOdometry),
      2U, start + 1ms));
  EXPECT_TRUE(evidence.observe_child_states(
      tjy_forklift_navigation::kNavigationRuntimeRequiredMask,
      3U, start + 2ms));
  EXPECT_TRUE(evidence.observe_odometry_status(
      true, 0U, 1U, 1U, 1U, start + 2ms));
  const auto snapshot = evidence.evaluate(start + 3ms, true);
  EXPECT_TRUE(snapshot.ready);
}

TEST(NavigationRuntimeEvidence, IdenticalHeartbeatsRefreshAndExactBoundaryExpires)
{
  Evidence evidence(Config{300ms});
  const auto start = Evidence::TimePoint{} + 1s;
  observe_ready(evidence, start);
  const auto heartbeat = start + 200ms;
  EXPECT_TRUE(evidence.observe_graph(
      tjy_forklift_navigation::kNavigationRuntimeRequiredMask, heartbeat));
  EXPECT_TRUE(evidence.observe_child_states(
      tjy_forklift_navigation::kNavigationRuntimeRequiredMask, 2U, heartbeat));
  EXPECT_TRUE(evidence.observe_odometry_status(
      true, 0U, 1U, 10U, 20U, heartbeat));
  EXPECT_TRUE(evidence.evaluate(start + 499ms, true).ready);
  EXPECT_FALSE(evidence.evaluate(start + 500ms, true).ready);
}

TEST(NavigationRuntimeEvidence, ContradictoryRevisionAndClockRegressionLatch)
{
  Evidence evidence(Config{300ms});
  const auto start = Evidence::TimePoint{} + 1s;
  observe_ready(evidence, start);
  EXPECT_FALSE(evidence.observe_odometry_status(
      false, 1U, 1U, 10U, 20U, start + 2ms));
  EXPECT_FALSE(evidence.observe_graph(
      tjy_forklift_navigation::kNavigationRuntimeRequiredMask, start - 1ms));
  const auto snapshot = evidence.evaluate(start + 3ms, true);
  EXPECT_FALSE(snapshot.ready);
  EXPECT_NE(
    snapshot.issue_mask & tjy_forklift_navigation::kNavigationRuntimeEvidenceFault,
    0U);
}

TEST(NavigationRuntimeEvidence, EnabledKeepoutRequiresBothLifecycleChildrenBeforeIntent)
{
  const auto required =
    tjy_forklift_navigation::kNavigationRuntimeRequiredMask |
    tjy_forklift_navigation::kNavigationRuntimeKeepoutMask;
  Evidence evidence(Config{300ms, required, true});
  const auto start = Evidence::TimePoint{} + 1s;
  EXPECT_TRUE(evidence.observe_graph(required, start));

  const auto upstream = required & ~tjy_forklift_navigation::kNavigationRuntimeIntentMask;
  EXPECT_FALSE(evidence.observe_child_states(upstream, 1U, start + 1ms));
  EXPECT_TRUE(evidence.observe_odometry_status(
      true, 0U, 1U, 10U, 20U, start + 1ms));
  EXPECT_TRUE(evidence.observe_child_states(required, 2U, start + 2ms));
  auto snapshot = evidence.evaluate(start + 3ms, true);
  EXPECT_FALSE(snapshot.ready);
  EXPECT_NE(
    snapshot.issue_mask &
    tjy_forklift_navigation::kNavigationRuntimeKeepoutStatusMissing,
    0U);

  EXPECT_TRUE(evidence.observe_keepout_status(
      true, 0U, 3U, 7U, 1U, start + 4ms));
  EXPECT_TRUE(evidence.evaluate(start + 5ms, true).ready);

  const auto missing_filter = required &
    ~tjy_forklift_navigation::navigation_child_bit(
      tjy_forklift_navigation::NavigationRuntimeChild::kCostmapFilterInfoServer);
  EXPECT_FALSE(evidence.observe_child_states(missing_filter, 3U, start + 6ms));
  snapshot = evidence.evaluate(start + 7ms, true);
  EXPECT_FALSE(snapshot.ready);
  EXPECT_NE(
    snapshot.issue_mask & tjy_forklift_navigation::kNavigationRuntimeChildInactive,
    0U);
}

TEST(NavigationRuntimeEvidence, KeepoutStatusMustStayFreshReadyAndTaskMonotonic)
{
  const auto required =
    tjy_forklift_navigation::kNavigationRuntimeRequiredMask |
    tjy_forklift_navigation::kNavigationRuntimeKeepoutMask;
  Evidence evidence(Config{300ms, required, true});
  const auto start = Evidence::TimePoint{} + 1s;
  EXPECT_TRUE(evidence.observe_graph(required, start));
  const auto upstream = required & ~tjy_forklift_navigation::kNavigationRuntimeIntentMask;
  EXPECT_FALSE(evidence.observe_child_states(upstream, 1U, start));
  EXPECT_TRUE(evidence.observe_child_states(required, 2U, start + 1ms));
  EXPECT_TRUE(evidence.observe_odometry_status(
      true, 0U, 1U, 10U, 20U, start + 1ms));

  // 启动期尚无Mission事实只保持等待，不能把正常启动顺序锁成永久故障。
  EXPECT_FALSE(evidence.observe_keepout_status(
      false, 1U, 0U, 0U, 0U, start + 2ms));
  EXPECT_EQ(
    evidence.evaluate(start + 3ms, true).issue_mask &
    tjy_forklift_navigation::kNavigationRuntimeEvidenceFault,
    0U);

  EXPECT_FALSE(evidence.observe_keepout_status(
      false, 4U, 3U, 7U, 1U, start + 4ms));
  auto snapshot = evidence.evaluate(start + 5ms, true);
  EXPECT_FALSE(snapshot.ready);
  EXPECT_NE(
    snapshot.issue_mask &
    tjy_forklift_navigation::kNavigationRuntimeKeepoutStatusNotReady,
    0U);

  EXPECT_TRUE(evidence.observe_keepout_status(
      true, 0U, 3U, 7U, 2U, start + 6ms));
  EXPECT_TRUE(evidence.evaluate(start + 7ms, true).ready);

  // mask revision是进程内计数；节点重启后同一持久任务可从1重新建立回执。
  EXPECT_TRUE(evidence.observe_keepout_status(
      true, 0U, 3U, 7U, 1U, start + 8ms));
  EXPECT_TRUE(evidence.evaluate(start + 9ms, true).ready);

  EXPECT_TRUE(evidence.observe_graph(required, start + 200ms));
  EXPECT_TRUE(evidence.observe_child_states(required, 2U, start + 200ms));
  EXPECT_TRUE(evidence.observe_odometry_status(
      true, 0U, 1U, 10U, 20U, start + 200ms));
  snapshot = evidence.evaluate(start + 308ms, true);
  EXPECT_FALSE(snapshot.ready);
  EXPECT_NE(
    snapshot.issue_mask &
    tjy_forklift_navigation::kNavigationRuntimeKeepoutStatusStale,
    0U);

  EXPECT_FALSE(evidence.observe_keepout_status(
      false, 1U, 0U, 0U, 0U, start + 309ms));
  EXPECT_FALSE(evidence.observe_keepout_status(
      true, 0U, 2U, 99U, 3U, start + 310ms));
  snapshot = evidence.evaluate(start + 311ms, true);
  EXPECT_NE(
    snapshot.issue_mask & tjy_forklift_navigation::kNavigationRuntimeEvidenceFault,
    0U);
}

}  // namespace
