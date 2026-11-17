#include <gtest/gtest.h>

#include <chrono>
#include <limits>
#include <stdexcept>

#include "tjy_forklift_localization/localization_quality_gate.hpp"

namespace localization = tjy_forklift_localization;
using namespace std::chrono_literals;

namespace
{

localization::LocalizationQualityPolicy policy()
{
  return {"map", 300ms, 0ms};
}

localization::LocalizationSample valid_sample(std::chrono::steady_clock::time_point stamp)
{
  return {stamp, "map", 1.0, 2.0, 0.1};
}

bool has_issue(
  const localization::LocalizationDecision & decision,
  localization::LocalizationIssue issue)
{
  return (decision.issue_mask & localization::issue_bit(issue)) != 0U;
}

}  // namespace

TEST(LocalizationQualityGate, RequiresInjectedValidPolicy)
{
  auto invalid = policy();
  invalid.maximum_age = 0ms;
  EXPECT_THROW(localization::LocalizationQualityGate gate(invalid), std::invalid_argument);

  invalid = policy();
  invalid.expected_map_frame = "/map";
  EXPECT_THROW(localization::LocalizationQualityGate gate(invalid), std::invalid_argument);
}

TEST(LocalizationQualityGate, GatesFreshFiniteMapPose)
{
  localization::LocalizationQualityGate gate(policy());
  const auto now = std::chrono::steady_clock::time_point(1s);
  EXPECT_TRUE(has_issue(gate.evaluate(now), localization::LocalizationIssue::kMissing));

  const auto accepted = gate.observe(valid_sample(now), now);
  EXPECT_TRUE(accepted.navigation_usable);

  auto wrong = valid_sample(now + 1ms);
  wrong.frame_id = "odom";
  const auto rejected = gate.observe(wrong, now + 1ms);
  EXPECT_FALSE(rejected.navigation_usable);
  EXPECT_TRUE(has_issue(rejected, localization::LocalizationIssue::kFrameMismatch));
}

TEST(LocalizationQualityGate, RevisionExposesStalePulseAndRecovery)
{
  localization::LocalizationQualityGate gate(policy());
  const auto start = std::chrono::steady_clock::time_point(1s);

  const auto fresh = gate.observe(valid_sample(start), start);
  const auto stale = gate.evaluate(start + 301ms);
  const auto recovered = gate.observe(valid_sample(start + 302ms), start + 302ms);

  EXPECT_TRUE(fresh.navigation_usable);
  EXPECT_FALSE(stale.navigation_usable);
  EXPECT_TRUE(has_issue(stale, localization::LocalizationIssue::kStale));
  EXPECT_TRUE(recovered.navigation_usable);
  EXPECT_LT(fresh.revision, stale.revision);
  EXPECT_LT(stale.revision, recovered.revision);
}

TEST(LocalizationQualityGate, RejectsNonFinitePose)
{
  localization::LocalizationQualityGate gate(policy());
  const auto now = std::chrono::steady_clock::time_point(1s);
  auto sample = valid_sample(now);
  sample.yaw_rad = std::numeric_limits<double>::quiet_NaN();
  const auto decision = gate.observe(sample, now);
  EXPECT_FALSE(decision.navigation_usable);
  EXPECT_TRUE(has_issue(decision, localization::LocalizationIssue::kNonFinitePose));
}

TEST(LocalizationQualityGate, TimeRegressionLatchesFailClosed)
{
  localization::LocalizationQualityGate gate(policy());
  const auto start = std::chrono::steady_clock::time_point(2s);
  ASSERT_TRUE(gate.observe(valid_sample(start), start).navigation_usable);

  const auto sample_regression = gate.observe(valid_sample(start - 1ms), start + 1ms);
  EXPECT_FALSE(sample_regression.navigation_usable);
  EXPECT_TRUE(has_issue(
    sample_regression, localization::LocalizationIssue::kSampleTimeRegressed));

  const auto evaluation_regression = gate.evaluate(start - 1ms);
  EXPECT_FALSE(evaluation_regression.navigation_usable);
  EXPECT_TRUE(has_issue(
    evaluation_regression, localization::LocalizationIssue::kEvaluationTimeRegressed));
}
