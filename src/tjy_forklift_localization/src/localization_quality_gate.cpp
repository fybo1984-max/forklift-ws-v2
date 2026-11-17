#include "tjy_forklift_localization/localization_quality_gate.hpp"

#include <cmath>
#include <stdexcept>
#include <utility>

namespace tjy_forklift_localization
{
namespace
{

void add_issue(std::uint32_t & mask, LocalizationIssue issue)
{
  mask |= issue_bit(issue);
}

}  // namespace

LocalizationQualityGate::LocalizationQualityGate(LocalizationQualityPolicy policy)
: policy_(std::move(policy))
{
  if (policy_.expected_map_frame.empty() || policy_.expected_map_frame.front() == '/') {
    throw std::invalid_argument("expected_map_frame must be a relative ROS frame identifier");
  }
  if (policy_.maximum_age <= std::chrono::steady_clock::duration::zero()) {
    throw std::invalid_argument("maximum_age must be positive");
  }
  if (policy_.maximum_future_skew < std::chrono::steady_clock::duration::zero()) {
    throw std::invalid_argument("maximum_future_skew must be non-negative");
  }
}

LocalizationDecision LocalizationQualityGate::observe(
  const LocalizationSample & sample, std::chrono::steady_clock::time_point now)
{
  if (has_sample_ && sample.stamp < sample_.stamp) {
    sample_time_regressed_ = true;
  } else {
    sample_ = sample;
    has_sample_ = true;
  }
  return decide(now);
}

LocalizationDecision LocalizationQualityGate::evaluate(
  std::chrono::steady_clock::time_point now)
{
  return decide(now);
}

LocalizationDecision LocalizationQualityGate::decide(
  std::chrono::steady_clock::time_point now)
{
  if (has_evaluation_time_ && now < last_evaluation_time_) {
    evaluation_time_regressed_ = true;
  } else {
    last_evaluation_time_ = now;
    has_evaluation_time_ = true;
  }

  std::uint32_t mask = 0U;
  if (!has_sample_) {
    add_issue(mask, LocalizationIssue::kMissing);
  } else {
    if (sample_.stamp > now && sample_.stamp - now > policy_.maximum_future_skew) {
      add_issue(mask, LocalizationIssue::kFutureTimestamp);
    } else if (now > sample_.stamp && now - sample_.stamp > policy_.maximum_age) {
      add_issue(mask, LocalizationIssue::kStale);
    }
    if (sample_.frame_id != policy_.expected_map_frame) {
      add_issue(mask, LocalizationIssue::kFrameMismatch);
    }
    if (!std::isfinite(sample_.x_m) || !std::isfinite(sample_.y_m) ||
      !std::isfinite(sample_.yaw_rad))
    {
      add_issue(mask, LocalizationIssue::kNonFinitePose);
    }
  }
  if (sample_time_regressed_) {
    add_issue(mask, LocalizationIssue::kSampleTimeRegressed);
  }
  if (evaluation_time_regressed_) {
    add_issue(mask, LocalizationIssue::kEvaluationTimeRegressed);
  }
  return publish(mask);
}

LocalizationDecision LocalizationQualityGate::publish(std::uint32_t issue_mask)
{
  if (issue_mask != last_issue_mask_) {
    ++revision_;
    last_issue_mask_ = issue_mask;
  }
  return {issue_mask == 0U, issue_mask, revision_};
}

}  // namespace tjy_forklift_localization
