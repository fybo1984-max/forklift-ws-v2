#ifndef TJY_FORKLIFT_LOCALIZATION__LOCALIZATION_QUALITY_GATE_HPP_
#define TJY_FORKLIFT_LOCALIZATION__LOCALIZATION_QUALITY_GATE_HPP_

#include <chrono>
#include <cstdint>
#include <string>

namespace tjy_forklift_localization
{

enum class LocalizationIssue : std::uint32_t
{
  kNone = 0U,
  kMissing = 1U << 0U,
  kStale = 1U << 1U,
  kFutureTimestamp = 1U << 2U,
  kFrameMismatch = 1U << 3U,
  kNonFinitePose = 1U << 4U,
  kSampleTimeRegressed = 1U << 8U,
  kEvaluationTimeRegressed = 1U << 9U,
};

struct LocalizationQualityPolicy
{
  std::string expected_map_frame;
  std::chrono::steady_clock::duration maximum_age;
  std::chrono::steady_clock::duration maximum_future_skew;
};

struct LocalizationSample
{
  std::chrono::steady_clock::time_point stamp;
  std::string frame_id;
  // Pose is map->base in metres/radians; yaw must be finite but need not be
  // normalized because upstream estimators may expose a continuous angle.
  double x_m{};
  double y_m{};
  double yaw_rad{};
};

struct LocalizationDecision
{
  bool navigation_usable{};
  std::uint32_t issue_mask{};
  // Changes whenever the effective issue set changes. A false->true pulse is
  // therefore observable even if navigation evaluates less often.
  std::uint64_t revision{};
};

class LocalizationQualityGate
{
public:
  explicit LocalizationQualityGate(LocalizationQualityPolicy policy);

  LocalizationDecision observe(
    const LocalizationSample & sample,
    std::chrono::steady_clock::time_point now);
  LocalizationDecision evaluate(std::chrono::steady_clock::time_point now);

private:
  LocalizationDecision decide(std::chrono::steady_clock::time_point now);
  LocalizationDecision publish(std::uint32_t issue_mask);

  LocalizationQualityPolicy policy_;
  LocalizationSample sample_{};
  bool has_sample_{};
  bool has_evaluation_time_{};
  std::chrono::steady_clock::time_point last_evaluation_time_{};
  bool sample_time_regressed_{};
  bool evaluation_time_regressed_{};
  std::uint32_t last_issue_mask_{static_cast<std::uint32_t>(LocalizationIssue::kMissing)};
  std::uint64_t revision_{};
};

constexpr std::uint32_t issue_bit(LocalizationIssue issue)
{
  return static_cast<std::uint32_t>(issue);
}

}  // namespace tjy_forklift_localization

#endif  // TJY_FORKLIFT_LOCALIZATION__LOCALIZATION_QUALITY_GATE_HPP_
