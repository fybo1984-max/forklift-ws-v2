#ifndef TJY_FORKLIFT_LOCALIZATION__LOCALIZATION_RUNTIME_EVIDENCE_HPP_
#define TJY_FORKLIFT_LOCALIZATION__LOCALIZATION_RUNTIME_EVIDENCE_HPP_

#include <chrono>
#include <cstdint>

namespace tjy_forklift_localization
{

enum LocalizationRuntimeEvidenceIssue : std::uint32_t
{
  kLocalizationRuntimeEvidenceNone = 0U,
  kLocalizationRuntimeLifecycleInactive = 1U << 0U,
  kLocalizationRuntimeCartographerMissing = 1U << 1U,
  kLocalizationRuntimeQualityNodeMissing = 1U << 2U,
  kLocalizationRuntimeTrackedPoseMissing = 1U << 3U,
  kLocalizationRuntimeTrackedPoseStale = 1U << 4U,
  kLocalizationRuntimeTrackedPoseInvalid = 1U << 5U,
  kLocalizationRuntimeQualityMissing = 1U << 6U,
  kLocalizationRuntimeQualityStale = 1U << 7U,
  kLocalizationRuntimeQualityInvalid = 1U << 8U,
  kLocalizationRuntimeTfMissing = 1U << 9U,
  kLocalizationRuntimeTfStale = 1U << 10U,
  kLocalizationRuntimeTfInvalid = 1U << 11U,
  kLocalizationRuntimeEvidenceFault = 1U << 12U,
};

struct LocalizationRuntimeEvidenceConfig
{
  std::chrono::steady_clock::duration maximum_age{};
};

struct LocalizationRuntimeEvidenceSnapshot
{
  bool ready{false};
  bool cartographer_present{false};
  bool quality_node_present{false};
  bool tracked_pose_fresh{false};
  bool quality_fresh{false};
  bool tf_fresh{false};
  std::uint32_t issue_mask{kLocalizationRuntimeLifecycleInactive |
    kLocalizationRuntimeCartographerMissing |
    kLocalizationRuntimeQualityNodeMissing |
    kLocalizationRuntimeTrackedPoseMissing |
    kLocalizationRuntimeQualityMissing |
    kLocalizationRuntimeTfMissing};
  std::uint64_t revision{};
};

// Combines independent evidence for the complete frozen-map localization
// runtime. A lifecycle state alone is insufficient: Cartographer graph
// identity, raw tracked-pose receipt, the quality gate and both dynamic TF
// edges must remain fresh in the same local steady-clock domain.
class LocalizationRuntimeEvidence final
{
public:
  using Clock = std::chrono::steady_clock;
  using TimePoint = Clock::time_point;

  explicit LocalizationRuntimeEvidence(LocalizationRuntimeEvidenceConfig config);

  bool observe_graph(
    bool exactly_one_cartographer, bool exactly_one_quality_node,
    TimePoint now) noexcept;
  bool observe_tracked_pose(bool valid, TimePoint now) noexcept;
  bool observe_quality(
    bool motion_permitted, std::uint32_t issue_mask,
    std::uint64_t source_revision, TimePoint now) noexcept;
  bool observe_tf(bool valid, bool source_fresh, TimePoint now) noexcept;
  void latch_fault() noexcept;

  LocalizationRuntimeEvidenceSnapshot evaluate(
    TimePoint now, bool lifecycle_active) noexcept;

private:
  bool accept_time(TimePoint now) noexcept;
  static bool fresh(
    bool seen, TimePoint received_at, TimePoint now,
    Clock::duration maximum_age) noexcept;

  LocalizationRuntimeEvidenceConfig config_;
  LocalizationRuntimeEvidenceSnapshot snapshot_;
  bool graph_seen_{false};
  bool cartographer_present_{false};
  bool quality_node_present_{false};
  bool tracked_pose_seen_{false};
  bool tracked_pose_valid_{false};
  bool quality_seen_{false};
  bool quality_valid_{false};
  bool tf_seen_{false};
  bool tf_valid_{false};
  bool tf_source_fresh_{false};
  bool time_seen_{false};
  bool fault_latched_{false};
  std::uint64_t quality_revision_{};
  std::uint32_t quality_issue_mask_{};
  bool quality_motion_permitted_{false};
  TimePoint graph_received_at_{};
  TimePoint tracked_pose_received_at_{};
  TimePoint quality_received_at_{};
  TimePoint tf_received_at_{};
  TimePoint last_time_{};
};

}  // namespace tjy_forklift_localization

#endif  // TJY_FORKLIFT_LOCALIZATION__LOCALIZATION_RUNTIME_EVIDENCE_HPP_
