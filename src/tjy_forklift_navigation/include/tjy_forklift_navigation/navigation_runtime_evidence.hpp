#ifndef TJY_FORKLIFT_NAVIGATION__NAVIGATION_RUNTIME_EVIDENCE_HPP_
#define TJY_FORKLIFT_NAVIGATION__NAVIGATION_RUNTIME_EVIDENCE_HPP_

#include <chrono>
#include <cstddef>
#include <cstdint>

namespace tjy_forklift_navigation
{

enum class NavigationRuntimeChild : std::uint8_t
{
  kControlOdometry = 0U,
  kMapServer = 1U,
  kPlannerServer = 2U,
  kControllerServer = 3U,
  kBehaviorServer = 4U,
  kBtNavigator = 5U,
  kVelocitySmoother = 6U,
  // Intent is deliberately last. A complete upstream-active observation must
  // precede every transition of this child to active.
  kNavigationIntent = 7U,
  kKeepoutMask = 8U,
  kCostmapFilterInfoServer = 9U,
};

constexpr std::size_t kNavigationRuntimeBaseChildCount = 8U;
constexpr std::size_t kNavigationRuntimeChildCount = 10U;

constexpr std::uint32_t navigation_child_bit(
  NavigationRuntimeChild child) noexcept
{
  return 1U << static_cast<std::uint8_t>(child);
}

constexpr std::uint32_t kNavigationRuntimeRequiredMask =
  (1U << kNavigationRuntimeBaseChildCount) - 1U;
constexpr std::uint32_t kNavigationRuntimeKeepoutMask =
  navigation_child_bit(NavigationRuntimeChild::kKeepoutMask) |
  navigation_child_bit(NavigationRuntimeChild::kCostmapFilterInfoServer);
constexpr std::uint32_t kNavigationRuntimeAllMask =
  (1U << kNavigationRuntimeChildCount) - 1U;
constexpr std::uint32_t kNavigationRuntimeIntentMask =
  navigation_child_bit(NavigationRuntimeChild::kNavigationIntent);
constexpr std::uint32_t kNavigationRuntimeUpstreamMask =
  kNavigationRuntimeRequiredMask & ~kNavigationRuntimeIntentMask;

enum NavigationRuntimeEvidenceIssue : std::uint32_t
{
  kNavigationRuntimeEvidenceNone = 0U,
  kNavigationRuntimeLifecycleInactive = 1U << 0U,
  kNavigationRuntimeGraphMissing = 1U << 1U,
  kNavigationRuntimeStateMissing = 1U << 2U,
  kNavigationRuntimeStateStale = 1U << 3U,
  kNavigationRuntimeChildInactive = 1U << 4U,
  kNavigationRuntimeOdometryMissing = 1U << 5U,
  kNavigationRuntimeOdometryStale = 1U << 6U,
  kNavigationRuntimeOdometryInvalid = 1U << 7U,
  kNavigationRuntimeActivationOrder = 1U << 8U,
  kNavigationRuntimeEvidenceFault = 1U << 9U,
  kNavigationRuntimeKeepoutStatusMissing = 1U << 10U,
  kNavigationRuntimeKeepoutStatusStale = 1U << 11U,
  kNavigationRuntimeKeepoutStatusNotReady = 1U << 12U,
};

struct NavigationRuntimeEvidenceConfig
{
  std::chrono::steady_clock::duration maximum_age{};
  std::uint32_t required_mask{kNavigationRuntimeRequiredMask};
  bool keepout_status_required{false};
};

struct NavigationRuntimeEvidenceSnapshot
{
  bool ready{false};
  std::uint32_t graph_mask{};
  std::uint32_t active_mask{};
  std::uint32_t required_mask{kNavigationRuntimeRequiredMask};
  bool odometry_fresh{false};
  bool keepout_status_fresh{false};
  std::uint32_t issue_mask{
    kNavigationRuntimeLifecycleInactive |
    kNavigationRuntimeGraphMissing |
    kNavigationRuntimeStateMissing |
    kNavigationRuntimeOdometryMissing};
  std::uint64_t revision{};
};

// Evidence is committed only from complete lifecycle GetState rounds. This
// prevents response arrival order or a missed short-lived activation state
// from being mistaken for an activation-order fault.
class NavigationRuntimeEvidence final
{
public:
  using Clock = std::chrono::steady_clock;
  using TimePoint = Clock::time_point;

  explicit NavigationRuntimeEvidence(NavigationRuntimeEvidenceConfig config);

  bool observe_graph(std::uint32_t exact_identity_mask, TimePoint now) noexcept;
  bool observe_child_states(
    std::uint32_t active_mask, std::uint64_t round_revision,
    TimePoint now) noexcept;
  bool observe_odometry_status(
    bool valid, std::uint32_t reason_mask, std::uint64_t status_revision,
    std::uint64_t source_feedback_revision,
    std::uint64_t source_health_revision, TimePoint now) noexcept;
  bool observe_keepout_status(
    bool ready, std::uint32_t issue_mask, std::uint64_t task_epoch,
    std::uint64_t mission_revision, std::uint64_t mask_revision,
    TimePoint now) noexcept;
  void latch_fault() noexcept;

  NavigationRuntimeEvidenceSnapshot evaluate(
    TimePoint now, bool lifecycle_active) noexcept;

private:
  bool accept_time(TimePoint now) noexcept;
  static bool fresh(
    bool seen, TimePoint received_at, TimePoint now,
    Clock::duration maximum_age) noexcept;

  NavigationRuntimeEvidenceConfig config_;
  NavigationRuntimeEvidenceSnapshot snapshot_;
  bool graph_seen_{false};
  bool state_seen_{false};
  bool odometry_seen_{false};
  bool odometry_valid_{false};
  bool keepout_status_seen_{false};
  bool keepout_status_ready_{false};
  bool activation_order_fault_{false};
  bool time_seen_{false};
  bool fault_latched_{false};
  std::uint32_t graph_mask_{};
  std::uint32_t active_mask_{};
  std::uint32_t odometry_reason_mask_{};
  std::uint64_t state_round_revision_{};
  std::uint64_t odometry_status_revision_{};
  std::uint64_t source_feedback_revision_{};
  std::uint64_t source_health_revision_{};
  std::uint32_t keepout_issue_mask_{};
  std::uint64_t keepout_task_epoch_{};
  std::uint64_t keepout_mission_revision_{};
  TimePoint graph_received_at_{};
  TimePoint state_received_at_{};
  TimePoint odometry_received_at_{};
  TimePoint keepout_status_received_at_{};
  TimePoint last_time_{};
};

}  // namespace tjy_forklift_navigation

#endif  // TJY_FORKLIFT_NAVIGATION__NAVIGATION_RUNTIME_EVIDENCE_HPP_
