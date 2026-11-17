#ifndef TJY_FORKLIFT_LOCALIZATION__ROS_LOCALIZATION_ADAPTER_HPP_
#define TJY_FORKLIFT_LOCALIZATION__ROS_LOCALIZATION_ADAPTER_HPP_

#include <chrono>
#include <cstdint>
#include <optional>

#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"

#include "tjy_forklift_localization/localization_quality_gate.hpp"

namespace tjy_forklift_localization
{

// Adapter-only faults occupy bits that do not overlap LocalizationIssue.
enum class LocalizationAdapterIssue : std::uint32_t
{
  kNone = 0U,
  kInvalidQuaternion = 1U << 21U,
  kInvalidSourceTime = 1U << 22U,
  kFrozenMapUnconfirmed = 1U << 23U,
};

struct LocalizationRosAdapterPolicy
{
  LocalizationQualityPolicy quality;
  // The production quality publisher requires a live-to-frozen graph match.
  // The aggregate may reuse this adapter for source freshness alone.
  bool require_frozen_map_match{false};
};

struct LocalizationQualityOutput
{
  // This tuple is atomic control-plane telemetry. Consumers must supervise its
  // local receipt time and must not reconstruct permission from diagnostics.
  bool motion_permitted{};
  std::uint32_t issue_mask{};
  std::uint64_t revision{};
};

constexpr std::uint32_t adapter_issue_bit(LocalizationAdapterIssue issue)
{
  return static_cast<std::uint32_t>(issue);
}

// Cartographer ROS 2 can publish tracked_pose as PoseStamped but does not
// publish a validated covariance estimate. This adapter checks map frame,
// finite pose, quaternion and source age; the production publisher also
// requires a committed live-to-frozen graph match and a newer source pose.
// It does not certify absolute localization accuracy or map continuity.
class LocalizationRosAdapter
{
public:
  explicit LocalizationRosAdapter(LocalizationRosAdapterPolicy policy);

  LocalizationQualityOutput observe_pose(
    const geometry_msgs::msg::PoseStamped & message,
    const builtin_interfaces::msg::Time & ros_now,
    std::chrono::steady_clock::time_point receipt_time);

  LocalizationQualityOutput evaluate(std::chrono::steady_clock::time_point now);

  LocalizationQualityOutput observe_frozen_map_match(
    bool confirmed, std::chrono::steady_clock::time_point receipt_time);
  bool frozen_map_match_confirmed() const noexcept;

  diagnostic_msgs::msg::DiagnosticStatus make_diagnostic_status(
    const LocalizationQualityOutput & output) const;

private:
  LocalizationQualityOutput decide(std::chrono::steady_clock::time_point now);
  LocalizationQualityOutput publish(std::uint32_t issue_mask);

  LocalizationRosAdapterPolicy policy_;
  LocalizationQualityGate gate_;
  std::string latest_pose_frame_;
  bool latest_quaternion_invalid_{};
  std::int64_t last_source_ns_{};
  std::uint32_t source_time_issue_{};
  bool has_output_{};
  std::uint32_t last_issue_mask_{};
  std::uint64_t revision_{};
  std::optional<std::chrono::steady_clock::time_point> frozen_map_confirmed_at_;
  std::optional<std::chrono::steady_clock::time_point> latest_pose_source_time_;
};

}  // namespace tjy_forklift_localization

#endif  // TJY_FORKLIFT_LOCALIZATION__ROS_LOCALIZATION_ADAPTER_HPP_
