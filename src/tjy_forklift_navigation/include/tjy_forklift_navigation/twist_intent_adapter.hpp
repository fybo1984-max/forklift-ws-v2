#ifndef TJY_FORKLIFT_NAVIGATION__TWIST_INTENT_ADAPTER_HPP_
#define TJY_FORKLIFT_NAVIGATION__TWIST_INTENT_ADAPTER_HPP_

#include <chrono>
#include <cstdint>
#include <optional>

#include "geometry_msgs/msg/twist.hpp"

namespace tjy_forklift_navigation
{

enum class IntentAuthority
{
  kNone,
  kNavigation,
  kOther,
};

enum class TwistIntentIssue : std::uint32_t
{
  kNone = 0U,
  kNoNavigationAuthority = 1U << 0U,
  kMissingCommand = 1U << 1U,
  kStaleCommand = 1U << 2U,
  kLifecycleInactive = 1U << 3U,
  kInvalidTwist = 1U << 4U,
  kUnsupportedInPlaceRotation = 1U << 5U,
  kSpeedLimitExceeded = 1U << 6U,
  kSteeringLimitExceeded = 1U << 7U,
  kAuthorityConflict = 1U << 8U,
  kClockRegressed = 1U << 9U,
  kSequenceExhausted = 1U << 10U,
  kRuntimeFault = 1U << 11U,
  kBelowMinimumWheelSpeed = 1U << 12U,
  kWheelSpeedLimitExceeded = 1U << 13U,
  kOdometryUnavailable = 1U << 14U,
  kKeepoutUnavailable = 1U << 15U,
  kReverseMotionUnsupported = 1U << 16U,
  kC32Unavailable = 1U << 17U,
};

constexpr std::uint32_t twist_intent_issue_bit(TwistIntentIssue issue) noexcept
{
  return static_cast<std::uint32_t>(issue);
}

struct TwistIntentPolicy
{
  // SI units and REP-103 body frame: +x forward, +z yaw counter-clockwise.
  double maximum_linear_speed_mps{};
  double effective_wheelbase_m{};
  double maximum_steering_angle_rad{};
  double minimum_nonzero_wheel_speed_mps{};
  double maximum_wheel_speed_mps{};
  std::chrono::steady_clock::duration command_timeout{};
};

struct NavigationIntent
{
  bool publish{};
  bool park{true};
  std::uint64_t authority_epoch{};
  std::uint64_t sequence{};
  double linear_x_mps{};
  double angular_z_rad_s{};
  std::uint32_t issue_mask{};
};

// Converts Nav2 body Twist into an SI intent only. It cannot open CAN, encode
// frames or bypass the sole-owner safety gate. Every nonzero command remains
// bound to the current navigation authority epoch and a fresh local receipt.
class TwistIntentAdapter final
{
public:
  using TimePoint = std::chrono::steady_clock::time_point;

  explicit TwistIntentAdapter(TwistIntentPolicy policy);

  // This accepts only the acknowledgement published by the sole owner after
  // its arbiter accepted the epoch. It must not be fed the mission request.
  bool observe_authority_ack(
    IntentAuthority authority, std::uint64_t epoch, TimePoint received_at) noexcept;

  NavigationIntent observe_twist(
    const geometry_msgs::msg::Twist & twist, TimePoint received_at,
    bool lifecycle_active) noexcept;

  // Called by the runtime heartbeat. Fresh motion is never repeated here:
  // only a new Nav2 callback may renew a nonzero intent. Missing/stale input,
  // inactive lifecycle and faults produce revisioned park intents instead.
  NavigationIntent heartbeat(TimePoint now, bool lifecycle_active) noexcept;

  NavigationIntent force_park(
    TimePoint now, TwistIntentIssue reason, bool clear_motion = true) noexcept;

  bool fault_latched() const noexcept;
  IntentAuthority authority() const noexcept;
  std::uint64_t authority_epoch() const noexcept;

private:
  bool accept_time(TimePoint time) noexcept;
  std::uint32_t validate_twist(const geometry_msgs::msg::Twist & twist) const noexcept;
  NavigationIntent emit(
    bool park, double linear_x_mps, double angular_z_rad_s,
    std::uint32_t issue_mask) noexcept;
  NavigationIntent no_output(std::uint32_t issue_mask) const noexcept;

  TwistIntentPolicy policy_;
  IntentAuthority authority_{IntentAuthority::kNone};
  std::uint64_t authority_epoch_{};
  std::uint64_t sequence_{};
  std::optional<TimePoint> last_time_;
  std::optional<TimePoint> last_twist_time_;
  bool latest_twist_is_park_{true};
  bool initial_epoch_park_pending_{false};
  bool fault_latched_{};
  std::uint32_t fault_mask_{};
};

}  // namespace tjy_forklift_navigation

#endif  // TJY_FORKLIFT_NAVIGATION__TWIST_INTENT_ADAPTER_HPP_
