#ifndef TJY_FORKLIFT_NAVIGATION__CONTROL_ODOMETRY_ADAPTER_HPP_
#define TJY_FORKLIFT_NAVIGATION__CONTROL_ODOMETRY_ADAPTER_HPP_

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>

#include "tjy_forklift_interfaces/msg/hardware_feedback.hpp"

namespace tjy_forklift_navigation
{

enum class ControlOdometryIssue : std::uint32_t
{
  kNone = 0U,
  kNoFreshFeedback = 1U << 0U,
  kInvalidChannel = 1U << 1U,
  kHardwareHealth = 1U << 2U,
  kLinkUnavailable = 1U << 3U,
  kSteeringEnvelope = 1U << 4U,
  kSpeedEnvelope = 1U << 5U,
  kMalformedFeedback = 1U << 6U,
};

struct ControlOdometryConfig
{
  // The driven/steered wheel is +wheelbase along base +x. Distances are metres,
  // angles radians and speeds m/s in REP-103 base_footprint convention.
  std::string base_frame;
  double effective_wheelbase_m{};
  double maximum_steering_angle_rad{};
  double maximum_wheel_speed_mps{};
  std::chrono::nanoseconds feedback_timeout{};
};

struct ControlOdometryDecision
{
  bool publish{false};
  bool fault_latched{false};
  ControlOdometryIssue issue{ControlOdometryIssue::kNoFreshFeedback};
  double linear_x_mps{};
  double angular_z_rad_s{};
  std::uint64_t source_feedback_revision{};
  std::uint64_t source_health_revision{};
};

// Converts the sole owner's decoded driven-wheel and steering feedback into
// base-frame twist for Nav2. It never integrates pose, broadcasts TF, opens CAN
// or substitutes zero velocity for invalid feedback.
class ControlOdometryAdapter final
{
public:
  using TimePoint = std::chrono::steady_clock::time_point;

  explicit ControlOdometryAdapter(ControlOdometryConfig config);

  ControlOdometryDecision observe(
    const tjy_forklift_interfaces::msg::HardwareFeedback & feedback,
    TimePoint received_at) noexcept;
  ControlOdometryDecision evaluate(TimePoint now) noexcept;

private:
  static bool feedback_payload_equal(
    const tjy_forklift_interfaces::msg::HardwareFeedback & left,
    const tjy_forklift_interfaces::msg::HardwareFeedback & right) noexcept;
  static bool health_payload_equal(
    const tjy_forklift_interfaces::msg::HardwareFeedback & left,
    const tjy_forklift_interfaces::msg::HardwareFeedback & right) noexcept;
  static bool counters_regressed(
    const tjy_forklift_interfaces::msg::HardwareFeedback & current,
    const tjy_forklift_interfaces::msg::HardwareFeedback & previous) noexcept;
  static bool valid_link_state(std::uint8_t state) noexcept;
  static bool link_available(std::uint8_t state) noexcept;
  void latch_fault() noexcept;
  ControlOdometryDecision decide(TimePoint now) noexcept;

  ControlOdometryConfig config_;
  std::optional<tjy_forklift_interfaces::msg::HardwareFeedback> latest_;
  std::optional<TimePoint> received_at_;
  std::optional<TimePoint> last_time_;
  std::optional<std::int64_t> last_ros_stamp_ns_;
  bool fault_latched_{false};
};

constexpr std::uint32_t issue_mask(ControlOdometryIssue issue) noexcept
{
  return static_cast<std::uint32_t>(issue);
}

}  // namespace tjy_forklift_navigation

#endif  // TJY_FORKLIFT_NAVIGATION__CONTROL_ODOMETRY_ADAPTER_HPP_
