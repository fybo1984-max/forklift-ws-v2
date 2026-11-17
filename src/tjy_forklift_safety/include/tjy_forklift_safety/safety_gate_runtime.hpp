#ifndef TJY_FORKLIFT_SAFETY__SAFETY_GATE_RUNTIME_HPP_
#define TJY_FORKLIFT_SAFETY__SAFETY_GATE_RUNTIME_HPP_

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>

#include "tjy_forklift_interfaces/msg/hardware_feedback.hpp"
#include "tjy_forklift_interfaces/msg/safety_context.hpp"
#include "tjy_forklift_interfaces/msg/safety_gate.hpp"
#include "tjy_forklift_safety/olei_scan_adapter.hpp"

namespace tjy_forklift_safety
{

constexpr std::uint32_t kSafetyContextFaultHold = 1U << 7U;
constexpr std::uint32_t kSafetyRuntimeFaultHold = 1U << 8U;
constexpr std::uint32_t kSafetyLifecycleInactiveHold = 1U << 9U;
constexpr std::uint32_t kSafetySensorHealthHold = 1U << 10U;

struct SafetyContextDecision
{
  TravelDirection direction{TravelDirection::kStationary};
  LoadState load_state{LoadState::kLoaded};
  bool fresh{false};
  bool fault_latched{false};
  std::uint64_t revision{};
};

// Dynamic context is advisory only in the safe direction: missing, stale or
// UNKNOWN input selects both travel ends and the larger loaded footprint.
// Malformed/regressing input latches a hard hold instead of being ignored.
class SafetyContextInbox final
{
public:
  using TimePoint = NearFieldGuard::TimePoint;

  SafetyContextInbox(
    std::string expected_frame_id, std::chrono::nanoseconds timeout);
  bool observe(
    const tjy_forklift_interfaces::msg::SafetyContext & message,
    TimePoint received_at) noexcept;
  SafetyContextDecision evaluate(TimePoint now) noexcept;

private:
  void increment_revision() noexcept;
  void latch_fault() noexcept;

  std::string expected_frame_id_;
  std::chrono::nanoseconds timeout_;
  std::optional<tjy_forklift_interfaces::msg::SafetyContext> latest_;
  std::optional<TimePoint> received_at_;
  std::optional<TimePoint> last_time_;
  std::optional<SafetyContextDecision> previous_decision_;
  std::uint64_t revision_{};
  bool fault_latched_{false};
};

struct StationaryFeedbackDecision
{
  bool fresh{false};
  bool stationary{false};
  bool fault_latched{false};
  std::uint64_t revision{};
};

// Stationary requires continuous, fresh exact-zero feedback for the configured
// interval. No velocity deadband is used. Duplicate decoded revisions neither
// renew freshness nor establish a new zero interval after a gap.
class HardwareStationaryInbox final
{
public:
  using TimePoint = NearFieldGuard::TimePoint;

  HardwareStationaryInbox(
    std::string expected_frame_id, std::chrono::nanoseconds timeout,
    std::chrono::nanoseconds confirmation_duration);
  bool observe(
    const tjy_forklift_interfaces::msg::HardwareFeedback & message,
    TimePoint received_at) noexcept;
  StationaryFeedbackDecision evaluate(TimePoint now) noexcept;

private:
  void increment_revision() noexcept;
  void latch_fault() noexcept;

  std::string expected_frame_id_;
  std::chrono::nanoseconds timeout_;
  std::chrono::nanoseconds confirmation_duration_;
  std::optional<TimePoint> zero_since_;
  std::optional<tjy_forklift_interfaces::msg::HardwareFeedback> latest_;
  std::optional<TimePoint> received_at_;
  std::optional<TimePoint> last_time_;
  std::optional<StationaryFeedbackDecision> previous_decision_;
  std::uint64_t revision_{};
  bool fault_latched_{false};
};

// Produces the complete owner-facing SafetyGate without opening ROS or any
// device. gate_revision only represents a motion-permit/hard-hold transition
// (including a near-field pulse). Stationary feedback and travel direction are
// live fields, but their normal changes must not cancel an already admitted
// drive intent when the vehicle starts moving.
class SafetyGateComposer final
{
public:
  explicit SafetyGateComposer(std::string frame_id);

  tjy_forklift_interfaces::msg::SafetyGate compose(
    const NearFieldSafetyGateContribution & near_field,
    const SafetyContextDecision & context,
    const StationaryFeedbackDecision & stationary,
    bool sensor_health_ready,
    bool lifecycle_active,
    bool collision_enabled = true) noexcept;

  // A ROS callback/timer failure is a safety-input failure. It remains
  // latched so a later nominal sample cannot silently restore motion.
  void latch_runtime_fault() noexcept;
  bool fault_latched() const noexcept;

private:
  struct EffectiveState
  {
    bool motion_permitted{false};
    bool stationary_feedback_fresh{false};
    bool stationary{false};
    std::uint32_t hard_hold_mask{};
  };

  void advance_revision(std::uint64_t amount) noexcept;

  std::string frame_id_;
  std::optional<std::uint64_t> near_field_revision_;
  std::optional<EffectiveState> previous_state_;
  std::uint64_t revision_{};
  bool fault_latched_{false};
};

}  // namespace tjy_forklift_safety

#endif  // TJY_FORKLIFT_SAFETY__SAFETY_GATE_RUNTIME_HPP_
