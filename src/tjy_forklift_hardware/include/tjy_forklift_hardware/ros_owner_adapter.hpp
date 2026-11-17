#ifndef TJY_FORKLIFT_HARDWARE__ROS_OWNER_ADAPTER_HPP_
#define TJY_FORKLIFT_HARDWARE__ROS_OWNER_ADAPTER_HPP_

#include <array>
#include <chrono>
#include <cstdint>
#include <optional>
#include <string>
#include <utility>

#include "tjy_forklift_hardware/can_owner_runtime.hpp"
#include "tjy_forklift_hardware/can_owner_core.hpp"
#include "tjy_forklift_interfaces/msg/control_authority.hpp"
#include "tjy_forklift_interfaces/msg/hardware_feedback.hpp"
#include "tjy_forklift_interfaces/msg/safety_gate.hpp"
#include "tjy_forklift_interfaces/msg/vehicle_intent.hpp"

namespace tjy_forklift_hardware
{

constexpr std::uint32_t kRosOwnerAdapterFaultHold = 1U << 28U;
constexpr std::uint32_t kRosOwnerLifecycleInactiveHold = 1U << 26U;

// Lifecycle state constrains command eligibility only. Once deactivate,
// cleanup, error or shutdown is requested, the hold is terminal for this
// owner instance; the surrounding process must keep ticking parking output.
class OwnerLifecycleSafetyState final
{
public:
  bool mark_configured() noexcept;
  bool activate() noexcept;
  bool latch_terminal_hold() noexcept;
  bool latch_input_fault() noexcept;

  OwnerExternalGates constrain(const OwnerExternalGates & input) const noexcept;
  bool configured() const noexcept;
  bool active() const noexcept;
  bool terminal_hold_latched() const noexcept;
  bool input_fault_latched() const noexcept;

private:
  bool configured_{false};
  bool active_{false};
  bool terminal_hold_latched_{false};
  bool input_fault_latched_{false};
};

ForkHeightAdmission make_ros_fork_admission(
  const OwnerExternalGates & gates,
  const OwnerLifecycleSafetyState & lifecycle) noexcept;

std::optional<std::pair<ControlAuthority, std::uint64_t>> decode_control_authority(
  const tjy_forklift_interfaces::msg::ControlAuthority & message) noexcept;

std::optional<IntentEnvelope> decode_vehicle_intent(
  const tjy_forklift_interfaces::msg::VehicleIntent & message) noexcept;

// Stores the latest external safety decision in the owner's steady-clock
// domain. ROS header time is retained for diagnostics only and never extends a
// permit lease.
class SafetyGateInbox final
{
public:
  explicit SafetyGateInbox(std::chrono::nanoseconds timeout);

  bool observe(
    const tjy_forklift_interfaces::msg::SafetyGate & message,
    MonotonicTime received_at) noexcept;
  OwnerExternalGates evaluate(bool dual_owner_ready, MonotonicTime now) noexcept;

  bool fault_latched() const noexcept;

private:
  void increment_revision() noexcept;

  std::chrono::nanoseconds timeout_;
  std::optional<tjy_forklift_interfaces::msg::SafetyGate> latest_;
  std::optional<MonotonicTime> received_at_;
  std::optional<MonotonicTime> last_time_;
  std::uint64_t local_revision_{};
  bool stale_{true};
  bool fault_latched_{false};
};

// Converts the already-decoded sole-owner state into the ROS feedback
// contract. It never re-decodes a CAN frame and therefore cannot diverge from
// the protocol/freshness decisions that actually gated vehicle output.
class HardwareFeedbackAdapter final
{
public:
  explicit HardwareFeedbackAdapter(std::string frame_id);

  // Called only after the sole owner's arbiter accepted the authority update.
  // Publishing this acknowledgement prevents command producers from relying
  // on ordering between independent ROS authority and intent topics.
  bool observe_authority_ack(
    ControlAuthority authority, std::uint64_t epoch) noexcept;
  bool observe(const CanOwnerRuntimeCycle & cycle) noexcept;
  tjy_forklift_interfaces::msg::HardwareFeedback message() const;
  bool fault_latched() const noexcept;

private:
  static std::optional<std::size_t> bus_index(CanBusRole bus) noexcept;
  static std::uint8_t encode_link_state(CanLinkState state) noexcept;
  static bool channel_fresh(
    FeedbackChannel channel, const HealthDecision & health,
    bool feedback_monitoring_armed) noexcept;

  std::string frame_id_;
  std::array<std::optional<LinkSnapshot>, 2> links_;
  FeedbackSnapshot feedback_;
  HealthDecision health_;
  bool health_observed_{false};
  bool feedback_monitoring_armed_{false};
  std::optional<ControlAuthority> accepted_authority_;
  std::uint64_t accepted_authority_epoch_{};
  bool fault_latched_{false};
};

}  // namespace tjy_forklift_hardware

#endif  // TJY_FORKLIFT_HARDWARE__ROS_OWNER_ADAPTER_HPP_
