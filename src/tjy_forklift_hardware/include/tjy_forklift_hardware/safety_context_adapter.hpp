#ifndef TJY_FORKLIFT_HARDWARE__SAFETY_CONTEXT_ADAPTER_HPP_
#define TJY_FORKLIFT_HARDWARE__SAFETY_CONTEXT_ADAPTER_HPP_

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>

#include "tjy_forklift_hardware/command_arbiter.hpp"
#include "tjy_forklift_interfaces/msg/mission_load_state.hpp"
#include "tjy_forklift_interfaces/msg/safety_context.hpp"

namespace tjy_forklift_hardware
{

// Builds the sole dynamic safety context from inputs already admitted by the
// CAN owner's arbiter and the durable mission load-state stream. It does not
// open ROS or CAN. Accepted/idempotent results must be the exact return value
// from the same owner instance that will execute the intent.
class SafetyContextAdapter final
{
public:
  SafetyContextAdapter(
    std::string base_frame, std::chrono::nanoseconds source_timeout);

  bool observe_authority(
    ControlAuthority authority, std::uint64_t epoch, bool owner_accepted,
    MonotonicTime received_at) noexcept;
  bool observe_intent(
    const IntentEnvelope & intent, SubmitResult owner_result,
    MonotonicTime received_at) noexcept;
  bool observe_mission_load(
    const tjy_forklift_interfaces::msg::MissionLoadState & message,
    MonotonicTime received_at) noexcept;
  bool report_source_fault(
    std::uint32_t fault_bit, MonotonicTime received_at) noexcept;

  tjy_forklift_interfaces::msg::SafetyContext message(
    MonotonicTime now) noexcept;
  bool fault_latched() const noexcept;
  std::uint32_t fault_mask() const noexcept;

private:
  struct EffectiveState
  {
    std::uint8_t direction{};
    std::uint8_t load_state{};
    bool source_valid{true};
    std::uint32_t source_fault_mask{};
  };

  bool observe_time(MonotonicTime received_at) noexcept;
  static bool same_state(
    const EffectiveState & left, const EffectiveState & right) noexcept;
  void latch_fault(std::uint32_t bit) noexcept;
  void advance_revision() noexcept;

  std::string base_frame_;
  std::chrono::nanoseconds source_timeout_;
  std::optional<ControlAuthority> authority_;
  std::uint64_t authority_epoch_{};
  std::optional<IntentEnvelope> active_intent_;
  std::optional<MonotonicTime> intent_received_at_;
  std::optional<tjy_forklift_interfaces::msg::MissionLoadState> mission_load_;
  std::optional<MonotonicTime> load_received_at_;
  std::optional<MonotonicTime> last_time_;
  std::optional<EffectiveState> previous_state_;
  std::uint64_t context_revision_{};
  std::uint32_t fault_mask_{};
};

}  // namespace tjy_forklift_hardware

#endif  // TJY_FORKLIFT_HARDWARE__SAFETY_CONTEXT_ADAPTER_HPP_
