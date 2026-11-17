#ifndef TJY_FORKLIFT_HARDWARE__OWNER_DOCKING_TRANSFER_STATUS_ADAPTER_HPP_
#define TJY_FORKLIFT_HARDWARE__OWNER_DOCKING_TRANSFER_STATUS_ADAPTER_HPP_

#include <chrono>
#include <cstdint>
#include <optional>

#include "tjy_forklift_hardware/can_owner_runtime.hpp"
#include "tjy_forklift_hardware/hardware_runtime_config.hpp"
#include "tjy_forklift_interfaces/msg/docking_transfer_status.hpp"

namespace tjy_forklift_hardware
{

enum class OwnerDockingTransferOperation
{
  kApproach,
  kInsert,
  kLiftToTransport,
  kLowerToDropoff,
  kWithdraw,
  kRetreatClear,
};

struct OwnerDockingActionIdentity
{
  std::uint64_t mission_epoch{};
  std::uint64_t action_token{};
};

struct OwnerDockingTransferBinding
{
  // Durable parent action identity. Neither field is an owner authority epoch.
  std::uint64_t mission_epoch{};
  std::uint64_t action_token{};
  // Authority identity allocated above the last owner-confirmed epoch by the
  // docking handoff boundary. It must remain distinct from the parent action
  // identity. Cross-restart global monotonicity still belongs to the future
  // durable owner-epoch allocator, not to this process-local adapter.
  std::uint64_t owner_authority_epoch{};
  std::uint64_t authority_token{};
  OwnerDockingTransferOperation operation{OwnerDockingTransferOperation::kApproach};
  std::uint64_t initial_intent_sequence{};
  // Metres in the calibrated vertical fork axis. These remain zero for base
  // maneuvers and must exactly match the two vehicle.yaml targets for lift.
  double target_height_m{};
  double target_tolerance_m{};
};

enum class OwnerDockingTransferStatusState
{
  kInactive,
  kAwaitingBinding,
  kAwaitingFreshFeedback,
  kFreshIncomplete,
  kSourceUnavailable,
  kStale,
  kFault,
};

struct OwnerDockingTransferStatusSnapshot
{
  OwnerDockingTransferStatusState state{OwnerDockingTransferStatusState::kInactive};
  std::optional<tjy_forklift_interfaces::msg::DockingTransferStatus> message;
  std::optional<std::chrono::steady_clock::time_point> observed_at;
  // The verified dual-PCAN protocol has no contact or inserted bit. Keeping
  // these knowledge flags separate prevents false boolean values from being
  // mistaken for negative physical evidence inside the owner process.
  bool fork_contact_known{false};
  bool fork_inserted_known{false};
  bool lift_moving_known{false};
  bool target_height_reached_known{false};
  bool task_preserved{true};
  // Operational holds never ask the sole writer to terminate; it must remain
  // alive to maintain the continuous parking heartbeat.
  bool process_should_exit{false};
};

// Converts only the serialized sole-owner cycle into token-bound transfer
// feedback. It neither opens CAN nor publishes ROS data, and never infers
// pallet contact/insertion from D435i geometry or commanded motion.
class OwnerDockingTransferStatusAdapter final
{
public:
  using TimePoint = std::chrono::steady_clock::time_point;

  explicit OwnerDockingTransferStatusAdapter(const HardwareRuntimeConfig & runtime);

  bool set_active(bool active, TimePoint now) noexcept;
  bool bind_action(
    const OwnerDockingTransferBinding & binding,
    const CanOwnerRuntimeCycle & cycle) noexcept;
  bool observe_owner_cycle(const CanOwnerRuntimeCycle & cycle) noexcept;
  bool release_action(OwnerDockingActionIdentity identity, TimePoint now) noexcept;
  OwnerDockingTransferStatusSnapshot tick(TimePoint now) noexcept;
  const OwnerDockingTransferStatusSnapshot & snapshot() const noexcept;

private:
  bool accept_time(TimePoint now) noexcept;
  bool valid_binding(const OwnerDockingTransferBinding & binding) const noexcept;
  bool exact_accepted_decision(
    const OwnerDockingTransferBinding & binding,
    const CanOwnerRuntimeCycle & cycle) const noexcept;
  bool source_available(
    const CanOwnerRuntimeCycle & cycle,
    OwnerDockingTransferOperation operation) const noexcept;
  bool current_decision_matches(const CanOwnerRuntimeCycle & cycle) noexcept;
  bool update_message(const CanOwnerRuntimeCycle & cycle) noexcept;
  void mark_message_unusable() noexcept;
  void invalidate_message() noexcept;
  void latch_fault() noexcept;

  const HardwareRuntimeConfig runtime_;
  const std::chrono::nanoseconds freshness_timeout_;
  OwnerDockingTransferStatusSnapshot snapshot_;
  std::optional<OwnerDockingTransferBinding> binding_;
  std::optional<OwnerDockingActionIdentity> highest_identity_;
  std::optional<TimePoint> last_event_at_;
  std::optional<TimePoint> last_feedback_at_;
  std::uint64_t feedback_floor_{};
  std::uint64_t last_feedback_revision_{};
  std::uint64_t last_intent_sequence_{};
  std::uint64_t highest_owner_authority_epoch_{};
  std::uint64_t highest_authority_token_{};
  bool active_{false};
  bool fault_latched_{false};
};

}  // namespace tjy_forklift_hardware

#endif  // TJY_FORKLIFT_HARDWARE__OWNER_DOCKING_TRANSFER_STATUS_ADAPTER_HPP_
