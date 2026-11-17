#ifndef TJY_FORKLIFT_HARDWARE__SET_FORK_HEIGHT_SERVER_CORE_HPP_
#define TJY_FORKLIFT_HARDWARE__SET_FORK_HEIGHT_SERVER_CORE_HPP_

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>
#include <utility>

#include "tjy_forklift_hardware/hardware_runtime_config.hpp"
#include "tjy_forklift_hardware/owner_docking_transfer_status_adapter.hpp"
#include "tjy_forklift_interfaces/action/set_fork_height.hpp"
#include "tjy_forklift_interfaces/msg/hardware_feedback.hpp"

namespace tjy_forklift_hardware
{

enum class SetForkHeightServerState
{
  kInactive,
  kIdle,
  kAwaitingAuthorityBinding,
  kAwaitingAuthorityAck,
  kAwaitingOwnerCycle,
  kExecuting,
  kOperationalHold,
  kCancelledHold,
  kSucceeded,
  kFaultHold,
};

struct SetForkHeightOwnerAuthorityBinding
{
  OwnerDockingActionIdentity parent;
  std::uint64_t owner_authority_epoch{};
  std::uint64_t authority_token{};
};

struct SetForkHeightIntentHeartbeat
{
  // Intent and binding are created atomically from one goal and sequence. A
  // wrapper must never reconstruct the action identity from the payload.
  IntentEnvelope intent;
  OwnerDockingTransferBinding binding;
  std::chrono::steady_clock::time_point issued_at{};
  std::chrono::steady_clock::time_point lease_expires_at{};
  bool park{true};
};

struct SetForkHeightServerSnapshot
{
  SetForkHeightServerState state{SetForkHeightServerState::kInactive};
  std::optional<tjy_forklift_interfaces::action::SetForkHeight::Goal> active_goal;
  std::optional<std::pair<ControlAuthority, std::uint64_t>> required_authority;
  std::optional<tjy_forklift_interfaces::action::SetForkHeight::Feedback> feedback;
  std::optional<tjy_forklift_interfaces::action::SetForkHeight::Result> result;
  bool park_required{true};
  bool task_preserved{false};
  bool process_should_exit{false};
  std::string detail;
};

// Pure SetForkHeight action policy for same-process injection beside the sole
// owner. It creates no ROS endpoint and performs no IO. The caller applies the
// required authority through the existing coordinator, submits typed intent,
// and returns the resulting owner cycle to this core.
class SetForkHeightActionServerCore final
{
public:
  using TimePoint = std::chrono::steady_clock::time_point;

  explicit SetForkHeightActionServerCore(const HardwareRuntimeConfig & runtime);

  bool set_lifecycle_active(bool active, TimePoint now) noexcept;
  bool can_accept_goal(
    const tjy_forklift_interfaces::action::SetForkHeight::Goal & goal) const noexcept;
  bool accept_goal(
    const tjy_forklift_interfaces::action::SetForkHeight::Goal & goal,
    TimePoint now) noexcept;
  // The parent mission/action identity remains the action identity. The
  // docking handoff injects the distinct owner epoch/token exactly once before
  // this core accepts any authority acknowledgement or intent.
  bool bind_owner_authority(
    SetForkHeightOwnerAuthorityBinding binding, TimePoint now) noexcept;
  bool observe_hardware_feedback(
    const tjy_forklift_interfaces::msg::HardwareFeedback & feedback,
    TimePoint received_at) noexcept;
  bool observe_owner_cycle(const CanOwnerRuntimeCycle & cycle) noexcept;
  bool cancel_goal(OwnerDockingActionIdentity identity, TimePoint now) noexcept;
  bool release_goal(OwnerDockingActionIdentity identity, TimePoint now) noexcept;
  SetForkHeightServerSnapshot tick(TimePoint now) noexcept;

  // One-shot output. Taking it models delivery to the existing owner boundary;
  // a later heartbeat is not issued until this sequence is observed or expires.
  std::optional<SetForkHeightIntentHeartbeat> take_intent_heartbeat() noexcept;
  SetForkHeightServerSnapshot snapshot() const;

private:
  using Action = tjy_forklift_interfaces::action::SetForkHeight;

  bool accept_time(TimePoint now) noexcept;
  bool valid_goal(const Action::Goal & goal) const noexcept;
  OwnerDockingTransferOperation operation_for_goal(const Action::Goal & goal) const noexcept;
  bool hardware_feedback_valid(
    const tjy_forklift_interfaces::msg::HardwareFeedback & feedback) const noexcept;
  bool cycle_matches(
    const CanOwnerRuntimeCycle & cycle,
    const SetForkHeightIntentHeartbeat & heartbeat) const noexcept;
  bool hardware_fresh(TimePoint now) const noexcept;
  bool identity_is_new(std::uint64_t epoch, std::uint64_t token) const noexcept;
  bool identity_matches(OwnerDockingActionIdentity identity) const noexcept;
  bool advance_sequence(std::uint64_t epoch) noexcept;
  void queue_motion_heartbeat(TimePoint now) noexcept;
  void queue_park_heartbeat(TimePoint now) noexcept;
  void enter_operational_hold(const char * detail, TimePoint now) noexcept;
  void enter_fault_hold(const char * detail, TimePoint now) noexcept;
  void update_action_feedback(const CanOwnerRuntimeCycle & cycle) noexcept;

  const HardwareRuntimeConfig runtime_;
  const std::chrono::nanoseconds intent_lease_;
  const std::chrono::nanoseconds heartbeat_period_;
  const std::chrono::nanoseconds feedback_lease_;
  OwnerDockingTransferStatusAdapter transfer_status_;
  SetForkHeightServerState state_{SetForkHeightServerState::kInactive};
  std::string detail_{"lifecycle inactive"};
  std::optional<Action::Goal> active_goal_;
  std::optional<SetForkHeightOwnerAuthorityBinding> owner_authority_binding_;
  std::optional<tjy_forklift_interfaces::msg::HardwareFeedback> hardware_feedback_;
  std::optional<TimePoint> hardware_feedback_at_;
  std::optional<TimePoint> last_event_at_;
  std::optional<TimePoint> next_heartbeat_at_;
  std::optional<SetForkHeightIntentHeartbeat> outgoing_heartbeat_;
  std::optional<SetForkHeightIntentHeartbeat> pending_heartbeat_;
  std::optional<Action::Feedback> action_feedback_;
  std::optional<Action::Result> action_result_;
  std::uint64_t highest_epoch_{};
  std::uint64_t highest_token_{};
  std::uint64_t highest_owner_authority_epoch_{};
  std::uint64_t highest_authority_token_{};
  std::uint64_t sequence_epoch_{};
  std::uint64_t sequence_{};
  std::uint64_t last_hardware_feedback_revision_{};
  std::uint64_t last_hardware_health_revision_{};
  bool lifecycle_active_{false};
  bool exact_authority_ack_{false};
  bool transfer_bound_{false};
  bool resume_blocked_{false};
  bool park_required_{true};
};

const char * set_fork_height_server_state_name(
  SetForkHeightServerState state) noexcept;

}  // namespace tjy_forklift_hardware

#endif  // TJY_FORKLIFT_HARDWARE__SET_FORK_HEIGHT_SERVER_CORE_HPP_
