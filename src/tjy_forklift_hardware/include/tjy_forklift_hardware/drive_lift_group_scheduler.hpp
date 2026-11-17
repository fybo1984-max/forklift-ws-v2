#ifndef TJY_FORKLIFT_HARDWARE__DRIVE_LIFT_GROUP_SCHEDULER_HPP_
#define TJY_FORKLIFT_HARDWARE__DRIVE_LIFT_GROUP_SCHEDULER_HPP_

#include <array>
#include <chrono>
#include <cstdint>
#include <optional>

#include "tjy_forklift_hardware/command_arbiter.hpp"
#include "tjy_forklift_hardware/parking_scheduler.hpp"

namespace tjy_forklift_hardware
{

struct DriveLiftGroupScheduleConfig
{
  std::chrono::nanoseconds frame_gap{};
  std::chrono::nanoseconds group_period{};
  std::uint16_t minimum_traction_demand{};
  std::uint16_t maximum_traction_demand{};
  std::uint16_t lift_up_demand{};
  std::uint16_t lift_down_demand{};
};

struct DriveLiftCommandIdentity
{
  std::uint64_t authority_epoch{};
  std::uint64_t sequence{};
  DriveLiftAction action{DriveLiftAction::kStop};
  std::uint16_t demand{};

  bool operator==(const DriveLiftCommandIdentity & other) const noexcept;
};

enum class DriveLiftGroupRequestResult
{
  kAccepted,
  kIdempotent,
  kRejectedInvalid,
  kRejectedConflict,
  kRejectedCompletionPending,
  kRejectedFaultLatched,
};

struct DriveLiftGroupBinding
{
  std::uint64_t group_token{};
  DriveLiftCommandIdentity identity;

  bool operator==(const DriveLiftGroupBinding & other) const noexcept;
};

struct DriveLiftGroupRequestReceipt
{
  DriveLiftGroupRequestResult result{DriveLiftGroupRequestResult::kRejectedInvalid};
  std::optional<DriveLiftGroupBinding> binding;
};

struct ScheduledDriveLiftFrame
{
  std::uint64_t frame_token{};
  std::uint64_t group_token{};
  CanBusRole bus{CanBusRole::kDriveLift};
  DriveLiftCommandIdentity identity;
  CanFrame frame;
  std::uint8_t frame_index{};
  MonotonicTime not_before;
  MonotonicTime issued_at;
};

enum class DriveLiftGroupOutcome
{
  kSucceeded,
  kSendFailed,
  kAbortedBeforeAction,
  kAbortedAfterAction,
  kInternalFault,
};

enum class DriveLiftFrameAckResult
{
  // The supplied write result was bound to the outstanding immutable frame.
  // A transport failure is accepted here and represented by the completion.
  kAccepted,
  kRejected,
};

struct DriveLiftGroupCompletion
{
  std::uint64_t group_token{};
  DriveLiftCommandIdentity identity;
  DriveLiftGroupOutcome outcome{DriveLiftGroupOutcome::kInternalFault};
  MonotonicTime completed_at;
  std::uint8_t successful_frame_count{};
  bool action_may_have_applied{false};
};

// Serializes one verified non-zero H2 command group at a time. It cannot open
// CAN or send bytes. The sole owner must acknowledge each transport write and
// consume the immutable group completion before requesting another group.
class DriveLiftGroupScheduler final
{
public:
  DriveLiftGroupScheduler(
    DriveLiftGroupScheduleConfig config, MonotonicTime start);

  DriveLiftGroupRequestReceipt request(
    const DriveLiftCommandIdentity & identity, MonotonicTime now) noexcept;
  std::optional<ScheduledDriveLiftFrame> take_due(MonotonicTime now) noexcept;
  DriveLiftFrameAckResult acknowledge_frame(
    std::uint64_t frame_token, CanBusRole bus, const CanFrame & written_frame,
    bool success, MonotonicTime completed_at) noexcept;
  bool abort_for_hold(MonotonicTime now) noexcept;
  std::optional<DriveLiftGroupCompletion> take_completion() noexcept;

  bool active() const noexcept;
  // Avoid reserving a future H2 group that would prevent an independently due
  // H0 update from adopting the next steering command.
  bool ready_for_new_group(MonotonicTime now) const noexcept;
  bool frame_outstanding() const noexcept;
  // Prefix and zero-action frames may be abandoned for a newer identity. Once
  // the action frame is issued or acknowledged, blind replacement is unsafe.
  bool action_may_have_applied() const noexcept;
  bool fault_latched() const noexcept;

private:
  struct ActiveGroup
  {
    std::uint64_t group_token{};
    DriveLiftCommandIdentity identity;
    std::array<CanFrame, 3> frames;
    MonotonicTime due;
    std::optional<MonotonicTime> started_at;
    std::uint8_t next_frame_index{};
    std::uint8_t successful_frame_count{};
    std::uint8_t action_frame_index{};
  };

  bool accept_time(MonotonicTime now) noexcept;
  void finish(
    DriveLiftGroupOutcome outcome, MonotonicTime completed_at,
    bool action_may_have_applied) noexcept;
  void latch_internal(MonotonicTime now) noexcept;

  DriveLiftGroupScheduleConfig config_;
  MonotonicTime next_group_not_before_;
  std::optional<MonotonicTime> last_time_;
  std::optional<ActiveGroup> active_;
  std::optional<ScheduledDriveLiftFrame> outstanding_;
  std::optional<DriveLiftGroupCompletion> completion_;
  std::optional<DriveLiftCommandIdentity> last_admitted_identity_;
  std::uint64_t next_group_token_{1U};
  std::uint64_t next_frame_token_{1U};
  bool fault_latched_{false};
};

}  // namespace tjy_forklift_hardware

#endif  // TJY_FORKLIFT_HARDWARE__DRIVE_LIFT_GROUP_SCHEDULER_HPP_
