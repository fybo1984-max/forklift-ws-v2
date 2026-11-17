#ifndef TJY_FORKLIFT_HARDWARE__STEERING_TARGET_SCHEDULER_HPP_
#define TJY_FORKLIFT_HARDWARE__STEERING_TARGET_SCHEDULER_HPP_

#include <array>
#include <chrono>
#include <cstdint>
#include <optional>

#include "tjy_forklift_hardware/command_arbiter.hpp"
#include "tjy_forklift_hardware/parking_scheduler.hpp"

namespace tjy_forklift_hardware
{

struct SteeringTargetScheduleConfig
{
  std::chrono::nanoseconds frame_gap{};
  std::chrono::nanoseconds group_period{};
  std::int32_t target_min_raw{};
  std::int32_t target_max_raw{};
};

struct SteeringTargetIdentity
{
  std::uint64_t authority_epoch{};
  std::uint64_t sequence{};
  std::int32_t target_raw{};

  bool operator==(const SteeringTargetIdentity & other) const noexcept;
};

enum class SteeringTargetRequestResult
{
  kAccepted,
  kIdempotent,
  kRejectedInvalid,
  kRejectedConflict,
  kRejectedCompletionPending,
  kRejectedFaultLatched,
};

struct SteeringTargetBinding
{
  std::uint64_t group_token{};
  SteeringTargetIdentity identity;

  bool operator==(const SteeringTargetBinding & other) const noexcept;
};

struct SteeringTargetRequestReceipt
{
  SteeringTargetRequestResult result{SteeringTargetRequestResult::kRejectedInvalid};
  std::optional<SteeringTargetBinding> binding;
};

struct ScheduledSteeringTargetFrame
{
  std::uint64_t frame_token{};
  std::uint64_t group_token{};
  CanBusRole bus{CanBusRole::kSteering};
  SteeringTargetIdentity identity;
  CanFrame frame;
  std::uint8_t frame_index{};
  MonotonicTime not_before;
  MonotonicTime issued_at;
};

enum class SteeringTargetOutcome
{
  kSucceeded,
  kSendFailed,
  kAbortedBeforeTarget,
  kAbortedAfterTarget,
  kInternalFault,
};

enum class SteeringTargetFrameAckResult
{
  kAccepted,
  kRejected,
};

struct SteeringTargetCompletion
{
  std::uint64_t group_token{};
  SteeringTargetIdentity identity;
  SteeringTargetOutcome outcome{SteeringTargetOutcome::kInternalFault};
  MonotonicTime completed_at;
  std::uint8_t successful_frame_count{};
  bool target_may_have_applied{false};
};

// Serializes the verified H0 target -> heartbeat pair. It owns no socket and
// cannot select authority; the sole owner binds every group to one admitted
// epoch/sequence and acknowledges the exact physical write result.
class SteeringTargetScheduler final
{
public:
  SteeringTargetScheduler(
    SteeringTargetScheduleConfig config, MonotonicTime start);

  SteeringTargetRequestReceipt request(
    const SteeringTargetIdentity & identity, MonotonicTime now) noexcept;
  std::optional<ScheduledSteeringTargetFrame> take_due(
    MonotonicTime now) noexcept;
  SteeringTargetFrameAckResult acknowledge_frame(
    std::uint64_t frame_token, CanBusRole bus, const CanFrame & written_frame,
    bool success, MonotonicTime completed_at) noexcept;
  // 连续控制流可在首帧写入前换用更新目标；这不是安全停车，必须保留
  // 原有60 ms节拍，避免10 Hz Nav2刷新把H0心跳拖成100 ms。
  bool abort_reserved_before_issue(MonotonicTime now) noexcept;
  bool abort_for_hold(MonotonicTime now) noexcept;
  std::optional<SteeringTargetCompletion> take_completion() noexcept;

  bool active() const noexcept;
  // The H2 heartbeat may repeat an already prepared steering command while
  // H0 waits for its own period. Query before reserving a future H0 group.
  bool ready_for_new_group(MonotonicTime now) const noexcept;
  bool frame_outstanding() const noexcept;
  // True once the target frame was issued or acknowledged. A newer command
  // cannot replace that group in place. A safety hold may abort it because H0
  // steering alone cannot translate the vehicle; recovery starts a new exact
  // pair while H2 remains PARK. Send uncertainty still faults permanently.
  bool target_may_have_applied() const noexcept;
  bool fault_latched() const noexcept;

private:
  struct ActiveGroup
  {
    std::uint64_t group_token{};
    SteeringTargetIdentity identity;
    std::array<CanFrame, 2> frames;
    MonotonicTime due;
    std::optional<MonotonicTime> started_at;
    std::uint8_t next_frame_index{};
    std::uint8_t successful_frame_count{};
  };

  bool accept_time(MonotonicTime now) noexcept;
  void finish(
    SteeringTargetOutcome outcome, MonotonicTime completed_at,
    bool target_may_have_applied) noexcept;
  void latch_internal(MonotonicTime now) noexcept;

  SteeringTargetScheduleConfig config_;
  MonotonicTime next_group_not_before_;
  std::optional<MonotonicTime> last_time_;
  std::optional<ActiveGroup> active_;
  std::optional<ScheduledSteeringTargetFrame> outstanding_;
  std::optional<SteeringTargetCompletion> completion_;
  std::optional<SteeringTargetIdentity> last_admitted_identity_;
  std::uint64_t next_group_token_{1U};
  std::uint64_t next_frame_token_{1U};
  bool fault_latched_{false};
};

}  // namespace tjy_forklift_hardware

#endif  // TJY_FORKLIFT_HARDWARE__STEERING_TARGET_SCHEDULER_HPP_
