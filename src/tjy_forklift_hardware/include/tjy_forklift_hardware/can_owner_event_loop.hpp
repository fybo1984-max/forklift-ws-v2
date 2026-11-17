#ifndef TJY_FORKLIFT_HARDWARE__CAN_OWNER_EVENT_LOOP_HPP_
#define TJY_FORKLIFT_HARDWARE__CAN_OWNER_EVENT_LOOP_HPP_

#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>

#include "tjy_forklift_hardware/can_owner_send_session.hpp"
#include "tjy_forklift_hardware/hardware_runtime_config.hpp"

namespace tjy_forklift_hardware
{

// This bit is local to the owner runtime boundary. It is outside the reserved
// aggregator bits and remains asserted once shutdown parking has been asked
// for, so a later ROS safety message cannot accidentally release motion.
constexpr std::uint32_t kOwnerEventLoopShutdownHold = 1U << 27U;

struct CanOwnerEventLoopConfig
{
  // The loop period is the minimum verified inter-frame interval. It is in the
  // same steady-clock domain as every protocol scheduler.
  std::chrono::nanoseconds cycle_period{};
  std::uint32_t required_feedback_mask{};
  // 反馈首次被判定过期后仍允许被动恢复的连续时间；到期仍旧过期才持久锁存。
  std::chrono::nanoseconds feedback_recovery_timeout{};
};

CanOwnerEventLoopConfig make_can_owner_event_loop_config(
  const HardwareRuntimeConfig & runtime);

struct CanOwnerEventLoopCycle
{
  bool cycle_executed{false};
  MonotonicTime observed_at{};
  MonotonicTime next_cycle_not_before{};
  std::optional<CanOwnerSendCycleResult> session;
  bool feedback_monitoring_armed{false};
  bool shutdown_hold{false};
  // Operational and shutdown holds deliberately keep the owner alive. A later
  // maintenance-only wrapper may close isolated outputs after field approval.
  bool process_should_exit{false};
};

// Serialized runtime boundary around the non-movable send session. ROS
// callbacks and a timer may call these methods from different executor threads,
// but authority, intent, link, safety and send decisions enter one mutex domain.
// No method opens CAN and this class intentionally has no background thread.
class CanOwnerEventLoop final
{
public:
  CanOwnerEventLoop(
    CanOwnerEventLoopConfig config,
    std::unique_ptr<CanOwnerSendSession> session);
  ~CanOwnerEventLoop() = default;

  CanOwnerEventLoop(const CanOwnerEventLoop &) = delete;
  CanOwnerEventLoop & operator=(const CanOwnerEventLoop &) = delete;
  CanOwnerEventLoop(CanOwnerEventLoop &&) = delete;
  CanOwnerEventLoop & operator=(CanOwnerEventLoop &&) = delete;

  bool set_authority(ControlAuthority authority, std::uint64_t epoch);
  SubmitResult submit(const IntentEnvelope & intent);
  bool observe_link(const LinkSnapshot & snapshot);
  bool observe_links(const LinkSnapshot * snapshots, std::size_t count);
  bool report_link_monitor_fault();
  void update_external_gates(const OwnerExternalGates & gates);
  void update_fork_admission(const ForkHeightAdmission & admission);

  // A generic shutdown request is not permission to drop the CAN owner. It
  // latches a hard hold and the event loop continues producing parking frames.
  bool request_shutdown_hold();

  // Executes at most one bounded session cycle. Early calls are skipped rather
  // than issuing catch-up bursts; delayed calls schedule the next tick relative
  // to the actual steady-clock observation.
  CanOwnerEventLoopCycle run_due_cycle();

private:
  static std::optional<std::size_t> bus_index(CanBusRole bus) noexcept;
  bool observe_link_locked(const LinkSnapshot & snapshot) noexcept;
  bool links_ready() const noexcept;
  OwnerExternalGates effective_gates() const noexcept;
  std::uint32_t update_feedback_recovery(
    const HealthDecision & health, MonotonicTime now) noexcept;

  const CanOwnerEventLoopConfig config_;
  const std::unique_ptr<CanOwnerSendSession> session_;
  mutable std::mutex mutex_;
  OwnerExternalGates external_gates_;
  ForkHeightAdmission fork_admission_;
  std::array<bool, 2> link_ready_{};
  std::optional<MonotonicTime> last_observed_at_;
  std::optional<MonotonicTime> next_cycle_not_before_;
  std::array<std::optional<MonotonicTime>, 4> feedback_recovery_deadlines_{};
  std::uint32_t feedback_recovery_reported_mask_{};
  bool shutdown_hold_{false};
};

}  // namespace tjy_forklift_hardware

#endif  // TJY_FORKLIFT_HARDWARE__CAN_OWNER_EVENT_LOOP_HPP_
