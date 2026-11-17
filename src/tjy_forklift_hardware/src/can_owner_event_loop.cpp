#include "tjy_forklift_hardware/can_owner_event_loop.hpp"

#include <stdexcept>
#include <utility>

namespace tjy_forklift_hardware
{

CanOwnerEventLoopConfig make_can_owner_event_loop_config(
  const HardwareRuntimeConfig & runtime)
{
  const auto period = runtime.owner_core.parking.frame_gap;
  if (period <= std::chrono::nanoseconds::zero() ||
    runtime.steering_target.frame_gap != period ||
    runtime.drive_lift_group.frame_gap != period)
  {
    throw std::invalid_argument(
            "CAN owner loop period must match every YAML-derived frame gap");
  }
  return {
    period, runtime.owner_core.health.required_feedback_mask,
    runtime.feedback_recovery_timeout};
}

CanOwnerEventLoop::CanOwnerEventLoop(
  CanOwnerEventLoopConfig config,
  std::unique_ptr<CanOwnerSendSession> session)
: config_(config), session_(std::move(session))
{
  if (config_.cycle_period <= std::chrono::nanoseconds::zero()) {
    throw std::invalid_argument("CAN owner event-loop period must be positive");
  }
  if ((config_.required_feedback_mask & ~0x0FU) != 0U) {
    throw std::invalid_argument("CAN owner event-loop feedback mask is invalid");
  }
  if (config_.required_feedback_mask == 0U ||
    config_.feedback_recovery_timeout <= std::chrono::nanoseconds::zero())
  {
    throw std::invalid_argument(
            "CAN owner event-loop feedback recovery contract is invalid");
  }
  if (!session_) {
    throw std::invalid_argument("CAN owner event loop requires a send session");
  }
}

std::uint32_t CanOwnerEventLoop::update_feedback_recovery(
  const HealthDecision & health, MonotonicTime now) noexcept
{
  std::uint32_t expired_mask = 0U;
  for (std::size_t index = 0U; index < feedback_recovery_deadlines_.size(); ++index) {
    const auto bit = std::uint32_t{1U} << index;
    if ((config_.required_feedback_mask & bit) == 0U ||
      (health.persistent_stale_feedback_mask & bit) != 0U)
    {
      feedback_recovery_deadlines_[index].reset();
      feedback_recovery_reported_mask_ |=
        health.persistent_stale_feedback_mask & bit;
      continue;
    }
    if ((health.transient_stale_feedback_mask & bit) == 0U) {
      feedback_recovery_deadlines_[index].reset();
      feedback_recovery_reported_mask_ &= ~bit;
      continue;
    }

    if ((feedback_recovery_reported_mask_ & bit) != 0U) {
      continue;
    }

    auto & deadline = feedback_recovery_deadlines_[index];
    if (!deadline.has_value()) {
      if (now > MonotonicTime::max() - config_.feedback_recovery_timeout) {
        static_cast<void>(session_->report_protocol_fault());
        feedback_recovery_reported_mask_ |= bit;
        continue;
      }
      deadline = now + config_.feedback_recovery_timeout;
      continue;
    }
    if (now >= *deadline) {
      expired_mask |= bit;
    }
  }

  if (expired_mask != 0U) {
    // run_once已经先完成本周期的有界接收，因此恰在截止点到达的新鲜反馈
    // 会取消计时，不会被错误升级。仍过期才算一次明确失败的恢复尝试。
    if (!session_->report_feedback_recovery_failed(expired_mask)) {
      static_cast<void>(session_->report_protocol_fault());
    }
    feedback_recovery_reported_mask_ |= expired_mask;
    for (std::size_t index = 0U; index < feedback_recovery_deadlines_.size(); ++index) {
      if ((expired_mask & (std::uint32_t{1U} << index)) != 0U) {
        feedback_recovery_deadlines_[index].reset();
      }
    }
  }
  return expired_mask;
}

std::optional<std::size_t> CanOwnerEventLoop::bus_index(CanBusRole bus) noexcept
{
  switch (bus) {
    case CanBusRole::kDriveLift:
      return 0U;
    case CanBusRole::kSteering:
      return 1U;
    default:
      return std::nullopt;
  }
}

bool CanOwnerEventLoop::links_ready() const noexcept
{
  return link_ready_[0] && link_ready_[1];
}

OwnerExternalGates CanOwnerEventLoop::effective_gates() const noexcept
{
  auto result = external_gates_;
  if (shutdown_hold_) {
    result.safety_permit_fresh = false;
    result.hard_hold_mask |= kOwnerEventLoopShutdownHold;
  }
  return result;
}

bool CanOwnerEventLoop::set_authority(
  ControlAuthority authority, std::uint64_t epoch)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  return session_->set_authority(authority, epoch);
}

SubmitResult CanOwnerEventLoop::submit(const IntentEnvelope & intent)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  return session_->submit(intent);
}

bool CanOwnerEventLoop::observe_link(const LinkSnapshot & snapshot)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  return observe_link_locked(snapshot);
}

bool CanOwnerEventLoop::observe_link_locked(const LinkSnapshot & snapshot) noexcept
{
  const auto index = bus_index(snapshot.bus);
  if (!index.has_value()) {
    static_cast<void>(session_->report_protocol_fault());
    return false;
  }
  const bool accepted = session_->observe_link(snapshot);
  if (accepted) {
    link_ready_[*index] = snapshot.state == CanLinkState::kErrorActive ||
      snapshot.state == CanLinkState::kErrorWarning ||
      snapshot.state == CanLinkState::kErrorPassive;
  }
  return accepted;
}

bool CanOwnerEventLoop::observe_links(
  const LinkSnapshot * snapshots, std::size_t count)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (snapshots == nullptr || count == 0U) {
    link_ready_.fill(false);
    static_cast<void>(session_->report_protocol_fault());
    return false;
  }
  bool accepted = true;
  for (std::size_t index = 0U; index < count; ++index) {
    accepted = observe_link_locked(snapshots[index]) && accepted;
  }
  return accepted;
}

bool CanOwnerEventLoop::report_link_monitor_fault()
{
  const std::lock_guard<std::mutex> lock(mutex_);
  link_ready_.fill(false);
  return session_->report_protocol_fault();
}

void CanOwnerEventLoop::update_external_gates(const OwnerExternalGates & gates)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  external_gates_ = gates;
}

void CanOwnerEventLoop::update_fork_admission(
  const ForkHeightAdmission & admission)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  fork_admission_ = admission;
}

bool CanOwnerEventLoop::request_shutdown_hold()
{
  const std::lock_guard<std::mutex> lock(mutex_);
  const bool changed = !shutdown_hold_;
  shutdown_hold_ = true;
  return changed;
}

CanOwnerEventLoopCycle CanOwnerEventLoop::run_due_cycle()
{
  const std::lock_guard<std::mutex> lock(mutex_);
  CanOwnerEventLoopCycle result;
  const auto now = session_->current_time();
  result.observed_at = now;
  result.shutdown_hold = shutdown_hold_;

  if (last_observed_at_.has_value() && now < *last_observed_at_) {
    // A regressed steady clock invalidates every freshness and scheduler lease.
    // Latch the session hold, then continue cycling parking instead of exiting.
    static_cast<void>(session_->report_protocol_fault());
    feedback_recovery_deadlines_.fill(std::nullopt);
    feedback_recovery_reported_mask_ = 0U;
    next_cycle_not_before_ = now;
  }
  last_observed_at_ = now;

  if (next_cycle_not_before_.has_value() && now < *next_cycle_not_before_) {
    result.next_cycle_not_before = *next_cycle_not_before_;
    result.feedback_monitoring_armed = session_->feedback_monitoring_armed();
    return result;
  }

  result.cycle_executed = true;
  if (now > MonotonicTime::max() - config_.cycle_period) {
    // There is no representable future deadline. Keep the process alive but
    // permanently fail closed instead of overflowing into an immediate burst.
    static_cast<void>(session_->report_protocol_fault());
    next_cycle_not_before_ = MonotonicTime::max();
  } else {
    next_cycle_not_before_ = now + config_.cycle_period;
  }
  result.next_cycle_not_before = *next_cycle_not_before_;

  if (links_ready() && !session_->feedback_monitoring_armed()) {
    static_cast<void>(session_->arm_feedback_monitoring());
  }

  result.session = session_->run_once(effective_gates(), fork_admission_);
  static_cast<void>(update_feedback_recovery(result.session->owner.health, now));

  // The bounded receive phase may have delivered the final required feedback
  // sample. Arm only after both Linux link monitors were already healthy; the
  // just-finished cycle remained in startup hold and could emit parking only.
  if (links_ready() && !session_->feedback_monitoring_armed()) {
    static_cast<void>(session_->arm_feedback_monitoring());
  }
  result.feedback_monitoring_armed = session_->feedback_monitoring_armed();
  result.process_should_exit = false;
  return result;
}

}  // namespace tjy_forklift_hardware
