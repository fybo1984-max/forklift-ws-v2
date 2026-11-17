#include "tjy_forklift_hardware/steering_target_scheduler.hpp"

#include <algorithm>
#include <limits>
#include <stdexcept>

namespace tjy_forklift_hardware
{
namespace
{

bool checked_add(
  MonotonicTime base, std::chrono::nanoseconds delta,
  MonotonicTime * result) noexcept
{
  if (result == nullptr || delta <= std::chrono::nanoseconds::zero()) {
    return false;
  }
  const auto clock_delta = std::chrono::duration_cast<MonotonicTime::duration>(delta);
  if (clock_delta <= MonotonicTime::duration::zero() ||
    base.time_since_epoch() > MonotonicTime::max().time_since_epoch() - clock_delta)
  {
    return false;
  }
  *result = base + clock_delta;
  return true;
}

}  // namespace

bool SteeringTargetIdentity::operator==(
  const SteeringTargetIdentity & other) const noexcept
{
  return authority_epoch == other.authority_epoch && sequence == other.sequence &&
         target_raw == other.target_raw;
}

bool SteeringTargetBinding::operator==(
  const SteeringTargetBinding & other) const noexcept
{
  return group_token == other.group_token && identity == other.identity;
}

SteeringTargetScheduler::SteeringTargetScheduler(
  SteeringTargetScheduleConfig config, MonotonicTime start)
: config_(config), next_group_not_before_(start), last_time_(start)
{
  const auto gap_count = config_.frame_gap.count();
  const auto period_count = config_.group_period.count();
  if (gap_count <= 0 || period_count <= 0 || gap_count > period_count - 1 ||
    config_.target_min_raw >= config_.target_max_raw)
  {
    throw std::invalid_argument("steering-target schedule or raw envelope is unsafe");
  }
}

bool SteeringTargetScheduler::accept_time(MonotonicTime now) noexcept
{
  if (last_time_.has_value() && now < *last_time_) {
    latch_internal(*last_time_);
    return false;
  }
  last_time_ = now;
  return true;
}

SteeringTargetRequestReceipt SteeringTargetScheduler::request(
  const SteeringTargetIdentity & identity, MonotonicTime now) noexcept
{
  if (!accept_time(now) || fault_latched_) {
    return {SteeringTargetRequestResult::kRejectedFaultLatched, std::nullopt};
  }
  const bool valid = identity.authority_epoch != 0U && identity.sequence != 0U &&
    identity.target_raw >= config_.target_min_raw &&
    identity.target_raw <= config_.target_max_raw;
  if (!valid) {
    if (active_.has_value()) {
      latch_internal(now);
      return {SteeringTargetRequestResult::kRejectedConflict, std::nullopt};
    }
    return {SteeringTargetRequestResult::kRejectedInvalid, std::nullopt};
  }
  if (active_.has_value()) {
    if (active_->identity == identity) {
      return {
        SteeringTargetRequestResult::kIdempotent,
        SteeringTargetBinding{active_->group_token, active_->identity}};
    }
    latch_internal(now);
    return {SteeringTargetRequestResult::kRejectedConflict, std::nullopt};
  }
  if (completion_.has_value()) {
    return {SteeringTargetRequestResult::kRejectedCompletionPending, std::nullopt};
  }
  if (last_admitted_identity_.has_value()) {
    const auto & previous = *last_admitted_identity_;
    const bool epoch_regression = identity.authority_epoch < previous.authority_epoch;
    const bool sequence_regression = identity.authority_epoch == previous.authority_epoch &&
      identity.sequence < previous.sequence;
    const bool changed_replay = identity.authority_epoch == previous.authority_epoch &&
      identity.sequence == previous.sequence && !(identity == previous);
    if (epoch_regression || sequence_regression || changed_replay) {
      latch_internal(now);
      return {SteeringTargetRequestResult::kRejectedConflict, std::nullopt};
    }
  }
  if (next_group_token_ == std::numeric_limits<std::uint64_t>::max()) {
    fault_latched_ = true;
    return {SteeringTargetRequestResult::kRejectedFaultLatched, std::nullopt};
  }

  try {
    active_ = ActiveGroup{
      next_group_token_++, identity,
      {build_steering_target(identity.target_raw), make_frame(kControlPrefixId, {})},
      std::max(now, next_group_not_before_), std::nullopt, 0U, 0U};
    last_admitted_identity_ = identity;
  } catch (...) {
    fault_latched_ = true;
    return {SteeringTargetRequestResult::kRejectedFaultLatched, std::nullopt};
  }
  return {
    SteeringTargetRequestResult::kAccepted,
    SteeringTargetBinding{active_->group_token, active_->identity}};
}

std::optional<ScheduledSteeringTargetFrame> SteeringTargetScheduler::take_due(
  MonotonicTime now) noexcept
{
  if (!accept_time(now) || fault_latched_ || !active_.has_value() ||
    outstanding_.has_value() || now < active_->due)
  {
    return std::nullopt;
  }
  if (next_frame_token_ == std::numeric_limits<std::uint64_t>::max() ||
    active_->next_frame_index >= active_->frames.size())
  {
    latch_internal(now);
    return std::nullopt;
  }

  outstanding_ = ScheduledSteeringTargetFrame{
    next_frame_token_++, active_->group_token, CanBusRole::kSteering,
    active_->identity, active_->frames[active_->next_frame_index],
    active_->next_frame_index, active_->due, now};
  return outstanding_;
}

SteeringTargetFrameAckResult SteeringTargetScheduler::acknowledge_frame(
  std::uint64_t frame_token, CanBusRole bus, const CanFrame & written_frame,
  bool success, MonotonicTime completed_at) noexcept
{
  if (!accept_time(completed_at)) {
    return SteeringTargetFrameAckResult::kRejected;
  }
  if (!active_.has_value() || !outstanding_.has_value() ||
    outstanding_->frame_token != frame_token ||
    outstanding_->group_token != active_->group_token ||
    bus != CanBusRole::kSteering || outstanding_->bus != CanBusRole::kSteering ||
    !(written_frame == outstanding_->frame) ||
    !(outstanding_->identity == active_->identity) ||
    completed_at < outstanding_->issued_at || completed_at < outstanding_->not_before ||
    outstanding_->frame_index != active_->next_frame_index)
  {
    latch_internal(completed_at);
    return SteeringTargetFrameAckResult::kRejected;
  }

  const bool target_may_have_applied = true;
  if (!success) {
    fault_latched_ = true;
    finish(SteeringTargetOutcome::kSendFailed, completed_at, target_may_have_applied);
    return SteeringTargetFrameAckResult::kAccepted;
  }

  if (active_->next_frame_index == 0U) {
    active_->started_at = completed_at;
  }
  ++active_->next_frame_index;
  ++active_->successful_frame_count;
  outstanding_.reset();
  if (active_->next_frame_index < active_->frames.size()) {
    if (!checked_add(completed_at, config_.frame_gap, &active_->due)) {
      latch_internal(completed_at);
      return SteeringTargetFrameAckResult::kRejected;
    }
    return SteeringTargetFrameAckResult::kAccepted;
  }

  MonotonicTime nominal_next;
  MonotonicTime completed_plus_period;
  MonotonicTime completed_plus_gap;
  if (!active_->started_at.has_value() ||
    !checked_add(*active_->started_at, config_.group_period, &nominal_next) ||
    !checked_add(completed_at, config_.group_period, &completed_plus_period) ||
    !checked_add(completed_at, config_.frame_gap, &completed_plus_gap))
  {
    latch_internal(completed_at);
    return SteeringTargetFrameAckResult::kRejected;
  }
  next_group_not_before_ = completed_at >= nominal_next ?
    completed_plus_period : std::max(nominal_next, completed_plus_gap);
  finish(SteeringTargetOutcome::kSucceeded, completed_at, true);
  return SteeringTargetFrameAckResult::kAccepted;
}

bool SteeringTargetScheduler::abort_for_hold(MonotonicTime now) noexcept
{
  if (!accept_time(now)) {
    return false;
  }
  if (!active_.has_value()) {
    return !fault_latched_;
  }
  const bool issued_target = outstanding_.has_value();
  const bool acknowledged_target = active_->successful_frame_count > 0U;
  const bool target_may_have_applied = issued_target || acknowledged_target;
  if (!checked_add(now, config_.group_period, &next_group_not_before_)) {
    latch_internal(now);
    return false;
  }
  finish(
    target_may_have_applied ? SteeringTargetOutcome::kAbortedAfterTarget :
    SteeringTargetOutcome::kAbortedBeforeTarget,
    now, target_may_have_applied);
  // 门禁撤销时H2仍保持PARK，H0只改变舵轮目标，不产生车辆平移。因此中止
  // 已发出的转向目标是可恢复保持，不等同于发送失败或协议身份矛盾。
  return true;
}

bool SteeringTargetScheduler::abort_reserved_before_issue(
  MonotonicTime now) noexcept
{
  if (!accept_time(now) || fault_latched_ || !active_.has_value() ||
    outstanding_.has_value() || active_->successful_frame_count != 0U ||
    active_->next_frame_index != 0U)
  {
    return false;
  }
  // 预约尚未向物理总线发出任何字节。这里只结束旧身份，不移动
  // next_group_not_before_；随后请求的新身份沿用原60 ms截止时间。
  finish(SteeringTargetOutcome::kAbortedBeforeTarget, now, false);
  return !fault_latched_;
}

std::optional<SteeringTargetCompletion>
SteeringTargetScheduler::take_completion() noexcept
{
  auto result = completion_;
  completion_.reset();
  return result;
}

bool SteeringTargetScheduler::active() const noexcept
{
  return active_.has_value();
}

bool SteeringTargetScheduler::ready_for_new_group(MonotonicTime now) const noexcept
{
  return !fault_latched_ && !active_.has_value() && !completion_.has_value() &&
         now >= next_group_not_before_;
}

bool SteeringTargetScheduler::frame_outstanding() const noexcept
{
  return outstanding_.has_value();
}

bool SteeringTargetScheduler::target_may_have_applied() const noexcept
{
  return active_.has_value() &&
         (active_->successful_frame_count > 0U || outstanding_.has_value());
}

bool SteeringTargetScheduler::fault_latched() const noexcept
{
  return fault_latched_;
}

void SteeringTargetScheduler::finish(
  SteeringTargetOutcome outcome, MonotonicTime completed_at,
  bool target_may_have_applied) noexcept
{
  if (!active_.has_value() || completion_.has_value()) {
    fault_latched_ = true;
    return;
  }
  completion_ = SteeringTargetCompletion{
    active_->group_token, active_->identity, outcome, completed_at,
    active_->successful_frame_count, target_may_have_applied};
  outstanding_.reset();
  active_.reset();
}

void SteeringTargetScheduler::latch_internal(MonotonicTime now) noexcept
{
  fault_latched_ = true;
  if (active_.has_value() && !completion_.has_value()) {
    const bool target_may_have_applied =
      active_->successful_frame_count > 0U || outstanding_.has_value();
    finish(
      SteeringTargetOutcome::kInternalFault, now,
      target_may_have_applied);
  }
}

}  // namespace tjy_forklift_hardware
