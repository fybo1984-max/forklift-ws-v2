#include "tjy_forklift_hardware/drive_lift_group_scheduler.hpp"

#include <algorithm>
#include <limits>
#include <stdexcept>

namespace tjy_forklift_hardware
{
namespace
{

bool valid_nonzero_identity(
  const DriveLiftCommandIdentity & identity,
  const DriveLiftGroupScheduleConfig & config) noexcept
{
  if (identity.authority_epoch == 0U || identity.sequence == 0U || identity.demand == 0U) {
    return false;
  }
  switch (identity.action) {
    case DriveLiftAction::kForward:
    case DriveLiftAction::kReverse:
      return identity.demand >= config.minimum_traction_demand &&
             identity.demand <= config.maximum_traction_demand;
    case DriveLiftAction::kLiftUp:
      return identity.demand == config.lift_up_demand;
    case DriveLiftAction::kLiftDown:
      return identity.demand == config.lift_down_demand;
    case DriveLiftAction::kStop:
    default:
      return false;
  }
}

std::uint8_t action_frame_index(DriveLiftAction action) noexcept
{
  return action == DriveLiftAction::kLiftUp ? 1U : 2U;
}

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

bool DriveLiftCommandIdentity::operator==(
  const DriveLiftCommandIdentity & other) const noexcept
{
  return authority_epoch == other.authority_epoch && sequence == other.sequence &&
         action == other.action && demand == other.demand;
}

bool DriveLiftGroupBinding::operator==(
  const DriveLiftGroupBinding & other) const noexcept
{
  return group_token == other.group_token && identity == other.identity;
}

DriveLiftGroupScheduler::DriveLiftGroupScheduler(
  DriveLiftGroupScheduleConfig config, MonotonicTime start)
: config_(config), next_group_not_before_(start), last_time_(start)
{
  const auto gap_count = config_.frame_gap.count();
  const auto period_count = config_.group_period.count();
  if (gap_count <= 0 || period_count <= 0 || gap_count > (period_count - 1) / 2 ||
    config_.minimum_traction_demand == 0U ||
    config_.minimum_traction_demand > config_.maximum_traction_demand ||
    config_.lift_up_demand == 0U || config_.lift_up_demand > 0xFFU ||
    config_.lift_down_demand == 0U || config_.lift_down_demand > 0xFFU)
  {
    throw std::invalid_argument(
            "drive/lift schedule or demand envelope is unsafe");
  }
}

bool DriveLiftGroupScheduler::accept_time(MonotonicTime now) noexcept
{
  if (last_time_.has_value() && now < *last_time_) {
    latch_internal(last_time_.value());
    return false;
  }
  last_time_ = now;
  return true;
}

DriveLiftGroupRequestReceipt DriveLiftGroupScheduler::request(
  const DriveLiftCommandIdentity & identity, MonotonicTime now) noexcept
{
  if (!accept_time(now)) {
    return {DriveLiftGroupRequestResult::kRejectedFaultLatched, std::nullopt};
  }
  if (fault_latched_) {
    return {DriveLiftGroupRequestResult::kRejectedFaultLatched, std::nullopt};
  }
  if (!valid_nonzero_identity(identity, config_)) {
    if (active_.has_value()) {
      latch_internal(now);
      return {DriveLiftGroupRequestResult::kRejectedConflict, std::nullopt};
    }
    return {DriveLiftGroupRequestResult::kRejectedInvalid, std::nullopt};
  }
  if (active_.has_value()) {
    if (active_->identity == identity) {
      return {
        DriveLiftGroupRequestResult::kIdempotent,
        DriveLiftGroupBinding{active_->group_token, active_->identity}};
    }
    latch_internal(now);
    return {DriveLiftGroupRequestResult::kRejectedConflict, std::nullopt};
  }
  if (completion_.has_value()) {
    return {DriveLiftGroupRequestResult::kRejectedCompletionPending, std::nullopt};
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
      return {DriveLiftGroupRequestResult::kRejectedConflict, std::nullopt};
    }
  }
  if (next_group_token_ == std::numeric_limits<std::uint64_t>::max()) {
    fault_latched_ = true;
    return {DriveLiftGroupRequestResult::kRejectedFaultLatched, std::nullopt};
  }

  try {
    active_ = ActiveGroup{
      next_group_token_++, identity,
      build_drive_lift_group(identity.action, identity.demand),
      std::max(now, next_group_not_before_), std::nullopt, 0U, 0U,
      action_frame_index(identity.action)};
    last_admitted_identity_ = identity;
  } catch (...) {
    fault_latched_ = true;
    return {DriveLiftGroupRequestResult::kRejectedFaultLatched, std::nullopt};
  }
  return {
    DriveLiftGroupRequestResult::kAccepted,
    DriveLiftGroupBinding{active_->group_token, active_->identity}};
}

std::optional<ScheduledDriveLiftFrame> DriveLiftGroupScheduler::take_due(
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

  outstanding_ = ScheduledDriveLiftFrame{
    next_frame_token_++, active_->group_token, CanBusRole::kDriveLift, active_->identity,
    active_->frames[active_->next_frame_index], active_->next_frame_index,
    active_->due, now};
  return outstanding_;
}

DriveLiftFrameAckResult DriveLiftGroupScheduler::acknowledge_frame(
  std::uint64_t frame_token, CanBusRole bus, const CanFrame & written_frame,
  bool success, MonotonicTime completed_at) noexcept
{
  if (!accept_time(completed_at)) {
    return DriveLiftFrameAckResult::kRejected;
  }
  if (!active_.has_value() || !outstanding_.has_value() ||
    outstanding_->frame_token != frame_token ||
    outstanding_->group_token != active_->group_token ||
    bus != CanBusRole::kDriveLift || outstanding_->bus != CanBusRole::kDriveLift ||
    !(written_frame == outstanding_->frame) ||
    !(outstanding_->identity == active_->identity) ||
    completed_at < outstanding_->issued_at || completed_at < outstanding_->not_before ||
    outstanding_->frame_index != active_->next_frame_index)
  {
    latch_internal(completed_at);
    return DriveLiftFrameAckResult::kRejected;
  }

  const bool action_may_have_applied =
    outstanding_->frame_index >= active_->action_frame_index;
  if (!success) {
    fault_latched_ = true;
    finish(DriveLiftGroupOutcome::kSendFailed, completed_at, action_may_have_applied);
    return DriveLiftFrameAckResult::kAccepted;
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
      return DriveLiftFrameAckResult::kRejected;
    }
    return DriveLiftFrameAckResult::kAccepted;
  }

  MonotonicTime nominal_next;
  MonotonicTime completed_plus_period;
  MonotonicTime completed_plus_gap;
  if (!checked_add(*active_->started_at, config_.group_period, &nominal_next) ||
    !checked_add(completed_at, config_.group_period, &completed_plus_period) ||
    !checked_add(completed_at, config_.frame_gap, &completed_plus_gap))
  {
    latch_internal(completed_at);
    return DriveLiftFrameAckResult::kRejected;
  }
  next_group_not_before_ = completed_at >= nominal_next ?
    completed_plus_period : std::max(nominal_next, completed_plus_gap);
  finish(DriveLiftGroupOutcome::kSucceeded, completed_at, true);
  return DriveLiftFrameAckResult::kAccepted;
}

bool DriveLiftGroupScheduler::abort_for_hold(MonotonicTime now) noexcept
{
  if (!accept_time(now)) {
    return false;
  }
  if (!active_.has_value()) {
    return !fault_latched_;
  }
  const bool issued_action = outstanding_.has_value() &&
    outstanding_->frame_index >= active_->action_frame_index;
  const bool acknowledged_action =
    active_->successful_frame_count > active_->action_frame_index;
  const bool action_may_have_applied = issued_action || acknowledged_action;
  if (action_may_have_applied) {
    fault_latched_ = true;
  }
  if (!checked_add(now, config_.group_period, &next_group_not_before_)) {
    latch_internal(now);
    return false;
  }
  finish(
    action_may_have_applied ? DriveLiftGroupOutcome::kAbortedAfterAction :
    DriveLiftGroupOutcome::kAbortedBeforeAction,
    now, action_may_have_applied);
  return !action_may_have_applied;
}

std::optional<DriveLiftGroupCompletion> DriveLiftGroupScheduler::take_completion() noexcept
{
  auto result = completion_;
  completion_.reset();
  return result;
}

bool DriveLiftGroupScheduler::active() const noexcept
{
  return active_.has_value();
}

bool DriveLiftGroupScheduler::ready_for_new_group(MonotonicTime now) const noexcept
{
  return !fault_latched_ && !active_.has_value() && !completion_.has_value() &&
         now >= next_group_not_before_;
}

bool DriveLiftGroupScheduler::frame_outstanding() const noexcept
{
  return outstanding_.has_value();
}

bool DriveLiftGroupScheduler::action_may_have_applied() const noexcept
{
  if (!active_.has_value()) {
    return false;
  }
  const bool issued_action = outstanding_.has_value() &&
    outstanding_->frame_index >= active_->action_frame_index;
  const bool acknowledged_action =
    active_->successful_frame_count > active_->action_frame_index;
  return issued_action || acknowledged_action;
}

bool DriveLiftGroupScheduler::fault_latched() const noexcept
{
  return fault_latched_;
}

void DriveLiftGroupScheduler::finish(
  DriveLiftGroupOutcome outcome, MonotonicTime completed_at,
  bool action_may_have_applied) noexcept
{
  if (!active_.has_value() || completion_.has_value()) {
    fault_latched_ = true;
    return;
  }
  completion_ = DriveLiftGroupCompletion{
    active_->group_token, active_->identity, outcome, completed_at,
    active_->successful_frame_count, action_may_have_applied};
  outstanding_.reset();
  active_.reset();
}

void DriveLiftGroupScheduler::latch_internal(MonotonicTime now) noexcept
{
  fault_latched_ = true;
  if (active_.has_value() && !completion_.has_value()) {
    const bool action_may_have_applied =
      active_->successful_frame_count > active_->action_frame_index ||
      (outstanding_.has_value() &&
      outstanding_->frame_index >= active_->action_frame_index);
    finish(DriveLiftGroupOutcome::kInternalFault, now, action_may_have_applied);
  }
}

}  // namespace tjy_forklift_hardware
