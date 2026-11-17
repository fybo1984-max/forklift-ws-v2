#include "tjy_forklift_hardware/safety_context_adapter.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>
#include <variant>

namespace tjy_forklift_hardware
{
namespace
{

using Context = tjy_forklift_interfaces::msg::SafetyContext;
using MissionLoad = tjy_forklift_interfaces::msg::MissionLoadState;

bool valid_authority(ControlAuthority authority) noexcept
{
  switch (authority) {
    case ControlAuthority::kNone:
    case ControlAuthority::kNavigation:
    case ControlAuthority::kDocking:
    case ControlAuthority::kForkHeight:
      return true;
  }
  return false;
}

ControlAuthority authority_for_source(IntentSource source) noexcept
{
  switch (source) {
    case IntentSource::kNavigation:
      return ControlAuthority::kNavigation;
    case IntentSource::kDocking:
      return ControlAuthority::kDocking;
    case IntentSource::kForkHeight:
      return ControlAuthority::kForkHeight;
  }
  return ControlAuthority::kNone;
}

bool same_payload(const IntentPayload & left, const IntentPayload & right) noexcept
{
  if (left.index() != right.index()) {
    return false;
  }
  if (std::holds_alternative<ParkIntent>(left)) {
    return true;
  }
  if (const auto * motion = std::get_if<BaseMotionIntent>(&left)) {
    const auto & other = std::get<BaseMotionIntent>(right);
    return motion->linear_x_mps == other.linear_x_mps &&
           motion->angular_z_rad_s == other.angular_z_rad_s;
  }
  if (const auto * steering = std::get_if<SteeringPreparationIntent>(&left)) {
    return steering->target_angle_rad ==
           std::get<SteeringPreparationIntent>(right).target_angle_rad;
  }
  if (const auto * pivot = std::get_if<DockingPivotIntent>(&left)) {
    const auto & other = std::get<DockingPivotIntent>(right);
    return pivot->target_angle_rad == other.target_angle_rad &&
           pivot->angular_z_rad_s == other.angular_z_rad_s;
  }
  const auto & fork = std::get<ForkHeightIntent>(left);
  const auto & other = std::get<ForkHeightIntent>(right);
  return fork.target_height_m == other.target_height_m &&
         fork.tolerance_m == other.tolerance_m;
}

bool same_intent(const IntentEnvelope & left, const IntentEnvelope & right) noexcept
{
  return left.source == right.source &&
         left.authority_epoch == right.authority_epoch &&
         left.sequence == right.sequence &&
         same_payload(left.payload, right.payload);
}

bool valid_payload(const IntentPayload & payload) noexcept
{
  if (std::holds_alternative<ParkIntent>(payload)) {
    return true;
  }
  if (const auto * motion = std::get_if<BaseMotionIntent>(&payload)) {
    return std::isfinite(motion->linear_x_mps) &&
           std::isfinite(motion->angular_z_rad_s);
  }
  if (const auto * steering = std::get_if<SteeringPreparationIntent>(&payload)) {
    return std::isfinite(steering->target_angle_rad);
  }
  if (const auto * pivot = std::get_if<DockingPivotIntent>(&payload)) {
    return std::isfinite(pivot->target_angle_rad) &&
           std::isfinite(pivot->angular_z_rad_s) &&
           pivot->angular_z_rad_s != 0.0;
  }
  const auto * fork = std::get_if<ForkHeightIntent>(&payload);
  return fork != nullptr && std::isfinite(fork->target_height_m) &&
         std::isfinite(fork->tolerance_m) && fork->tolerance_m > 0.0;
}

}  // namespace

SafetyContextAdapter::SafetyContextAdapter(
  std::string base_frame, std::chrono::nanoseconds source_timeout)
: base_frame_(std::move(base_frame)), source_timeout_(source_timeout)
{
  if (base_frame_.empty() || source_timeout_ <= std::chrono::nanoseconds::zero()) {
    throw std::invalid_argument(
            "SafetyContext adapter requires a base frame and positive source timeout");
  }
}

bool SafetyContextAdapter::same_state(
  const EffectiveState & left, const EffectiveState & right) noexcept
{
  return left.direction == right.direction &&
         left.load_state == right.load_state &&
         left.source_valid == right.source_valid &&
         left.source_fault_mask == right.source_fault_mask;
}

bool SafetyContextAdapter::observe_time(MonotonicTime received_at) noexcept
{
  if (last_time_.has_value() && received_at < *last_time_) {
    latch_fault(Context::SOURCE_FAULT_CLOCK);
    return false;
  }
  last_time_ = received_at;
  return true;
}

void SafetyContextAdapter::latch_fault(std::uint32_t bit) noexcept
{
  if (bit == Context::SOURCE_FAULT_NONE) {
    bit = Context::SOURCE_FAULT_INTERNAL;
  }
  fault_mask_ |= bit;
}

void SafetyContextAdapter::advance_revision() noexcept
{
  if (context_revision_ == std::numeric_limits<std::uint64_t>::max()) {
    latch_fault(Context::SOURCE_FAULT_INTERNAL);
    return;
  }
  ++context_revision_;
}

bool SafetyContextAdapter::observe_authority(
  ControlAuthority authority, std::uint64_t epoch, bool owner_accepted,
  MonotonicTime received_at) noexcept
{
  if (!observe_time(received_at)) {
    return false;
  }
  if (!owner_accepted || !valid_authority(authority) || epoch == 0U) {
    latch_fault(Context::SOURCE_FAULT_AUTHORITY);
    active_intent_.reset();
    intent_received_at_.reset();
    return false;
  }
  if (authority_.has_value() &&
    (epoch < authority_epoch_ ||
    (epoch == authority_epoch_ && authority != *authority_)))
  {
    latch_fault(Context::SOURCE_FAULT_AUTHORITY);
    active_intent_.reset();
    intent_received_at_.reset();
    return false;
  }
  if (!authority_.has_value() || epoch != authority_epoch_ || authority != *authority_) {
    authority_ = authority;
    authority_epoch_ = epoch;
    // A handoff always requires a newly accepted intent from the new source.
    active_intent_.reset();
    intent_received_at_.reset();
  }
  return fault_mask_ == Context::SOURCE_FAULT_NONE;
}

bool SafetyContextAdapter::observe_intent(
  const IntentEnvelope & intent, SubmitResult owner_result,
  MonotonicTime received_at) noexcept
{
  if (!observe_time(received_at)) {
    return false;
  }
  if (owner_result == SubmitResult::kRejectedNoAuthority) {
    const bool no_active_authority =
      !authority_.has_value() || *authority_ == ControlAuthority::kNone;
    const bool delayed_previous_epoch =
      authority_.has_value() && intent.authority_epoch < authority_epoch_;
    if (no_active_authority || delayed_previous_epoch) {
      return fault_mask_ == Context::SOURCE_FAULT_NONE;
    }
  }
  if (owner_result != SubmitResult::kAccepted &&
    owner_result != SubmitResult::kIdempotent)
  {
    latch_fault(Context::SOURCE_FAULT_INTENT);
    active_intent_.reset();
    intent_received_at_.reset();
    return false;
  }
  if (!authority_.has_value() || *authority_ == ControlAuthority::kNone ||
    intent.authority_epoch != authority_epoch_ || intent.sequence == 0U ||
    !valid_payload(intent.payload) ||
    authority_for_source(intent.source) != *authority_)
  {
    latch_fault(Context::SOURCE_FAULT_INTENT);
    active_intent_.reset();
    intent_received_at_.reset();
    return false;
  }

  if (owner_result == SubmitResult::kIdempotent) {
    // The command arbiter deliberately does not renew its lease on an equal
    // sequence. Context freshness must expire at the identical instant.
    if (!active_intent_.has_value() || !same_intent(*active_intent_, intent)) {
      latch_fault(Context::SOURCE_FAULT_INTENT);
      return false;
    }
    return fault_mask_ == Context::SOURCE_FAULT_NONE;
  }

  if (active_intent_.has_value() &&
    intent.authority_epoch == active_intent_->authority_epoch &&
    intent.sequence <= active_intent_->sequence)
  {
    latch_fault(Context::SOURCE_FAULT_INTENT);
    active_intent_.reset();
    intent_received_at_.reset();
    return false;
  }
  active_intent_ = intent;
  intent_received_at_ = received_at;
  return fault_mask_ == Context::SOURCE_FAULT_NONE;
}

bool SafetyContextAdapter::observe_mission_load(
  const MissionLoad & message, MonotonicTime received_at) noexcept
{
  if (!observe_time(received_at)) {
    return false;
  }
  const bool valid_load = message.load_state == MissionLoad::LOAD_EMPTY ||
    message.load_state == MissionLoad::LOAD_LOADED;
  if (message.header.frame_id != base_frame_ || message.task_epoch == 0U ||
    !valid_load)
  {
    latch_fault(Context::SOURCE_FAULT_LOAD_STATE);
    mission_load_.reset();
    load_received_at_.reset();
    return false;
  }
  if (mission_load_.has_value()) {
    const bool epoch_regressed = message.task_epoch < mission_load_->task_epoch;
    const bool revision_regressed = message.task_epoch == mission_load_->task_epoch &&
      message.mission_revision < mission_load_->mission_revision;
    const bool conflicting_duplicate =
      message.task_epoch == mission_load_->task_epoch &&
      message.mission_revision == mission_load_->mission_revision &&
      message.load_state != mission_load_->load_state;
    if (epoch_regressed || revision_regressed || conflicting_duplicate) {
      latch_fault(Context::SOURCE_FAULT_LOAD_STATE);
      mission_load_.reset();
      load_received_at_.reset();
      return false;
    }
  }
  mission_load_ = message;
  // Unlike intent idempotence, an unchanged mission message is an explicit
  // load-state heartbeat and renews only this source lease.
  load_received_at_ = received_at;
  return fault_mask_ == Context::SOURCE_FAULT_NONE;
}

bool SafetyContextAdapter::report_source_fault(
  std::uint32_t fault_bit, MonotonicTime received_at) noexcept
{
  static_cast<void>(observe_time(received_at));
  const std::uint32_t allowed =
    Context::SOURCE_FAULT_AUTHORITY | Context::SOURCE_FAULT_INTENT |
    Context::SOURCE_FAULT_LOAD_STATE | Context::SOURCE_FAULT_CLOCK |
    Context::SOURCE_FAULT_INTERNAL;
  if (fault_bit == Context::SOURCE_FAULT_NONE || (fault_bit & ~allowed) != 0U) {
    fault_bit = Context::SOURCE_FAULT_INTERNAL;
  }
  latch_fault(fault_bit);
  if ((fault_bit & (Context::SOURCE_FAULT_AUTHORITY |
    Context::SOURCE_FAULT_INTENT | Context::SOURCE_FAULT_INTERNAL)) != 0U)
  {
    active_intent_.reset();
    intent_received_at_.reset();
  }
  if ((fault_bit & (Context::SOURCE_FAULT_LOAD_STATE |
    Context::SOURCE_FAULT_INTERNAL)) != 0U)
  {
    mission_load_.reset();
    load_received_at_.reset();
  }
  return false;
}

tjy_forklift_interfaces::msg::SafetyContext SafetyContextAdapter::message(
  MonotonicTime now) noexcept
{
  if (!observe_time(now)) {
    latch_fault(Context::SOURCE_FAULT_CLOCK);
  }

  EffectiveState state;
  state.direction = Context::DIRECTION_UNKNOWN;
  state.load_state = Context::LOAD_UNKNOWN;
  state.source_valid = fault_mask_ == Context::SOURCE_FAULT_NONE;
  state.source_fault_mask = fault_mask_;

  if (state.source_valid) {
    if (authority_.has_value() && *authority_ == ControlAuthority::kNone) {
      state.direction = Context::DIRECTION_STATIONARY;
    } else if (active_intent_.has_value() && intent_received_at_.has_value() &&
      now >= *intent_received_at_ &&
      now - *intent_received_at_ < source_timeout_)
    {
      if (const auto * motion = std::get_if<BaseMotionIntent>(&active_intent_->payload)) {
        if (!std::isfinite(motion->linear_x_mps)) {
          latch_fault(Context::SOURCE_FAULT_INTENT);
        } else if (motion->linear_x_mps > 0.0) {
          state.direction = Context::DIRECTION_FORWARD;
        } else if (motion->linear_x_mps < 0.0) {
          state.direction = Context::DIRECTION_REVERSE;
        } else {
          state.direction = Context::DIRECTION_STATIONARY;
        }
      } else if (std::holds_alternative<DockingPivotIntent>(active_intent_->payload)) {
        // Pivot旋转时base原点近似不平移，但车体四角同时扫掠前后区域。
        // UNKNOWN让近场安全层采用双端包络，不能误报为静止。
        state.direction = Context::DIRECTION_UNKNOWN;
      } else {
        state.direction = Context::DIRECTION_STATIONARY;
      }
    }

    if (mission_load_.has_value() && load_received_at_.has_value() &&
      now >= *load_received_at_ && now - *load_received_at_ < source_timeout_)
    {
      state.load_state = mission_load_->load_state == MissionLoad::LOAD_EMPTY ?
        Context::LOAD_EMPTY : Context::LOAD_LOADED;
    }
  }

  if (fault_mask_ != Context::SOURCE_FAULT_NONE) {
    state.direction = Context::DIRECTION_UNKNOWN;
    state.load_state = Context::LOAD_UNKNOWN;
    state.source_valid = false;
    state.source_fault_mask = fault_mask_;
  }
  if (!previous_state_.has_value() || !same_state(*previous_state_, state)) {
    advance_revision();
  }
  previous_state_ = state;

  Context output;
  output.header.frame_id = base_frame_;
  output.direction = state.direction;
  output.load_state = state.load_state;
  output.source_valid = state.source_valid;
  output.source_fault_mask = state.source_fault_mask;
  output.context_revision = context_revision_;
  return output;
}

bool SafetyContextAdapter::fault_latched() const noexcept
{
  return fault_mask_ != Context::SOURCE_FAULT_NONE;
}

std::uint32_t SafetyContextAdapter::fault_mask() const noexcept
{
  return fault_mask_;
}

}  // namespace tjy_forklift_hardware
