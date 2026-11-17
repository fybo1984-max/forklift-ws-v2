#include "tjy_forklift_hardware/command_arbiter.hpp"

#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <type_traits>

namespace tjy_forklift_hardware
{
namespace
{

static_assert(std::is_nothrow_copy_constructible_v<IntentPayload>);
static_assert(std::is_nothrow_copy_assignable_v<IntentPayload>);
static_assert(std::is_nothrow_move_constructible_v<IntentPayload>);
static_assert(std::is_nothrow_move_assignable_v<IntentPayload>);

std::optional<std::size_t> source_index(IntentSource source) noexcept
{
  switch (source) {
    case IntentSource::kNavigation:
      return 0U;
    case IntentSource::kDocking:
      return 1U;
    case IntentSource::kForkHeight:
      return 2U;
  }
  return std::nullopt;
}

ControlAuthority source_authority(IntentSource source) noexcept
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

bool authority_is_valid(ControlAuthority authority) noexcept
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

bool payload_is_valid(const IntentPayload & payload) noexcept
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

bool payload_allowed(ControlAuthority authority, const IntentPayload & payload) noexcept
{
  if (std::holds_alternative<ParkIntent>(payload)) {
    return authority != ControlAuthority::kNone;
  }
  switch (authority) {
    case ControlAuthority::kNavigation:
      return std::holds_alternative<BaseMotionIntent>(payload);
    case ControlAuthority::kDocking:
      return std::holds_alternative<BaseMotionIntent>(payload) ||
             std::holds_alternative<SteeringPreparationIntent>(payload) ||
             std::holds_alternative<DockingPivotIntent>(payload);
    case ControlAuthority::kForkHeight:
      return std::holds_alternative<ForkHeightIntent>(payload);
    case ControlAuthority::kNone:
      return false;
  }
  return false;
}

bool same_payload(const IntentPayload & left, const IntentPayload & right) noexcept
{
  if (left.index() != right.index()) {
    return false;
  }
  if (std::holds_alternative<ParkIntent>(left)) {
    return true;
  }
  if (const auto * left_motion = std::get_if<BaseMotionIntent>(&left)) {
    const auto & right_motion = std::get<BaseMotionIntent>(right);
    return left_motion->linear_x_mps == right_motion.linear_x_mps &&
           left_motion->angular_z_rad_s == right_motion.angular_z_rad_s;
  }
  if (const auto * left_steering = std::get_if<SteeringPreparationIntent>(&left)) {
    return left_steering->target_angle_rad ==
           std::get<SteeringPreparationIntent>(right).target_angle_rad;
  }
  if (const auto * left_pivot = std::get_if<DockingPivotIntent>(&left)) {
    const auto & right_pivot = std::get<DockingPivotIntent>(right);
    return left_pivot->target_angle_rad == right_pivot.target_angle_rad &&
           left_pivot->angular_z_rad_s == right_pivot.angular_z_rad_s;
  }
  const auto & left_fork = std::get<ForkHeightIntent>(left);
  const auto & right_fork = std::get<ForkHeightIntent>(right);
  return left_fork.target_height_m == right_fork.target_height_m &&
         left_fork.tolerance_m == right_fork.tolerance_m;
}

DecisionKind decision_kind(const IntentPayload & payload) noexcept
{
  if (std::holds_alternative<BaseMotionIntent>(payload)) {
    return DecisionKind::kBaseMotion;
  }
  if (std::holds_alternative<SteeringPreparationIntent>(payload)) {
    return DecisionKind::kSteeringPreparation;
  }
  if (std::holds_alternative<DockingPivotIntent>(payload)) {
    return DecisionKind::kDockingPivot;
  }
  if (std::holds_alternative<ForkHeightIntent>(payload)) {
    return DecisionKind::kForkHeight;
  }
  return DecisionKind::kPark;
}

ArbitrationDecision park_decision(
  DecisionBlocker blocker, ControlAuthority authority, std::uint64_t epoch) noexcept
{
  ArbitrationDecision result;
  result.blocker = blocker;
  result.authority = authority;
  result.authority_epoch = epoch;
  return result;
}

}  // namespace

CommandArbiter::CommandArbiter(ArbiterConfig config)
: config_(config)
{
  if (config_.intent_timeout <= std::chrono::nanoseconds::zero()) {
    throw std::invalid_argument("intent timeout must be positive");
  }
}

bool CommandArbiter::set_authority(
  ControlAuthority authority, std::uint64_t epoch) noexcept
{
  if (!authority_is_valid(authority)) {
    internal_fault_latched_ = true;
    active_intent_.reset();
    return false;
  }
  if (authority == authority_ && epoch == authority_epoch_) {
    return true;
  }
  if (epoch <= authority_epoch_) {
    conflict_latched_ = true;
    active_intent_.reset();
    return false;
  }

  authority_ = authority;
  authority_epoch_ = epoch;
  handoff_pending_ = authority_ != ControlAuthority::kNone;
  conflict_latched_ = false;
  active_intent_.reset();
  for (auto & record : source_records_) {
    record = SourceRecord{};
  }
  return true;
}

SubmitResult CommandArbiter::submit(
  const IntentEnvelope & intent, MonotonicTime received_at) noexcept
{
  if (last_time_.has_value() && received_at < *last_time_) {
    internal_fault_latched_ = true;
    active_intent_.reset();
    return SubmitResult::kRejectedTimeRegression;
  }
  last_time_ = received_at;

  const auto index = source_index(intent.source);
  if (!index.has_value()) {
    conflict_latched_ = true;
    active_intent_.reset();
    return SubmitResult::kRejectedSource;
  }
  if (authority_ == ControlAuthority::kNone) {
    return SubmitResult::kRejectedNoAuthority;
  }
  // ROS队列可能在权限切换后才交付旧权限代的最后一个PARK心跳。旧代命令
  // 已不可能获得执行权，按“无权限”丢弃即可；只有越过当前代的命令才是
  // 真正的权限矛盾。这样通用动作切换不会因正常的在途消息锁死Owner。
  if (intent.authority_epoch < authority_epoch_) {
    return SubmitResult::kRejectedNoAuthority;
  }
  if (intent.authority_epoch > authority_epoch_) {
    conflict_latched_ = true;
    active_intent_.reset();
    return SubmitResult::kRejectedEpoch;
  }
  if (source_authority(intent.source) != authority_) {
    conflict_latched_ = true;
    active_intent_.reset();
    return SubmitResult::kRejectedSource;
  }
  if (!payload_is_valid(intent.payload) || !payload_allowed(authority_, intent.payload)) {
    conflict_latched_ = true;
    active_intent_.reset();
    return SubmitResult::kRejectedPayload;
  }

  auto & record = source_records_[*index];
  if (record.present && intent.sequence < record.sequence) {
    conflict_latched_ = true;
    active_intent_.reset();
    return SubmitResult::kRejectedReplay;
  }
  if (record.present && intent.sequence == record.sequence) {
    if (same_payload(record.payload, intent.payload)) {
      return SubmitResult::kIdempotent;
    }
    conflict_latched_ = true;
    active_intent_.reset();
    return SubmitResult::kRejectedConflict;
  }

  record.present = true;
  record.sequence = intent.sequence;
  record.payload = intent.payload;
  active_intent_ = ActiveIntent{intent, received_at};
  return SubmitResult::kAccepted;
}

void CommandArbiter::discard_active_intent() noexcept
{
  active_intent_.reset();
}

ArbitrationDecision CommandArbiter::evaluate(
  const GateSnapshot & gates, MonotonicTime now) noexcept
{
  bool gate_transition = false;
  if (last_gate_sequence_.has_value()) {
    if (gates.gate_sequence < *last_gate_sequence_) {
      internal_fault_latched_ = true;
      active_intent_.reset();
    } else if (gates.gate_sequence != *last_gate_sequence_) {
      gate_transition = true;
      active_intent_.reset();
    }
  }
  last_gate_sequence_ = gates.gate_sequence;

  if (last_time_.has_value() && now < *last_time_) {
    internal_fault_latched_ = true;
    active_intent_.reset();
  } else {
    last_time_ = now;
  }

  const bool steering_preparation_requested =
    active_intent_.has_value() &&
    std::holds_alternative<SteeringPreparationIntent>(
    active_intent_->envelope.payload);

  if (!gates.dual_owner_ready) {
    active_intent_.reset();
    return park_decision(
      DecisionBlocker::kOwnerNotReady, authority_, authority_epoch_);
  }
  if (gates.hard_hold_mask != 0U &&
    !(steering_preparation_requested && gates.steering_preparation_permitted))
  {
    active_intent_.reset();
    return park_decision(DecisionBlocker::kHardHold, authority_, authority_epoch_);
  }
  if (!gates.safety_permit_fresh) {
    active_intent_.reset();
    return park_decision(
      DecisionBlocker::kSafetyPermitStale, authority_, authority_epoch_);
  }
  if (internal_fault_latched_) {
    return park_decision(
      DecisionBlocker::kInternalFault, authority_, authority_epoch_);
  }
  if (conflict_latched_) {
    return park_decision(
      DecisionBlocker::kConflictLatched, authority_, authority_epoch_);
  }
  if (gate_transition) {
    return park_decision(
      DecisionBlocker::kGateTransition, authority_, authority_epoch_);
  }
  if (authority_ == ControlAuthority::kNone) {
    return park_decision(DecisionBlocker::kNoAuthority, authority_, authority_epoch_);
  }
  if (handoff_pending_) {
    // A pre-handoff intent may have been received before the first gate
    // sequence baseline, so it is never eligible after the handoff clears.
    active_intent_.reset();
    if (gates.stationary_feedback_fresh && gates.stationary) {
      handoff_pending_ = false;
    }
    return park_decision(
      DecisionBlocker::kAuthorityHandoff, authority_, authority_epoch_);
  }
  if (!active_intent_.has_value() || now < active_intent_->received_at ||
    now - active_intent_->received_at >= config_.intent_timeout)
  {
    if (active_intent_.has_value() && now < active_intent_->received_at) {
      internal_fault_latched_ = true;
      active_intent_.reset();
      return park_decision(
        DecisionBlocker::kInternalFault, authority_, authority_epoch_);
    }
    active_intent_.reset();
    return park_decision(
      DecisionBlocker::kNoFreshIntent, authority_, authority_epoch_);
  }

  const auto & envelope = active_intent_->envelope;
  if (std::holds_alternative<ParkIntent>(envelope.payload)) {
    auto result = park_decision(
      DecisionBlocker::kExplicitPark, authority_, authority_epoch_);
    result.sequence = envelope.sequence;
    return result;
  }
  if ((std::holds_alternative<SteeringPreparationIntent>(envelope.payload) ||
    std::holds_alternative<ForkHeightIntent>(envelope.payload)) &&
    (!gates.stationary_feedback_fresh || !gates.stationary))
  {
    return park_decision(
      DecisionBlocker::kStationaryRequired, authority_, authority_epoch_);
  }

  ArbitrationDecision result;
  result.kind = decision_kind(envelope.payload);
  result.blocker = DecisionBlocker::kNone;
  result.authority = authority_;
  result.authority_epoch = authority_epoch_;
  result.sequence = envelope.sequence;
  result.payload = envelope.payload;
  return result;
}

bool CommandArbiter::conflict_latched() const noexcept
{
  return conflict_latched_;
}

bool CommandArbiter::internal_fault_latched() const noexcept
{
  return internal_fault_latched_;
}

ControlAuthority CommandArbiter::authority() const noexcept
{
  return authority_;
}

std::uint64_t CommandArbiter::authority_epoch() const noexcept
{
  return authority_epoch_;
}

}  // namespace tjy_forklift_hardware
