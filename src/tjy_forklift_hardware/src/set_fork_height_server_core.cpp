#include "tjy_forklift_hardware/set_fork_height_server_core.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>
#include <variant>

namespace tjy_forklift_hardware
{
namespace
{

bool same_configured_value(double left, double right) noexcept
{
  const double scale = std::max({1.0, std::abs(left), std::abs(right)});
  return std::isfinite(left) && std::isfinite(right) &&
         std::abs(left - right) <=
         8.0 * std::numeric_limits<double>::epsilon() * scale;
}

bool request_accepted(ForkHeightRequestResult result) noexcept
{
  return result == ForkHeightRequestResult::kAccepted ||
         result == ForkHeightRequestResult::kAlreadyAtTarget ||
         result == ForkHeightRequestResult::kIdempotent ||
         result == ForkHeightRequestResult::kLeaseRefreshed;
}

}  // namespace

SetForkHeightActionServerCore::SetForkHeightActionServerCore(
  const HardwareRuntimeConfig & runtime)
: runtime_(runtime),
  intent_lease_(runtime.owner_core.arbiter.intent_timeout),
  heartbeat_period_(runtime.owner_core.arbiter.intent_timeout / 2),
  feedback_lease_(std::min(
      runtime.owner_core.health.feedback_timeouts[
        static_cast<std::size_t>(FeedbackChannel::kForkHeight)],
      runtime.owner_core.health.feedback_timeouts[
        static_cast<std::size_t>(FeedbackChannel::kControllerFault)])),
  transfer_status_(runtime)
{
  if (intent_lease_.count() <= 0 || heartbeat_period_.count() <= 0 ||
    feedback_lease_.count() <= 0 || runtime_.ros.feedback_frame_id.empty())
  {
    throw std::invalid_argument("SetForkHeight server requires positive YAML-owned leases");
  }
}

bool SetForkHeightActionServerCore::set_lifecycle_active(
  bool active, TimePoint now) noexcept
{
  if (!accept_time(now)) {
    return false;
  }
  if (active) {
    if (state_ == SetForkHeightServerState::kFaultHold ||
      state_ == SetForkHeightServerState::kCancelledHold)
    {
      return false;
    }
    if (lifecycle_active_) {
      return true;
    }
    lifecycle_active_ = true;
    if (!transfer_status_.set_active(true, now)) {
      enter_fault_hold("physical-status adapter rejected activation", now);
      return false;
    }
    if (!active_goal_.has_value()) {
      state_ = SetForkHeightServerState::kIdle;
      detail_ = "awaiting exact SetForkHeight goal";
      park_required_ = true;
    }
    return true;
  }

  lifecycle_active_ = false;
  static_cast<void>(transfer_status_.set_active(false, now));
  if (active_goal_.has_value()) {
    transfer_bound_ = false;
    exact_authority_ack_ = false;
    resume_blocked_ = true;
    enter_operational_hold("lifecycle inactive; fork task preserved", now);
  } else {
    state_ = SetForkHeightServerState::kInactive;
    detail_ = "lifecycle inactive";
    park_required_ = true;
  }
  return true;
}

bool SetForkHeightActionServerCore::can_accept_goal(
  const Action::Goal & goal) const noexcept
{
  return lifecycle_active_ && !active_goal_.has_value() &&
         state_ == SetForkHeightServerState::kIdle && valid_goal(goal) &&
         identity_is_new(goal.mission_epoch, goal.action_token);
}

bool SetForkHeightActionServerCore::accept_goal(
  const Action::Goal & goal, TimePoint now) noexcept
{
  if (!accept_time(now) || !can_accept_goal(goal))
  {
    return false;
  }
  active_goal_ = goal;
  owner_authority_binding_.reset();
  highest_epoch_ = goal.mission_epoch;
  highest_token_ = goal.action_token;
  hardware_feedback_.reset();
  hardware_feedback_at_.reset();
  outgoing_heartbeat_.reset();
  pending_heartbeat_.reset();
  action_feedback_.reset();
  action_result_.reset();
  last_hardware_feedback_revision_ = 0U;
  last_hardware_health_revision_ = 0U;
  exact_authority_ack_ = false;
  transfer_bound_ = false;
  resume_blocked_ = false;
  park_required_ = true;
  state_ = SetForkHeightServerState::kAwaitingAuthorityBinding;
  detail_ = "awaiting docking-bound owner authority epoch/token";
  return true;
}

bool SetForkHeightActionServerCore::bind_owner_authority(
  SetForkHeightOwnerAuthorityBinding binding, TimePoint now) noexcept
{
  if (!accept_time(now) || !lifecycle_active_ || !active_goal_.has_value() ||
    binding.parent.mission_epoch != active_goal_->mission_epoch ||
    binding.parent.action_token != active_goal_->action_token ||
    binding.owner_authority_epoch == 0U || binding.authority_token == 0U ||
    state_ == SetForkHeightServerState::kFaultHold ||
    state_ == SetForkHeightServerState::kCancelledHold ||
    state_ == SetForkHeightServerState::kSucceeded)
  {
    return false;
  }
  if (owner_authority_binding_.has_value()) {
    const auto & current = *owner_authority_binding_;
    const bool exact_repeat = current.parent.mission_epoch == binding.parent.mission_epoch &&
      current.parent.action_token == binding.parent.action_token &&
      current.owner_authority_epoch == binding.owner_authority_epoch &&
      current.authority_token == binding.authority_token;
    if (!exact_repeat) {
      enter_fault_hold("fork-height owner authority binding changed after acceptance", now);
    }
    return exact_repeat;
  }
  if (state_ != SetForkHeightServerState::kAwaitingAuthorityBinding ||
    binding.owner_authority_epoch <= highest_owner_authority_epoch_ ||
    binding.authority_token <= highest_authority_token_)
  {
    enter_fault_hold("fork-height owner authority epoch/token was reused or regressed", now);
    return false;
  }

  owner_authority_binding_ = binding;
  highest_owner_authority_epoch_ = binding.owner_authority_epoch;
  highest_authority_token_ = binding.authority_token;
  sequence_epoch_ = 0U;
  sequence_ = 0U;
  state_ = SetForkHeightServerState::kAwaitingAuthorityAck;
  detail_ = "awaiting exact bound sole-owner fork-height authority acknowledgement";
  return true;
}

bool SetForkHeightActionServerCore::observe_hardware_feedback(
  const tjy_forklift_interfaces::msg::HardwareFeedback & feedback,
  TimePoint received_at) noexcept
{
  if (!accept_time(received_at) || !lifecycle_active_ || !active_goal_.has_value() ||
    state_ == SetForkHeightServerState::kFaultHold ||
    state_ == SetForkHeightServerState::kCancelledHold ||
    state_ == SetForkHeightServerState::kSucceeded)
  {
    return false;
  }
  if (!owner_authority_binding_.has_value()) {
    return false;
  }

  using Message = tjy_forklift_interfaces::msg::HardwareFeedback;
  const bool exact_ack = owner_authority_binding_.has_value() &&
    feedback.authority_ack_valid &&
    feedback.accepted_authority == Message::AUTHORITY_FORK_HEIGHT &&
    feedback.accepted_authority_epoch ==
    owner_authority_binding_->owner_authority_epoch;
  if (!exact_ack || !hardware_feedback_valid(feedback) ||
    feedback.feedback_revision == 0U ||
    feedback.feedback_revision <= last_hardware_feedback_revision_ ||
    feedback.health_revision < last_hardware_health_revision_)
  {
    exact_authority_ack_ = false;
    enter_operational_hold(
      "owner authority acknowledgement or hardware feedback is unavailable",
      received_at);
    return false;
  }

  hardware_feedback_ = feedback;
  hardware_feedback_at_ = received_at;
  last_hardware_feedback_revision_ = feedback.feedback_revision;
  last_hardware_health_revision_ = feedback.health_revision;
  exact_authority_ack_ = true;
  if (resume_blocked_) {
    enter_operational_hold(
      "lifecycle interruption requires review; automatic replay is blocked",
      received_at);
    return false;
  }
  park_required_ = false;

  const bool park_in_flight =
    (outgoing_heartbeat_.has_value() && outgoing_heartbeat_->park) ||
    (pending_heartbeat_.has_value() && pending_heartbeat_->park);
  if (!park_in_flight) {
    state_ = transfer_bound_ ? SetForkHeightServerState::kExecuting :
      SetForkHeightServerState::kAwaitingOwnerCycle;
    detail_ = transfer_bound_ ?
      "owner feedback fresh; fork-height heartbeat active" :
      "authority acknowledged; awaiting exact owner cycle";
    next_heartbeat_at_ = received_at;
  }
  return true;
}

bool SetForkHeightActionServerCore::observe_owner_cycle(
  const CanOwnerRuntimeCycle & cycle) noexcept
{
  if (!lifecycle_active_ || !active_goal_.has_value() || !cycle.owner.cycle_executed ||
    !accept_time(cycle.owner.observed_at) ||
    state_ == SetForkHeightServerState::kFaultHold ||
    state_ == SetForkHeightServerState::kCancelledHold)
  {
    return false;
  }
  if (owner_authority_binding_.has_value() && cycle.owner.session.has_value()) {
    const auto & session = *cycle.owner.session;
    const auto & decision = session.owner.arbitration;
    const bool current_authority = decision.authority == ControlAuthority::kForkHeight &&
      decision.authority_epoch == owner_authority_binding_->owner_authority_epoch;
    // PARK and fault arbitration deliberately erase the motion sequence. A
    // permanent failure of this authority must reach the mission even while
    // an exact PARK receipt is pending; waiting for that receipt would hide
    // a required physical review behind a recoverable hold forever.
    const bool permanent_failure = session.session_fault_latched ||
      session.owner.health.persistent_reasons != 0U ||
      (session.owner.gates.hard_hold_mask & (kOwnerCoreFault | kGateAggregationFault)) != 0U ||
      session.fork_height.state == ForkHeightState::kManualReviewHold ||
      session.fork_height.physical_review_required;
    if (current_authority && permanent_failure) {
      enter_fault_hold("sole-owner fork operation requires physical review", cycle.owner.observed_at);
      return false;
    }
  }
  if (!pending_heartbeat_.has_value()) {
    if (!transfer_bound_ || !hardware_fresh(cycle.owner.observed_at) ||
      !cycle.owner.session.has_value() ||
      cycle.owner.session->feedback.revision != last_hardware_feedback_revision_)
    {
      return false;
    }
    const bool observed = transfer_status_.observe_owner_cycle(cycle);
    if (observed) {
      update_action_feedback(cycle);
    }
    return observed;
  }

  const auto heartbeat = *pending_heartbeat_;
  if (heartbeat.park) {
    if (!cycle.owner.session.has_value()) {
      return false;
    }
    const auto & decision = cycle.owner.session->owner.arbitration;
    if (decision.authority_epoch != heartbeat.intent.authority_epoch ||
      decision.sequence != heartbeat.intent.sequence ||
      decision.authority != ControlAuthority::kForkHeight ||
      decision.kind != DecisionKind::kPark ||
      decision.blocker != DecisionBlocker::kExplicitPark ||
      !std::holds_alternative<ParkIntent>(decision.payload))
    {
      return false;
    }
    pending_heartbeat_.reset();
    next_heartbeat_at_ = cycle.owner.observed_at + heartbeat_period_;
    if (exact_authority_ack_ && lifecycle_active_ && !resume_blocked_ &&
      state_ == SetForkHeightServerState::kOperationalHold)
    {
      state_ = transfer_bound_ ? SetForkHeightServerState::kExecuting :
        SetForkHeightServerState::kAwaitingOwnerCycle;
      park_required_ = false;
      detail_ = "parking barrier observed; ready for a fresh fork-height lease";
    }
    return true;
  }

  if (!hardware_fresh(cycle.owner.observed_at) ||
    !cycle.owner.session.has_value() ||
    cycle.owner.session->feedback.revision != last_hardware_feedback_revision_ ||
    !cycle_matches(cycle, heartbeat))
  {
    enter_operational_hold("owner cycle did not acknowledge the exact heartbeat", cycle.owner.observed_at);
    return false;
  }

  bool accepted = false;
  if (!transfer_bound_) {
    accepted = transfer_status_.bind_action(heartbeat.binding, cycle);
    if (!accepted) {
      enter_operational_hold(
        "owner cycle could not bind the exact action identity",
        cycle.owner.observed_at);
      return false;
    }
    transfer_bound_ = true;
  } else {
    accepted = transfer_status_.observe_owner_cycle(cycle);
  }
  if (!accepted) {
    if (transfer_status_.snapshot().state ==
      OwnerDockingTransferStatusState::kFault)
    {
      enter_fault_hold(
        "owner physical-status adapter rejected the owner cycle",
        cycle.owner.observed_at);
    } else {
      enter_operational_hold(
        "owner physical-status source did not accept the exact cycle",
        cycle.owner.observed_at);
    }
    return false;
  }

  pending_heartbeat_.reset();
  next_heartbeat_at_ = heartbeat.issued_at + heartbeat_period_;
  state_ = SetForkHeightServerState::kExecuting;
  detail_ = "exact fork-height owner cycle accepted";
  park_required_ = false;
  if (transfer_bound_ && transfer_status_.snapshot().message.has_value()) {
    update_action_feedback(cycle);
  }
  return true;
}

bool SetForkHeightActionServerCore::cancel_goal(
  OwnerDockingActionIdentity identity, TimePoint now) noexcept
{
  if (!accept_time(now) || !identity_matches(identity) ||
    state_ == SetForkHeightServerState::kSucceeded)
  {
    return false;
  }
  if (transfer_bound_) {
    static_cast<void>(transfer_status_.release_action(identity, now));
  }
  state_ = SetForkHeightServerState::kCancelledHold;
  detail_ = "fork-height goal cancelled; physical task preserved for review";
  park_required_ = true;
  outgoing_heartbeat_.reset();
  pending_heartbeat_.reset();
  queue_park_heartbeat(now);
  return true;
}

bool SetForkHeightActionServerCore::release_goal(
  OwnerDockingActionIdentity identity, TimePoint now) noexcept
{
  if (!accept_time(now) || !lifecycle_active_ ||
    state_ != SetForkHeightServerState::kSucceeded ||
    !identity_matches(identity))
  {
    return false;
  }
  if (transfer_bound_ && !transfer_status_.release_action(identity, now)) {
    return false;
  }
  active_goal_.reset();
  owner_authority_binding_.reset();
  hardware_feedback_.reset();
  hardware_feedback_at_.reset();
  outgoing_heartbeat_.reset();
  pending_heartbeat_.reset();
  next_heartbeat_at_.reset();
  action_feedback_.reset();
  action_result_.reset();
  exact_authority_ack_ = false;
  transfer_bound_ = false;
  resume_blocked_ = false;
  state_ = SetForkHeightServerState::kIdle;
  detail_ = "completed fork-height identity released";
  park_required_ = true;
  return true;
}

SetForkHeightServerSnapshot SetForkHeightActionServerCore::tick(
  TimePoint now) noexcept
{
  if (!accept_time(now) || !active_goal_.has_value())
  {
    return snapshot();
  }

  if (state_ == SetForkHeightServerState::kSucceeded ||
    state_ == SetForkHeightServerState::kCancelledHold ||
    state_ == SetForkHeightServerState::kFaultHold)
  {
    if (pending_heartbeat_.has_value() && pending_heartbeat_->park &&
      now >= pending_heartbeat_->lease_expires_at)
    {
      pending_heartbeat_.reset();
    }
    if (!outgoing_heartbeat_.has_value() && !pending_heartbeat_.has_value() &&
      (!next_heartbeat_at_.has_value() || now >= *next_heartbeat_at_))
    {
      queue_park_heartbeat(now);
    }
    return snapshot();
  }
  if (state_ == SetForkHeightServerState::kAwaitingAuthorityBinding) {
    return snapshot();
  }

  const auto physical = transfer_status_.tick(now);
  if (physical.state == OwnerDockingTransferStatusState::kFault) {
    enter_fault_hold("owner physical-status adapter fault", now);
    return snapshot();
  }
  if (!hardware_fresh(now)) {
    enter_operational_hold("hardware feedback lease expired", now);
    return snapshot();
  }
  if (!exact_authority_ack_) {
    enter_operational_hold("fork-height authority acknowledgement is not current", now);
    return snapshot();
  }

  if (pending_heartbeat_.has_value() &&
    now >= pending_heartbeat_->lease_expires_at)
  {
    pending_heartbeat_.reset();
    enter_operational_hold("owner did not acknowledge the intent before lease expiry", now);
    return snapshot();
  }
  if (outgoing_heartbeat_.has_value() || pending_heartbeat_.has_value()) {
    return snapshot();
  }
  if (!next_heartbeat_at_.has_value() || now >= *next_heartbeat_at_) {
    if (park_required_ || state_ == SetForkHeightServerState::kOperationalHold) {
      queue_park_heartbeat(now);
    } else {
      queue_motion_heartbeat(now);
    }
  }
  return snapshot();
}

std::optional<SetForkHeightIntentHeartbeat>
SetForkHeightActionServerCore::take_intent_heartbeat() noexcept
{
  if (!outgoing_heartbeat_.has_value()) {
    return std::nullopt;
  }
  auto output = outgoing_heartbeat_;
  pending_heartbeat_ = outgoing_heartbeat_;
  outgoing_heartbeat_.reset();
  return output;
}

SetForkHeightServerSnapshot SetForkHeightActionServerCore::snapshot() const
{
  SetForkHeightServerSnapshot output;
  output.state = state_;
  output.active_goal = active_goal_;
  if (owner_authority_binding_.has_value()) {
    output.required_authority = std::pair{
      ControlAuthority::kForkHeight,
      owner_authority_binding_->owner_authority_epoch};
  }
  output.feedback = action_feedback_;
  output.result = action_result_;
  output.park_required = park_required_;
  output.task_preserved = active_goal_.has_value() &&
    state_ != SetForkHeightServerState::kSucceeded;
  output.process_should_exit = false;
  output.detail = detail_;
  return output;
}

bool SetForkHeightActionServerCore::accept_time(TimePoint now) noexcept
{
  if (last_event_at_.has_value() && now < *last_event_at_) {
    enter_fault_hold("steady clock regressed", *last_event_at_);
    return false;
  }
  last_event_at_ = now;
  return true;
}

bool SetForkHeightActionServerCore::valid_goal(const Action::Goal & goal) const noexcept
{
  if (goal.mission_epoch == 0U || goal.action_token == 0U) {
    return false;
  }
  const auto & fork = runtime_.fork_height_controller;
  return (same_configured_value(goal.target_height_m, fork.transport_target_m) &&
         same_configured_value(goal.tolerance_m, fork.transport_tolerance_m)) ||
         (same_configured_value(goal.target_height_m, fork.pickup_dropoff_target_m) &&
         same_configured_value(goal.tolerance_m, fork.pickup_dropoff_tolerance_m));
}

OwnerDockingTransferOperation
SetForkHeightActionServerCore::operation_for_goal(const Action::Goal & goal) const noexcept
{
  return same_configured_value(
    goal.target_height_m, runtime_.fork_height_controller.transport_target_m) ?
    OwnerDockingTransferOperation::kLiftToTransport :
    OwnerDockingTransferOperation::kLowerToDropoff;
}

bool SetForkHeightActionServerCore::hardware_feedback_valid(
  const tjy_forklift_interfaces::msg::HardwareFeedback & feedback) const noexcept
{
  return feedback.header.frame_id == runtime_.ros.feedback_frame_id &&
         feedback.fork_height_valid && std::isfinite(feedback.fork_height_m) &&
         feedback.fork_height_m >= runtime_.fork_height_controller.feedback_valid_min_m &&
         feedback.fork_height_m <= runtime_.fork_height_controller.feedback_valid_max_m &&
         feedback.controller_fault_valid && feedback.controller_fault_code == 0U &&
         feedback.persistent_health_reasons == 0U &&
         feedback.transient_health_reasons == 0U &&
         feedback.transient_stale_feedback_mask == 0U &&
         feedback.persistent_stale_feedback_mask == 0U;
}

bool SetForkHeightActionServerCore::cycle_matches(
  const CanOwnerRuntimeCycle & cycle,
  const SetForkHeightIntentHeartbeat & heartbeat) const noexcept
{
  if (!cycle.owner.session.has_value()) {
    return false;
  }
  const auto & session = *cycle.owner.session;
  const auto & decision = session.owner.arbitration;
  const auto * expected = std::get_if<ForkHeightIntent>(&heartbeat.intent.payload);
  const auto * actual = std::get_if<ForkHeightIntent>(&decision.payload);
  const bool physical_snapshot_matches = hardware_feedback_.has_value() &&
    session.feedback.fork_height.has_value() &&
    session.feedback.fork_height->service_data_header_valid &&
    same_configured_value(
    session.feedback.fork_height->height_m, hardware_feedback_->fork_height_m) &&
    session.feedback.controller_fault.has_value() &&
    !session.feedback.controller_fault->active;
  return expected != nullptr && actual != nullptr &&
         physical_snapshot_matches &&
         // motion_intent_eligible表示此时总线是否有非零帧时隙，不表示目标
         // 是否获准。到位稳定及H0保活都可能占用PARK时隙；以准确请求回执为准。
         decision.blocker == DecisionBlocker::kNone &&
         decision.authority == ControlAuthority::kForkHeight &&
         decision.kind == DecisionKind::kForkHeight &&
         decision.authority_epoch == heartbeat.intent.authority_epoch &&
         decision.sequence == heartbeat.intent.sequence &&
         same_configured_value(actual->target_height_m, expected->target_height_m) &&
         same_configured_value(actual->tolerance_m, expected->tolerance_m) &&
         session.fork_request.has_value() &&
         request_accepted(*session.fork_request);
}

bool SetForkHeightActionServerCore::hardware_fresh(TimePoint now) const noexcept
{
  return hardware_feedback_at_.has_value() && now >= *hardware_feedback_at_ &&
         now - *hardware_feedback_at_ < feedback_lease_;
}

bool SetForkHeightActionServerCore::identity_is_new(
  std::uint64_t epoch, std::uint64_t token) const noexcept
{
  return epoch > highest_epoch_ ||
         (epoch == highest_epoch_ && token > highest_token_);
}

bool SetForkHeightActionServerCore::identity_matches(
  OwnerDockingActionIdentity identity) const noexcept
{
  return active_goal_.has_value() && identity.mission_epoch != 0U &&
         identity.action_token != 0U &&
         identity.mission_epoch == active_goal_->mission_epoch &&
         identity.action_token == active_goal_->action_token;
}

bool SetForkHeightActionServerCore::advance_sequence(std::uint64_t epoch) noexcept
{
  if (sequence_epoch_ != epoch) {
    sequence_epoch_ = epoch;
    sequence_ = 0U;
  }
  if (sequence_ == std::numeric_limits<std::uint64_t>::max()) {
    return false;
  }
  ++sequence_;
  return true;
}

void SetForkHeightActionServerCore::queue_motion_heartbeat(TimePoint now) noexcept
{
  if (!active_goal_.has_value() || !owner_authority_binding_.has_value() ||
    !advance_sequence(owner_authority_binding_->owner_authority_epoch))
  {
    enter_fault_hold("fork-height intent sequence exhausted", now);
    return;
  }
  SetForkHeightIntentHeartbeat output;
  output.intent.source = IntentSource::kForkHeight;
  output.intent.authority_epoch = owner_authority_binding_->owner_authority_epoch;
  output.intent.sequence = sequence_;
  output.intent.payload = ForkHeightIntent{
    active_goal_->target_height_m, active_goal_->tolerance_m};
  output.binding.mission_epoch = active_goal_->mission_epoch;
  output.binding.action_token = active_goal_->action_token;
  output.binding.owner_authority_epoch =
    owner_authority_binding_->owner_authority_epoch;
  output.binding.authority_token = owner_authority_binding_->authority_token;
  output.binding.operation = operation_for_goal(*active_goal_);
  output.binding.initial_intent_sequence = sequence_;
  output.binding.target_height_m = active_goal_->target_height_m;
  output.binding.target_tolerance_m = active_goal_->tolerance_m;
  output.issued_at = now;
  output.lease_expires_at = now + intent_lease_;
  output.park = false;
  outgoing_heartbeat_ = output;
  next_heartbeat_at_ = now + heartbeat_period_;
  state_ = transfer_bound_ ? SetForkHeightServerState::kExecuting :
    SetForkHeightServerState::kAwaitingOwnerCycle;
  detail_ = "fork-height intent heartbeat ready for sole owner";
}

void SetForkHeightActionServerCore::queue_park_heartbeat(TimePoint now) noexcept
{
  if (!active_goal_.has_value() || !owner_authority_binding_.has_value() ||
    outgoing_heartbeat_.has_value() ||
    !advance_sequence(owner_authority_binding_->owner_authority_epoch))
  {
    if (active_goal_.has_value() && sequence_ ==
      std::numeric_limits<std::uint64_t>::max())
    {
      state_ = SetForkHeightServerState::kFaultHold;
      detail_ = "fork-height park sequence exhausted; owner must remain in native parking";
    }
    return;
  }
  SetForkHeightIntentHeartbeat output;
  output.intent.source = IntentSource::kForkHeight;
  output.intent.authority_epoch = owner_authority_binding_->owner_authority_epoch;
  output.intent.sequence = sequence_;
  output.intent.payload = ParkIntent{};
  output.binding.mission_epoch = active_goal_->mission_epoch;
  output.binding.action_token = active_goal_->action_token;
  output.binding.owner_authority_epoch =
    owner_authority_binding_->owner_authority_epoch;
  output.binding.authority_token = owner_authority_binding_->authority_token;
  output.binding.operation = operation_for_goal(*active_goal_);
  output.binding.initial_intent_sequence = sequence_;
  output.binding.target_height_m = active_goal_->target_height_m;
  output.binding.target_tolerance_m = active_goal_->tolerance_m;
  output.issued_at = now;
  output.lease_expires_at = now + intent_lease_;
  output.park = true;
  outgoing_heartbeat_ = output;
  next_heartbeat_at_ = now + heartbeat_period_;
  park_required_ = true;
}

void SetForkHeightActionServerCore::enter_operational_hold(
  const char * detail, TimePoint now) noexcept
{
  if (state_ == SetForkHeightServerState::kFaultHold ||
    state_ == SetForkHeightServerState::kCancelledHold ||
    state_ == SetForkHeightServerState::kSucceeded)
  {
    return;
  }
  const bool already_holding =
    state_ == SetForkHeightServerState::kOperationalHold;
  state_ = SetForkHeightServerState::kOperationalHold;
  detail_ = detail;
  park_required_ = true;
  if (outgoing_heartbeat_.has_value() && outgoing_heartbeat_->park) {
    return;
  }
  if (pending_heartbeat_.has_value() && pending_heartbeat_->park &&
    now < pending_heartbeat_->lease_expires_at)
  {
    return;
  }
  // Once an explicit PARK lease has been accepted, the sole owner already
  // keeps emitting the physical stop group. Preserve the YAML-derived
  // heartbeat cadence instead of creating a new logical sequence on every
  // high-rate policy tick.
  if (already_holding && !outgoing_heartbeat_.has_value() &&
    !pending_heartbeat_.has_value() && next_heartbeat_at_.has_value() &&
    now < *next_heartbeat_at_)
  {
    return;
  }
  outgoing_heartbeat_.reset();
  pending_heartbeat_.reset();
  queue_park_heartbeat(now);
}

void SetForkHeightActionServerCore::enter_fault_hold(
  const char * detail, TimePoint now) noexcept
{
  state_ = SetForkHeightServerState::kFaultHold;
  detail_ = detail;
  park_required_ = true;
  if (outgoing_heartbeat_.has_value() && outgoing_heartbeat_->park) {
    return;
  }
  if (pending_heartbeat_.has_value() && pending_heartbeat_->park &&
    now < pending_heartbeat_->lease_expires_at)
  {
    return;
  }
  outgoing_heartbeat_.reset();
  pending_heartbeat_.reset();
  queue_park_heartbeat(now);
}

void SetForkHeightActionServerCore::update_action_feedback(
  const CanOwnerRuntimeCycle & cycle) noexcept
{
  if (!active_goal_.has_value() || !cycle.owner.session.has_value()) {
    return;
  }
  const auto & transfer = transfer_status_.snapshot();
  if (!transfer.message.has_value() ||
    !cycle.owner.session->feedback.fork_height.has_value())
  {
    return;
  }
  const double measured = cycle.owner.session->feedback.fork_height->height_m;
  Action::Feedback feedback;
  feedback.mission_epoch = active_goal_->mission_epoch;
  feedback.action_token = active_goal_->action_token;
  feedback.phase = cycle.owner.session->fork_height.state == ForkHeightState::kSucceeded ?
    "succeeded" : "executing";
  feedback.current_height_m = measured;
  feedback.error_m = active_goal_->target_height_m - measured;
  feedback.transfer_status = *transfer.message;
  action_feedback_ = feedback;

  if (cycle.owner.session->fork_height.state == ForkHeightState::kSucceeded &&
    cycle.owner.session->fork_height.succeeded &&
    transfer.message->lift_moving_known &&
    transfer.message->target_height_reached_known &&
    transfer.message->feedback_consistent &&
    transfer.target_height_reached_known &&
    transfer.message->target_height_reached && !transfer.message->lift_moving)
  {
    Action::Result result;
    result.mission_epoch = active_goal_->mission_epoch;
    result.action_token = active_goal_->action_token;
    result.success = true;
    result.message = "sole-owner fork controller verified stable target height";
    result.final_height_m = measured;
    action_result_ = result;
    state_ = SetForkHeightServerState::kSucceeded;
    detail_ = "fork-height goal succeeded from fresh sole-owner physical state";
    park_required_ = true;
    outgoing_heartbeat_.reset();
    pending_heartbeat_.reset();
    queue_park_heartbeat(cycle.owner.observed_at);
  }
}

const char * set_fork_height_server_state_name(
  SetForkHeightServerState state) noexcept
{
  switch (state) {
    case SetForkHeightServerState::kInactive: return "inactive";
    case SetForkHeightServerState::kIdle: return "idle";
    case SetForkHeightServerState::kAwaitingAuthorityBinding:
      return "awaiting_authority_binding";
    case SetForkHeightServerState::kAwaitingAuthorityAck: return "awaiting_authority_ack";
    case SetForkHeightServerState::kAwaitingOwnerCycle: return "awaiting_owner_cycle";
    case SetForkHeightServerState::kExecuting: return "executing";
    case SetForkHeightServerState::kOperationalHold: return "operational_hold";
    case SetForkHeightServerState::kCancelledHold: return "cancelled_hold";
    case SetForkHeightServerState::kSucceeded: return "succeeded";
    case SetForkHeightServerState::kFaultHold: return "fault_hold";
  }
  return "unknown";
}

}  // namespace tjy_forklift_hardware
