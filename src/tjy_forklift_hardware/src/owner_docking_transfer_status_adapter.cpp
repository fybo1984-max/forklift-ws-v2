#include "tjy_forklift_hardware/owner_docking_transfer_status_adapter.hpp"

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

bool identity_less(
  const OwnerDockingActionIdentity & left,
  const OwnerDockingActionIdentity & right) noexcept
{
  return left.mission_epoch < right.mission_epoch ||
         (left.mission_epoch == right.mission_epoch &&
         left.action_token < right.action_token);
}

bool is_fork_operation(OwnerDockingTransferOperation operation) noexcept
{
  return operation == OwnerDockingTransferOperation::kLiftToTransport ||
         operation == OwnerDockingTransferOperation::kLowerToDropoff;
}

bool base_action_request_matches(const ArbitrationDecision & decision) noexcept
{
  if (decision.authority != ControlAuthority::kDocking) {
    return false;
  }
  if (decision.kind == DecisionKind::kPark) {
    // 插叉/抽叉必须先用同一authority epoch下的PARK建立动作身份和三源基线，
    // 不能要求车辆先动起来再证明动作属于谁。PARK不产生车辆位移。
    return decision.blocker == DecisionBlocker::kExplicitPark &&
           std::holds_alternative<ParkIntent>(decision.payload);
  }
  const auto * motion = std::get_if<BaseMotionIntent>(&decision.payload);
  return decision.blocker == DecisionBlocker::kNone &&
         decision.kind == DecisionKind::kBaseMotion && motion != nullptr &&
         std::isfinite(motion->linear_x_mps) &&
         std::isfinite(motion->angular_z_rad_s);
}

bool fork_request_accepted(ForkHeightRequestResult result) noexcept
{
  return result == ForkHeightRequestResult::kAccepted ||
         result == ForkHeightRequestResult::kAlreadyAtTarget ||
         result == ForkHeightRequestResult::kIdempotent ||
         result == ForkHeightRequestResult::kLeaseRefreshed;
}

bool moving_state(ForkHeightState state) noexcept
{
  return state == ForkHeightState::kMovingUp ||
         state == ForkHeightState::kMovingDown;
}

bool operational_park(const ArbitrationDecision & decision) noexcept
{
  if (decision.kind != DecisionKind::kPark ||
    !std::holds_alternative<ParkIntent>(decision.payload))
  {
    return false;
  }
  switch (decision.blocker) {
    case DecisionBlocker::kHardHold:
    case DecisionBlocker::kSafetyPermitStale:
    case DecisionBlocker::kGateTransition:
    case DecisionBlocker::kNoFreshIntent:
    case DecisionBlocker::kStationaryRequired:
      return true;
    default:
      return false;
  }
}

}  // namespace

OwnerDockingTransferStatusAdapter::OwnerDockingTransferStatusAdapter(
  const HardwareRuntimeConfig & runtime)
: runtime_(runtime),
  freshness_timeout_(*std::min_element(
      runtime.owner_core.health.feedback_timeouts.begin(),
      runtime.owner_core.health.feedback_timeouts.end()))
{
  if (runtime_.ros.feedback_frame_id.empty() || freshness_timeout_.count() <= 0) {
    throw std::invalid_argument("owner transfer status requires a frame and positive feedback lease");
  }
}

bool OwnerDockingTransferStatusAdapter::set_active(
  bool active, TimePoint now) noexcept
{
  if (!accept_time(now)) {
    return false;
  }
  if (!active) {
    active_ = false;
    binding_.reset();
    last_feedback_at_.reset();
    invalidate_message();
    snapshot_.state = fault_latched_ ?
      OwnerDockingTransferStatusState::kFault :
      OwnerDockingTransferStatusState::kInactive;
    return !fault_latched_;
  }
  if (fault_latched_) {
    return false;
  }
  if (active_) {
    return true;
  }
  active_ = true;
  binding_.reset();
  last_feedback_at_.reset();
  invalidate_message();
  snapshot_.state = OwnerDockingTransferStatusState::kAwaitingBinding;
  return true;
}

bool OwnerDockingTransferStatusAdapter::bind_action(
  const OwnerDockingTransferBinding & binding,
  const CanOwnerRuntimeCycle & cycle) noexcept
{
  if (!active_ || fault_latched_ || binding_.has_value() ||
    !cycle.owner.cycle_executed ||
    !valid_binding(binding) || !source_available(cycle, binding.operation) ||
    !exact_accepted_decision(binding, cycle))
  {
    return false;
  }

  // bind读取已完成的Owner周期，不是新的时钟事件。任务线程可能在一次
  // 提前timer检查之后才读取该周期；只检查源帧是否仍在租约内，不能把
  // 正常的缓存帧当成单调时钟倒退，也不能以绑定时刻刷新物理反馈租约。
  const auto binding_at = std::max(
    cycle.owner.observed_at, last_event_at_.value_or(cycle.owner.observed_at));
  if (binding_at - cycle.owner.observed_at >= freshness_timeout_) {
    return false;
  }
  if (!accept_time(binding_at)) {
    return false;
  }

  const OwnerDockingActionIdentity identity{
    binding.mission_epoch, binding.action_token};
  if (highest_identity_.has_value() &&
    identity_less(identity, *highest_identity_))
  {
    return false;
  }
  if (binding.owner_authority_epoch <= highest_owner_authority_epoch_ ||
    binding.authority_token <= highest_authority_token_)
  {
    return false;
  }

  binding_ = binding;
  highest_identity_ = identity;
  highest_owner_authority_epoch_ = binding.owner_authority_epoch;
  highest_authority_token_ = binding.authority_token;
  feedback_floor_ = cycle.owner.session->feedback.revision;
  last_feedback_revision_ = feedback_floor_;
  last_intent_sequence_ = binding.initial_intent_sequence;
  last_feedback_at_.reset();
  invalidate_message();
  snapshot_.state = OwnerDockingTransferStatusState::kAwaitingFreshFeedback;
  return true;
}

bool OwnerDockingTransferStatusAdapter::observe_owner_cycle(
  const CanOwnerRuntimeCycle & cycle) noexcept
{
  if (!active_ || fault_latched_ || !binding_.has_value() ||
    !cycle.owner.cycle_executed || !accept_time(cycle.owner.observed_at))
  {
    return false;
  }
  if (!cycle.owner.session.has_value()) {
    snapshot_.state = OwnerDockingTransferStatusState::kSourceUnavailable;
    mark_message_unusable();
    return false;
  }

  const auto revision = cycle.owner.session->feedback.revision;
  if (revision <= feedback_floor_) {
    if (last_feedback_at_.has_value()) {
      latch_fault();
    }
    return false;
  }
  if (last_feedback_at_.has_value() && revision < last_feedback_revision_) {
    latch_fault();
    return false;
  }
  if (!source_available(cycle, binding_->operation)) {
    snapshot_.state = OwnerDockingTransferStatusState::kSourceUnavailable;
    mark_message_unusable();
    return false;
  }
  const auto & decision = cycle.owner.session->owner.arbitration;
  const auto expected_authority = is_fork_operation(binding_->operation) ?
    ControlAuthority::kForkHeight : ControlAuthority::kDocking;
  const bool same_action_park = decision.authority == expected_authority &&
    decision.authority_epoch == binding_->owner_authority_epoch &&
    (operational_park(decision) ||
    (is_fork_operation(binding_->operation) &&
    decision.kind == DecisionKind::kPark &&
    decision.blocker == DecisionBlocker::kExplicitPark));
  if (same_action_park && is_fork_operation(binding_->operation)) {
    // 升降状态还依赖精确控制器目标/方向回执，不能仅凭仲裁PARK推断。
    snapshot_.state = OwnerDockingTransferStatusState::kSourceUnavailable;
    mark_message_unusable();
    return false;
  }
  // 同一插退叉动作的普通PARK只撤销运动许可，不撤销健康CAN的物理事实。
  // 仲裁保持可使用sequence=0；保留原意图序号下限，恢复时仍验证该下限。
  // 新样本仍须通过上面的健康、revision和epoch检查，重复反馈不能续租。
  if (!same_action_park && !current_decision_matches(cycle)) {
    latch_fault();
    return false;
  }
  // Owner每3 ms运行，但CAN反馈并非每周期更新。同一revision只参与当前
  // 健康/身份检查，不生成新物理样本、不续租；真正倒序仍保持故障。
  if (last_feedback_at_.has_value() && revision == last_feedback_revision_) {
    return false;
  }
  return update_message(cycle);
}

bool OwnerDockingTransferStatusAdapter::release_action(
  OwnerDockingActionIdentity identity, TimePoint now) noexcept
{
  if (!active_ || fault_latched_ || !accept_time(now) ||
    identity.mission_epoch == 0U || identity.action_token == 0U)
  {
    return false;
  }
  // An exact composition may revoke a staged child before its first accepted
  // intent created a status binding. Treat that absence as an idempotent
  // release, while a different active identity remains a hard rejection.
  if (!binding_.has_value()) {
    return true;
  }
  if (binding_->mission_epoch != identity.mission_epoch ||
    binding_->action_token != identity.action_token)
  {
    return false;
  }
  binding_.reset();
  last_feedback_at_.reset();
  invalidate_message();
  snapshot_.state = OwnerDockingTransferStatusState::kAwaitingBinding;
  return true;
}

OwnerDockingTransferStatusSnapshot OwnerDockingTransferStatusAdapter::tick(
  TimePoint now) noexcept
{
  if (!accept_time(now)) {
    return snapshot_;
  }
  if (active_ && !fault_latched_ && binding_.has_value() &&
    last_feedback_at_.has_value() && now - *last_feedback_at_ > freshness_timeout_)
  {
    snapshot_.state = OwnerDockingTransferStatusState::kStale;
    mark_message_unusable();
  }
  return snapshot_;
}

const OwnerDockingTransferStatusSnapshot &
OwnerDockingTransferStatusAdapter::snapshot() const noexcept
{
  return snapshot_;
}

bool OwnerDockingTransferStatusAdapter::accept_time(TimePoint now) noexcept
{
  if (last_event_at_.has_value() && now < *last_event_at_) {
    latch_fault();
    return false;
  }
  last_event_at_ = now;
  return true;
}

bool OwnerDockingTransferStatusAdapter::valid_binding(
  const OwnerDockingTransferBinding & binding) const noexcept
{
  if (binding.mission_epoch == 0U || binding.action_token == 0U ||
    binding.owner_authority_epoch == 0U || binding.authority_token == 0U ||
    binding.initial_intent_sequence == 0U)
  {
    return false;
  }
  const auto & fork = runtime_.fork_height_controller;
  if (binding.operation == OwnerDockingTransferOperation::kLiftToTransport) {
    return same_configured_value(binding.target_height_m, fork.transport_target_m) &&
           same_configured_value(binding.target_tolerance_m, fork.transport_tolerance_m);
  }
  if (binding.operation == OwnerDockingTransferOperation::kLowerToDropoff) {
    return same_configured_value(binding.target_height_m, fork.pickup_dropoff_target_m) &&
           same_configured_value(
      binding.target_tolerance_m, fork.pickup_dropoff_tolerance_m);
  }
  return same_configured_value(binding.target_height_m, 0.0) &&
         same_configured_value(binding.target_tolerance_m, 0.0);
}

bool OwnerDockingTransferStatusAdapter::exact_accepted_decision(
  const OwnerDockingTransferBinding & binding,
  const CanOwnerRuntimeCycle & cycle) const noexcept
{
  if (!cycle.owner.session.has_value()) {
    return false;
  }
  const auto & session = *cycle.owner.session;
  const auto & owner = session.owner;
  const auto & decision = owner.arbitration;
  if (decision.authority_epoch != binding.owner_authority_epoch ||
    decision.sequence != binding.initial_intent_sequence)
  {
    return false;
  }

  if (!is_fork_operation(binding.operation)) {
    return base_action_request_matches(decision) &&
      (decision.kind == DecisionKind::kPark ||
      (session.owner.motion_intent_eligible && session.encoded_base_motion.has_value()));
  }

  // 正常PARK时隙不撤销升降目标；拒绝仍由仲裁blocker和精确请求回执判定。
  if (decision.blocker != DecisionBlocker::kNone) {
    return false;
  }

  const auto * fork = std::get_if<ForkHeightIntent>(&decision.payload);
  return decision.authority == ControlAuthority::kForkHeight &&
         decision.kind == DecisionKind::kForkHeight && fork != nullptr &&
         same_configured_value(fork->target_height_m, binding.target_height_m) &&
         same_configured_value(fork->tolerance_m, binding.target_tolerance_m) &&
         session.fork_request.has_value() &&
         fork_request_accepted(*session.fork_request) &&
         session.fork_height.authority_epoch == binding.owner_authority_epoch &&
         session.fork_height.sequence == binding.initial_intent_sequence &&
         session.fork_height.target_height_m.has_value() &&
         same_configured_value(
    *session.fork_height.target_height_m, binding.target_height_m);
}

bool OwnerDockingTransferStatusAdapter::source_available(
  const CanOwnerRuntimeCycle & cycle,
  OwnerDockingTransferOperation operation) const noexcept
{
  if (cycle.monitor_fault_latched || cycle.process_should_exit ||
    !cycle.owner.feedback_monitoring_armed || cycle.owner.process_should_exit ||
    !cycle.owner.session.has_value())
  {
    return false;
  }
  const auto & session = *cycle.owner.session;
  const auto & health = session.owner.health;
  if (session.session_fault_latched || session.process_should_exit ||
    health.persistent_reasons != 0U || health.transient_reasons != 0U ||
    health.transient_stale_feedback_mask != 0U ||
    health.persistent_stale_feedback_mask != 0U ||
    !session.feedback.controller_fault.has_value() ||
    session.feedback.controller_fault->active)
  {
    return false;
  }
  if (is_fork_operation(operation)) {
    return session.feedback.fork_height.has_value() &&
           session.feedback.fork_height->service_data_header_valid &&
           std::isfinite(session.feedback.fork_height->height_m) &&
           session.feedback.fork_height->height_m >=
           runtime_.fork_height_controller.feedback_valid_min_m &&
           session.feedback.fork_height->height_m <=
           runtime_.fork_height_controller.feedback_valid_max_m;
  }
  return session.feedback.traction.has_value();
}

bool OwnerDockingTransferStatusAdapter::current_decision_matches(
  const CanOwnerRuntimeCycle & cycle) noexcept
{
  const auto & session = *cycle.owner.session;
  const auto & decision = session.owner.arbitration;
  if (decision.authority_epoch != binding_->owner_authority_epoch ||
    decision.sequence < last_intent_sequence_)
  {
    return false;
  }

  if (!is_fork_operation(binding_->operation)) {
    // H2/steering preparation can temporarily gate an accepted motion request.
    // That output gate does not invalidate fresh physical CAN facts for this
    // already-bound action. The Owner retains sole control of motor eligibility.
    if (!base_action_request_matches(decision)) {
      return false;
    }
  } else {
    if (decision.blocker != DecisionBlocker::kNone)
    {
      return false;
    }
    const auto * fork = std::get_if<ForkHeightIntent>(&decision.payload);
    const auto & command = session.fork_height;
    if (decision.authority != ControlAuthority::kForkHeight ||
      decision.kind != DecisionKind::kForkHeight || fork == nullptr ||
      !same_configured_value(fork->target_height_m, binding_->target_height_m) ||
      !same_configured_value(fork->tolerance_m, binding_->target_tolerance_m) ||
      command.authority_epoch != binding_->owner_authority_epoch ||
      command.sequence != decision.sequence ||
      !command.target_height_m.has_value() ||
      !same_configured_value(*command.target_height_m, binding_->target_height_m))
    {
      return false;
    }
    if (moving_state(command.state)) {
      const bool expected_up =
        binding_->operation == OwnerDockingTransferOperation::kLiftToTransport;
      if (!command.ever_commanded_motion ||
        (expected_up && (command.state != ForkHeightState::kMovingUp ||
        command.action != DriveLiftAction::kLiftUp)) ||
        (!expected_up && (command.state != ForkHeightState::kMovingDown ||
        command.action != DriveLiftAction::kLiftDown)))
      {
        return false;
      }
    }
  }
  last_intent_sequence_ = decision.sequence;
  return true;
}

bool OwnerDockingTransferStatusAdapter::update_message(
  const CanOwnerRuntimeCycle & cycle) noexcept
{
  const auto & session = *cycle.owner.session;
  tjy_forklift_interfaces::msg::DockingTransferStatus message;
  // A steady-clock sample cannot be represented as ROS wall time. The future
  // publisher stamps the message; frame identity is already YAML-owned here.
  message.header.frame_id = runtime_.ros.feedback_frame_id;
  message.mission_epoch = binding_->mission_epoch;
  message.action_token = binding_->action_token;
  message.feedback_revision = session.feedback.revision;
  message.fork_contact_known = false;
  message.fork_contact = false;
  message.fork_inserted_known = false;
  message.fork_inserted = false;
  message.lift_moving_known = true;
  message.lift_moving = false;
  message.target_height_reached_known = false;
  message.target_height_reached = false;

  snapshot_.fork_contact_known = false;
  snapshot_.fork_inserted_known = false;
  snapshot_.lift_moving_known = true;
  snapshot_.target_height_reached_known = false;

  if (is_fork_operation(binding_->operation)) {
    const auto & command = session.fork_height;
    message.target_height_reached_known = true;
    snapshot_.target_height_reached_known = true;
    message.lift_moving = moving_state(command.state);
    if (command.state == ForkHeightState::kSucceeded && command.succeeded &&
      command.measured_height_m.has_value() &&
      session.feedback.fork_height.has_value())
    {
      const double measured = session.feedback.fork_height->height_m;
      message.target_height_reached =
        same_configured_value(measured, *command.measured_height_m) &&
        std::abs(measured - binding_->target_height_m) <=
        binding_->target_tolerance_m;
    }
  }

  // Unknown contact/insertion values are not contradictions. Their explicit
  // known bits remain false so a precision or transfer consumer cannot treat
  // the default false values as physical clearance. Height-only consumers may
  // still use the independently-known lift fields.
  message.feedback_consistent = true;
  snapshot_.message = std::move(message);
  snapshot_.observed_at = cycle.owner.observed_at;
  snapshot_.state = OwnerDockingTransferStatusState::kFreshIncomplete;
  snapshot_.task_preserved = true;
  snapshot_.process_should_exit = false;
  last_feedback_at_ = cycle.owner.observed_at;
  last_feedback_revision_ = session.feedback.revision;
  return true;
}

void OwnerDockingTransferStatusAdapter::mark_message_unusable() noexcept
{
  if (snapshot_.message.has_value()) {
    auto & message = *snapshot_.message;
    message.fork_contact_known = false;
    message.fork_contact = false;
    message.fork_inserted_known = false;
    message.fork_inserted = false;
    message.lift_moving_known = false;
    message.lift_moving = false;
    message.target_height_reached_known = false;
    message.target_height_reached = false;
    message.feedback_consistent = false;
    message.source_unavailable =
      snapshot_.state == OwnerDockingTransferStatusState::kSourceUnavailable ||
      snapshot_.state == OwnerDockingTransferStatusState::kStale;
  }
  snapshot_.fork_contact_known = false;
  snapshot_.fork_inserted_known = false;
  snapshot_.lift_moving_known = false;
  snapshot_.target_height_reached_known = false;
  snapshot_.task_preserved = true;
  snapshot_.process_should_exit = false;
}

void OwnerDockingTransferStatusAdapter::invalidate_message() noexcept
{
  snapshot_.message.reset();
  snapshot_.observed_at.reset();
  snapshot_.fork_contact_known = false;
  snapshot_.fork_inserted_known = false;
  snapshot_.lift_moving_known = false;
  snapshot_.target_height_reached_known = false;
  snapshot_.task_preserved = true;
  snapshot_.process_should_exit = false;
}

void OwnerDockingTransferStatusAdapter::latch_fault() noexcept
{
  fault_latched_ = true;
  snapshot_.state = OwnerDockingTransferStatusState::kFault;
  mark_message_unusable();
}

}  // namespace tjy_forklift_hardware
