#include "tjy_forklift_hardware/can_owner_send_session.hpp"

#include <cerrno>
#include <cmath>
#include <stdexcept>
#include <utility>

#include "tjy_forklift_hardware/hardware_runtime_config.hpp"

namespace tjy_forklift_hardware
{

bool is_periodic_heartbeat_write(OwnerSessionWriteKind kind) noexcept
{
  switch (kind) {
    case OwnerSessionWriteKind::kParking:
    case OwnerSessionWriteKind::kSteeringTarget:
    case OwnerSessionWriteKind::kBaseNonzero:
    case OwnerSessionWriteKind::kForkNonzero:
      return true;
    case OwnerSessionWriteKind::kStartupFaultClear:
    case OwnerSessionWriteKind::kStartupContactorClose:
    case OwnerSessionWriteKind::kTractionRecoveryFaultClear:
    case OwnerSessionWriteKind::kTractionRecoveryContactorClose:
      return false;
  }
  return false;
}
namespace
{

MonotonicTime initial_time(const std::unique_ptr<MonotonicClockSource> & clock)
{
  if (!clock) {
    throw std::invalid_argument("CAN owner send session requires a monotonic clock");
  }
  return clock->now();
}

bool fork_state_active(ForkHeightState state) noexcept
{
  return state == ForkHeightState::kMovingUp ||
         state == ForkHeightState::kMovingDown ||
         state == ForkHeightState::kOperationalHold ||
         state == ForkHeightState::kSettling;
}

bool fork_request_admitted(ForkHeightRequestResult result) noexcept
{
  return result == ForkHeightRequestResult::kAccepted ||
         result == ForkHeightRequestResult::kAlreadyAtTarget ||
         result == ForkHeightRequestResult::kIdempotent ||
         result == ForkHeightRequestResult::kLeaseRefreshed;
}

class RunGuard final
{
public:
  explicit RunGuard(std::atomic_flag & flag) noexcept
  : flag_(flag) {}

  ~RunGuard()
  {
    flag_.clear(std::memory_order_release);
  }

  RunGuard(const RunGuard &) = delete;
  RunGuard & operator=(const RunGuard &) = delete;

private:
  std::atomic_flag & flag_;
};

}  // namespace

MonotonicTime SystemMonotonicClock::now() noexcept
{
  return std::chrono::steady_clock::now();
}

CanOwnerSendSessionConfig make_can_owner_send_session_config(
  const HardwareRuntimeConfig & runtime)
{
  return {
    runtime.protocol,
    runtime.command_encoder,
    runtime.owner_core,
    runtime.steering_target,
    runtime.drive_lift_group,
    runtime.fork_height_controller,
    runtime.motion_acceptance_limits,
    runtime.traction_no_response,
    {runtime.operating_mode != CanOwnerOperatingMode::kParkOnlyAcceptance,
      runtime.fault_clear_settle, runtime.contactor_settle},
    runtime.operating_mode,
    runtime.ordinary_bus_error_is_terminal,
    runtime.steering_target_reached_tolerance_deg};
}

CanOwnerSendSession::CanOwnerSendSession(
  CanOwnerSendSessionConfig config,
  std::unique_ptr<OwnedCanTransport> transport,
  std::unique_ptr<MonotonicClockSource> clock)
: transport_(std::move(transport)),
  clock_(std::move(clock)),
  protocol_(config.protocol),
  owner_(config.owner),
  feedback_(config.protocol),
  command_encoder_(config.command_encoder),
  steering_target_(config.steering_target, initial_time(clock_)),
  drive_lift_(config.drive_lift, initial_time(clock_)),
  fork_height_(config.fork_height),
  motion_acceptance_limits_(config.motion_acceptance_limits),
  traction_no_response_config_(config.traction_no_response),
  minimum_motion_feedback_mps_(
    config.traction_no_response.minimum_motion_feedback_rpm *
    config.protocol.traction_speed_per_rpm_mps),
  steering_target_reached_tolerance_deg_(
    config.steering_target_reached_tolerance_deg),
  startup_config_(config.startup),
  operating_mode_(config.operating_mode),
  ordinary_bus_error_is_terminal_(config.ordinary_bus_error_is_terminal),
  startup_stage_(config.startup.enabled ?
    StartupStage::kWaitForFirstParkingGroup : StartupStage::kReady)
{
  if (!transport_ || !transport_->owns_pair()) {
    throw std::invalid_argument(
            "CAN owner send session requires one already-owned dual transport");
  }
  if (!std::isfinite(steering_target_reached_tolerance_deg_) ||
    steering_target_reached_tolerance_deg_ <= 0.0 ||
    steering_target_reached_tolerance_deg_ > 5.0)
  {
    throw std::invalid_argument("steering target tolerance is invalid");
  }
  if (traction_no_response_config_.enabled &&
    (!std::isfinite(minimum_motion_feedback_mps_) ||
    traction_no_response_config_.minimum_motion_feedback_rpm <= 1.0 ||
    traction_no_response_config_.minimum_motion_feedback_rpm >=
    config.command_encoder.minimum_nonzero_traction_demand ||
    minimum_motion_feedback_mps_ <= 0.0))
  {
    throw std::invalid_argument("minimum traction feedback threshold is invalid");
  }
  if (startup_config_.enabled &&
    (startup_config_.fault_clear_settle < std::chrono::milliseconds(300) ||
    startup_config_.contactor_settle < std::chrono::milliseconds(200)))
  {
    throw std::invalid_argument("CAN startup settling times are below the verified minimum");
  }
  if (operating_mode_ == CanOwnerOperatingMode::kParkOnlyAcceptance &&
    startup_config_.enabled)
  {
    throw std::invalid_argument("PARK-only acceptance cannot enable startup writes");
  }
  if (traction_no_response_config_.enabled &&
    (operating_mode_ != CanOwnerOperatingMode::kProduction ||
    traction_no_response_config_.motion_confirmation <= std::chrono::nanoseconds::zero() ||
    traction_no_response_config_.motion_confirmation >=
    traction_no_response_config_.recovery_timeout ||
    traction_no_response_config_.recovery_timeout <=
    std::chrono::nanoseconds::zero() ||
    traction_no_response_config_.fault_timeout <=
    traction_no_response_config_.recovery_timeout ||
    traction_no_response_config_.traction_feedback_timeout <=
    std::chrono::nanoseconds::zero() ||
    traction_no_response_config_.controller_fault_feedback_timeout <=
    std::chrono::nanoseconds::zero()))
  {
    throw std::invalid_argument("traction no-response recovery configuration is invalid");
  }
  if (operating_mode_ == CanOwnerOperatingMode::kMotionAcceptance &&
    (!startup_config_.enabled ||
    !std::isfinite(motion_acceptance_limits_.straight_speed_limit_mps) ||
    !std::isfinite(motion_acceptance_limits_.steering_limit_rad) ||
    !std::isfinite(motion_acceptance_limits_.pivot_steering_rad) ||
    !std::isfinite(motion_acceptance_limits_.pivot_wheel_speed_limit_mps) ||
    motion_acceptance_limits_.straight_speed_limit_mps <= 0.0 ||
    motion_acceptance_limits_.steering_limit_rad <= 0.0 ||
    motion_acceptance_limits_.pivot_steering_rad <=
    motion_acceptance_limits_.steering_limit_rad ||
    motion_acceptance_limits_.pivot_wheel_speed_limit_mps <= 0.0))
  {
    throw std::invalid_argument("motion acceptance limits or startup sequence are invalid");
  }
}

bool CanOwnerSendSession::set_authority(
  ControlAuthority authority, std::uint64_t epoch) noexcept
{
  if (operating_mode_ == CanOwnerOperatingMode::kParkOnlyAcceptance &&
    authority != ControlAuthority::kNone)
  {
    latch_session_fault(clock_->now());
    return false;
  }
  const bool changed = authority != authority_ || epoch != authority_epoch_;
  if (!owner_.set_authority(authority, epoch)) {
    return false;
  }
  if (changed) {
    const auto now = clock_->now();
    if (authority_ == ControlAuthority::kForkHeight && authority_epoch_ != 0U &&
      fork_state_active(fork_height_.state()))
    {
      static_cast<void>(fork_height_.cancel(authority_epoch_, now));
    }
    latest_fork_intent_.reset();
    authority_ = authority;
    authority_epoch_ = epoch;
    initial_pivot_alignment_required_ = true;
    if ((authority == ControlAuthority::kNavigation ||
      authority == ControlAuthority::kDocking) &&
      (traction_recovery_stage_ == TractionRecoveryStage::kMonitoring ||
      traction_recovery_stage_ == TractionRecoveryStage::kRecovered))
    {
      // 每个新的牵引控制权代都是独立动作。上一动作已经建立过轮速，不能
      // 永久关闭下一动作的“零轮速时仅清障、吸合一次”；失败保持和正在
      // 执行的恢复仍不可通过切换权限绕过。
      traction_recovery_stage_ = TractionRecoveryStage::kMonitoring;
      traction_was_sent_ = false;
      zero_traction_since_.reset();
      traction_recovery_due_.reset();
      recovery_verification_started_at_.reset();
      motion_response_started_at_.reset();
    }
    if (traction_recovery_stage_ ==
      TractionRecoveryStage::kVerifyRecoveredMotion &&
      authority != ControlAuthority::kNavigation &&
      authority != ControlAuthority::kDocking)
    {
      // 清障后的验证只允许牵引链完成；切换到升降不能借用该恢复许可。
      traction_recovery_stage_ = TractionRecoveryStage::kFailedHold;
      owner_.discard_active_intent();
    }
  }
  return true;
}

SubmitResult CanOwnerSendSession::submit(const IntentEnvelope & intent) noexcept
{
  if (operating_mode_ == CanOwnerOperatingMode::kParkOnlyAcceptance) {
    // 验收模式的接口只有PARK输出；任何业务意图都视为越权并永久保持停车。
    latch_session_fault(clock_->now());
    return SubmitResult::kRejectedNoAuthority;
  }
  const auto result = owner_.submit(intent, clock_->now());
  if (result == SubmitResult::kAccepted &&
    traction_recovery_stage_ ==
    TractionRecoveryStage::kWaitForFreshTractionIntent &&
    ((intent.source == IntentSource::kNavigation &&
    std::holds_alternative<BaseMotionIntent>(intent.payload)) ||
    (intent.source == IntentSource::kDocking &&
    (std::holds_alternative<BaseMotionIntent>(intent.payload) ||
    std::holds_alternative<DockingPivotIntent>(intent.payload)))))
  {
    // 恢复期间收到的旧意图已全部丢弃；只有吸合确认后的新牵引帧能重新开车。
    traction_recovery_stage_ = TractionRecoveryStage::kVerifyRecoveredMotion;
    traction_was_sent_ = false;
    recovery_verification_started_at_.reset();
    motion_response_started_at_.reset();
    zero_traction_since_.reset();
  }
  if (result == SubmitResult::kAccepted &&
    intent.source == IntentSource::kForkHeight &&
    std::holds_alternative<ForkHeightIntent>(intent.payload))
  {
    latest_fork_intent_ = intent;
  }
  return result;
}

bool CanOwnerSendSession::observe_link(const LinkSnapshot & snapshot) noexcept
{
  return owner_.observe_link(snapshot, clock_->now());
}

bool CanOwnerSendSession::observe_feedback(FeedbackChannel channel) noexcept
{
  return owner_.observe_feedback(channel, clock_->now());
}

bool CanOwnerSendSession::observe_steering_feedback(
  std::int32_t encoder_raw) noexcept
{
  const bool accepted = owner_.observe_steering_feedback(encoder_raw, clock_->now());
  if (accepted) {
    latest_steering_feedback_raw_ = encoder_raw;
  }
  return accepted;
}

bool CanOwnerSendSession::observe_controller_fault(std::uint16_t code) noexcept
{
  return owner_.observe_controller_fault(code, clock_->now());
}

bool CanOwnerSendSession::observe_fork_height(
  double height_m, std::uint64_t revision) noexcept
{
  const auto now = clock_->now();
  const bool health_ok = owner_.observe_feedback(FeedbackChannel::kForkHeight, now);
  const bool controller_ok = fork_height_.observe_height(height_m, revision, now);
  return health_ok && controller_ok;
}

bool CanOwnerSendSession::arm_feedback_monitoring() noexcept
{
  return owner_.arm_feedback_monitoring(clock_->now());
}

bool CanOwnerSendSession::report_feedback_recovery_failed(
  std::uint32_t channel_mask) noexcept
{
  return owner_.report_feedback_recovery_failed(channel_mask, clock_->now());
}

bool CanOwnerSendSession::report_protocol_fault() noexcept
{
  latch_session_fault(clock_->now());
  return false;
}

MonotonicTime CanOwnerSendSession::current_time() noexcept
{
  return clock_->now();
}

bool CanOwnerSendSession::feedback_monitoring_armed() const noexcept
{
  return owner_.feedback_monitoring_armed();
}

ForkHeightAdmission CanOwnerSendSession::effective_fork_admission(
  const CanOwnerCoreDecision & decision,
  const ForkHeightAdmission & external) const noexcept
{
  auto result = external;
  result.dual_owner_ready = result.dual_owner_ready && decision.gates.dual_owner_ready;
  result.safety_permit_fresh =
    result.safety_permit_fresh && decision.gates.safety_permit_fresh;
  result.stationary_feedback_fresh =
    result.stationary_feedback_fresh && decision.gates.stationary_feedback_fresh;
  result.stationary = result.stationary && decision.gates.stationary;
  result.controller_fault_clear = result.controller_fault_clear &&
    (decision.health.persistent_reasons & kControllerFaultActive) == 0U;
  result.hardware_health_ready = result.hardware_health_ready &&
    !decision.health.safe_hold && !owner_.core_fault_latched() &&
    !session_fault_latched_;
  result.irreversible_fault = result.irreversible_fault ||
    decision.health.persistent_reasons != 0U || owner_.core_fault_latched() ||
    session_fault_latched_;
  if (decision.arbitration.kind != DecisionKind::kForkHeight &&
    !result.irreversible_fault && fork_state_active(fork_height_.state()))
  {
    result.reversible_hold_reason = ForkHeightOperationalHoldReason::kSafetyGate;
  }
  return result;
}

void CanOwnerSendSession::latch_session_fault(MonotonicTime now) noexcept
{
  session_fault_latched_ = true;
  static_cast<void>(owner_.report_protocol_fault());
  static_cast<void>(fork_height_.report_hardware_fault(now));
}

bool CanOwnerSendSession::deliver_drive_lift_completion(
  CanOwnerSendCycleResult & result) noexcept
{
  const auto completion = drive_lift_.take_completion();
  if (!completion.has_value()) {
    return true;
  }
  result.drive_lift_completion = completion;
  const bool fork_action = completion->identity.action == DriveLiftAction::kLiftUp ||
    completion->identity.action == DriveLiftAction::kLiftDown;
  if (fork_action) {
    const bool controller_accepted = fork_height_.accept_group_completion(*completion);
    const bool should_accept =
      completion->outcome == DriveLiftGroupOutcome::kSucceeded ||
      completion->outcome == DriveLiftGroupOutcome::kAbortedBeforeAction;
    if (controller_accepted != should_accept) {
      latch_session_fault(completion->completed_at);
      return false;
    }
    return true;
  }

  const bool base_action = completion->identity.action == DriveLiftAction::kForward ||
    completion->identity.action == DriveLiftAction::kReverse;
  const bool identity_matches = active_motion_plan_.has_value() &&
    (active_motion_plan_->kind == DecisionKind::kBaseMotion ||
    active_motion_plan_->kind == DecisionKind::kDockingPivot) &&
    completion->identity.authority_epoch == active_motion_plan_->authority_epoch &&
    completion->identity.sequence == active_motion_plan_->sequence &&
    completion->identity.action == active_motion_plan_->drive_action &&
    completion->identity.demand == active_motion_plan_->traction_demand;
  if (!base_action || !identity_matches ||
    completion->outcome == DriveLiftGroupOutcome::kAbortedAfterAction ||
    completion->outcome == DriveLiftGroupOutcome::kInternalFault)
  {
    latch_session_fault(completion->completed_at);
    return false;
  }
  if (completion->outcome == DriveLiftGroupOutcome::kSucceeded) {
    active_motion_plan_->drive_lift_group_completed = true;
    // Pivot第一个完整H2牵引组已执行后不再每60 ms停车等角度。
    // 普通Nav2行驶从一开始就按连续曲率控制，不使用该等待位。
    if (active_motion_plan_->kind == DecisionKind::kDockingPivot) {
      initial_pivot_alignment_required_ = false;
    }
  }
  return true;
}

bool CanOwnerSendSession::deliver_steering_target_completion(
  CanOwnerSendCycleResult & result) noexcept
{
  const auto completion = steering_target_.take_completion();
  if (!completion.has_value()) {
    return true;
  }
  result.steering_target_completion = completion;
  const bool identity_matches = active_motion_plan_.has_value() &&
    completion->identity.authority_epoch == active_motion_plan_->authority_epoch &&
    completion->identity.sequence == active_motion_plan_->sequence &&
    completion->identity.target_raw == active_motion_plan_->steering_target_raw;
  if (!identity_matches ||
    completion->outcome == SteeringTargetOutcome::kInternalFault)
  {
    latch_session_fault(completion->completed_at);
    return false;
  }
  if (completion->outcome == SteeringTargetOutcome::kSucceeded) {
    active_motion_plan_->steering_prepared = true;
  }
  return true;
}

bool CanOwnerSendSession::should_finish_prepared_base_group(
  const std::optional<ActiveMotionPlan> & desired, MonotonicTime now) const noexcept
{
  // Nav2运输、Docking精靠和Pivot都会连续刷新sequence。H0已经执行后，必须
  // 先把同一旧sequence绑定的H2组发完；否则20 Hz Pivot会把60 ms牵引组
  // 反复换代，车辆只有转向而不能建立牵引。权限epoch变化和PARK不满足此条件。
  const bool continuous_base_action =
    active_motion_plan_.has_value() && desired.has_value() &&
    ((active_motion_plan_->kind == DecisionKind::kBaseMotion &&
    desired->kind == DecisionKind::kBaseMotion) ||
    (active_motion_plan_->kind == DecisionKind::kDockingPivot &&
    desired->kind == DecisionKind::kDockingPivot));
  return continuous_base_action &&
         active_motion_plan_->authority_epoch == desired->authority_epoch &&
         active_motion_plan_->steering_prepared &&
         (!active_motion_plan_->drive_lift_group_completed ||
         (active_motion_plan_->drive_action == desired->drive_action &&
         !steering_target_.ready_for_new_group(now)));
}

void CanOwnerSendSession::abort_steering_target_for_hold(
  MonotonicTime now, CanOwnerSendCycleResult & result) noexcept
{
  if (steering_target_.active()) {
    static_cast<void>(steering_target_.abort_for_hold(now));
  }
  static_cast<void>(deliver_steering_target_completion(result));
}

void CanOwnerSendSession::abort_drive_lift_for_hold(
  MonotonicTime now, CanOwnerSendCycleResult & result) noexcept
{
  if (drive_lift_.active()) {
    static_cast<void>(drive_lift_.abort_for_hold(now));
  }
  static_cast<void>(deliver_drive_lift_completion(result));
}

void CanOwnerSendSession::send_parking(
  const ScheduledCanFrame & scheduled,
  CanOwnerSendCycleResult & result) noexcept
{
  auto transport_result = transport_->send(scheduled.bus, scheduled.frame);
  const auto completed_at = clock_->now();
  if (asynchronous_fault_requested_.exchange(false, std::memory_order_acq_rel)) {
    latch_session_fault(completed_at);
    if (transport_result.success) {
      transport_result = {false, EDEADLK};
    }
  }
  const bool receipt_accepted = owner_.complete_parking_attempt(
    scheduled.token, scheduled.bus, scheduled.frame,
    transport_result.success, completed_at);
  result.write = OwnerSessionWriteAttempt{
    OwnerSessionWriteKind::kParking, scheduled.bus, scheduled.frame,
    scheduled.issued_at, completed_at, transport_result.success,
    transport_result.system_error, receipt_accepted};
  if (!receipt_accepted) {
    latch_session_fault(completed_at);
  } else if (startup_config_.enabled &&
    startup_stage_ == StartupStage::kWaitForFirstParkingGroup &&
    scheduled.bus == CanBusRole::kDriveLift && scheduled.frame_index == 2U &&
    scheduled.frame == build_drive_lift_group(DriveLiftAction::kStop, 0U)[2])
  {
    // 至少一个完整H2停车组已同步确认后，才允许穿插一次冷启动清障帧。
    startup_stage_ = StartupStage::kFaultClearDue;
    startup_due_ = completed_at;
  }
  if (receipt_accepted &&
    traction_recovery_stage_ == TractionRecoveryStage::kWaitForParkingGroup &&
    scheduled.bus == CanBusRole::kDriveLift && scheduled.frame_index == 2U &&
    scheduled.frame == build_drive_lift_group(DriveLiftAction::kStop, 0U)[2])
  {
    // 先完整确认一个H2停车组，再在心跳空隙发送唯一一次清障帧。
    traction_recovery_stage_ = TractionRecoveryStage::kFaultClearDue;
    traction_recovery_due_ = completed_at;
  }
}

bool CanOwnerSendSession::startup_motion_ready() const noexcept
{
  return startup_stage_ == StartupStage::kReady;
}

bool CanOwnerSendSession::startup_write_due(MonotonicTime now) const noexcept
{
  const bool stage_has_one_shot =
    startup_stage_ == StartupStage::kFaultClearDue ||
    startup_stage_ == StartupStage::kWaitForContactor;
  return startup_config_.enabled && stage_has_one_shot &&
         startup_due_.has_value() && now >= *startup_due_ &&
         !session_fault_latched_;
}

void CanOwnerSendSession::send_startup_frame(
  MonotonicTime issued_at, CanOwnerSendCycleResult & result) noexcept
{
  if (operating_mode_ == CanOwnerOperatingMode::kParkOnlyAcceptance) {
    latch_session_fault(issued_at);
    return;
  }
  if (!startup_config_.enabled || !startup_due_.has_value() ||
    issued_at < *startup_due_ || session_fault_latched_)
  {
    return;
  }

  CanFrame frame;
  OwnerSessionWriteKind kind{OwnerSessionWriteKind::kStartupFaultClear};
  if (startup_stage_ == StartupStage::kFaultClearDue) {
    frame = build_fault_clear();
  } else if (startup_stage_ == StartupStage::kWaitForContactor) {
    frame = build_contactor_close();
    kind = OwnerSessionWriteKind::kStartupContactorClose;
  } else {
    return;
  }

  auto transport_result = transport_->send(CanBusRole::kDriveLift, frame);
  const auto completed_at = clock_->now();
  if (asynchronous_fault_requested_.exchange(false, std::memory_order_acq_rel)) {
    latch_session_fault(completed_at);
    if (transport_result.success) {
      transport_result = {false, EDEADLK};
    }
  }
  const bool receipt_accepted = owner_.record_nonparking_send_result(
    CanBusRole::kDriveLift, transport_result.success, completed_at);
  result.write = OwnerSessionWriteAttempt{
    kind, CanBusRole::kDriveLift, frame, issued_at, completed_at,
    transport_result.success, transport_result.system_error, receipt_accepted};
  if (!receipt_accepted) {
    latch_session_fault(completed_at);
    return;
  }

  if (startup_stage_ == StartupStage::kFaultClearDue) {
    startup_stage_ = StartupStage::kWaitForContactor;
    startup_due_ = completed_at + startup_config_.fault_clear_settle;
  } else {
    startup_stage_ = StartupStage::kWaitForFreshFaultFeedback;
    startup_due_ = completed_at + startup_config_.contactor_settle;
  }
}

bool CanOwnerSendSession::traction_recovery_holds_motion() const noexcept
{
  switch (traction_recovery_stage_) {
    case TractionRecoveryStage::kMonitoring:
    case TractionRecoveryStage::kVerifyRecoveredMotion:
    case TractionRecoveryStage::kRecovered:
      return false;
    case TractionRecoveryStage::kWaitForParkingGroup:
    case TractionRecoveryStage::kFaultClearDue:
    case TractionRecoveryStage::kWaitForContactor:
    case TractionRecoveryStage::kWaitForFreshFaultFeedback:
    case TractionRecoveryStage::kWaitForFreshTractionIntent:
    case TractionRecoveryStage::kFailedHold:
      return true;
  }
  return true;
}

bool CanOwnerSendSession::traction_recovery_write_due(MonotonicTime now) const noexcept
{
  const bool one_shot_due =
    traction_recovery_stage_ == TractionRecoveryStage::kFaultClearDue ||
    traction_recovery_stage_ == TractionRecoveryStage::kWaitForContactor;
  return one_shot_due && traction_recovery_due_.has_value() &&
         now >= *traction_recovery_due_ && !session_fault_latched_;
}

void CanOwnerSendSession::send_traction_recovery_frame(
  MonotonicTime issued_at, CanOwnerSendCycleResult & result) noexcept
{
  if (!traction_no_response_config_.enabled ||
    !traction_recovery_due_.has_value() ||
    issued_at < *traction_recovery_due_ || session_fault_latched_)
  {
    return;
  }

  CanFrame frame;
  OwnerSessionWriteKind kind{OwnerSessionWriteKind::kTractionRecoveryFaultClear};
  if (traction_recovery_stage_ == TractionRecoveryStage::kFaultClearDue) {
    frame = build_fault_clear();
  } else if (
    traction_recovery_stage_ == TractionRecoveryStage::kWaitForContactor)
  {
    frame = build_contactor_close();
    kind = OwnerSessionWriteKind::kTractionRecoveryContactorClose;
  } else {
    return;
  }

  auto transport_result = transport_->send(CanBusRole::kDriveLift, frame);
  const auto completed_at = clock_->now();
  if (asynchronous_fault_requested_.exchange(false, std::memory_order_acq_rel)) {
    latch_session_fault(completed_at);
    if (transport_result.success) {
      transport_result = {false, EDEADLK};
    }
  }
  const bool receipt_accepted = owner_.record_nonparking_send_result(
    CanBusRole::kDriveLift, transport_result.success, completed_at);
  result.write = OwnerSessionWriteAttempt{
    kind, CanBusRole::kDriveLift, frame, issued_at, completed_at,
    transport_result.success, transport_result.system_error, receipt_accepted};
  if (!receipt_accepted) {
    latch_session_fault(completed_at);
    return;
  }
  if (!transport_result.success) {
    traction_recovery_stage_ = TractionRecoveryStage::kFailedHold;
    traction_recovery_due_.reset();
    return;
  }

  if (traction_recovery_stage_ == TractionRecoveryStage::kFaultClearDue) {
    traction_recovery_stage_ = TractionRecoveryStage::kWaitForContactor;
    traction_recovery_due_ = completed_at + startup_config_.fault_clear_settle;
  } else {
    traction_recovery_stage_ =
      TractionRecoveryStage::kWaitForFreshFaultFeedback;
    traction_recovery_due_ = completed_at + startup_config_.contactor_settle;
  }
}

bool CanOwnerSendSession::fresh_below_minimum_traction(
  MonotonicTime now) const noexcept
{
  return traction_feedback_at_.has_value() && now >= *traction_feedback_at_ &&
         now - *traction_feedback_at_ <=
         traction_no_response_config_.traction_feedback_timeout &&
         std::abs(traction_feedback_speed_mps_) < minimum_motion_feedback_mps_;
}

bool CanOwnerSendSession::steering_target_reached() const noexcept
{
  if (!active_motion_plan_.has_value() ||
    !latest_steering_feedback_raw_.has_value())
  {
    return false;
  }
  try {
    const double measured_deg = steering_raw_to_angle_deg(
      *latest_steering_feedback_raw_, protocol_);
    const double target_deg = steering_raw_to_angle_deg(
      active_motion_plan_->steering_target_raw, protocol_);
    return std::abs(measured_deg - target_deg) <=
           steering_target_reached_tolerance_deg_;
  } catch (...) {
    return false;
  }
}

void CanOwnerSendSession::evaluate_traction_no_response(
  MonotonicTime now, const CanOwnerCoreDecision & owner,
  const std::optional<ActiveMotionPlan> & desired) noexcept
{
  if (!traction_no_response_config_.enabled || !startup_motion_ready()) {
    return;
  }

  // A completed parked stop begins a new motor-start episode under the same
  // navigation goal. A failed recovery remains latched in kFailedHold.
  if (traction_recovery_stage_ == TractionRecoveryStage::kRecovered &&
    owner.arbitration.kind == DecisionKind::kPark &&
    owner.gates.stationary_feedback_fresh && owner.gates.stationary)
  {
    traction_recovery_stage_ = TractionRecoveryStage::kMonitoring;
    traction_was_sent_ = false;
    zero_traction_since_.reset();
    motion_response_started_at_.reset();
  }

  const bool traction_feedback_fresh =
    traction_feedback_at_.has_value() && now >= *traction_feedback_at_ &&
    now - *traction_feedback_at_ <=
    traction_no_response_config_.traction_feedback_timeout;
  const bool traction_requested = desired.has_value() &&
    desired->traction_demand != 0U && traction_was_sent_ &&
    ((authority_ == ControlAuthority::kNavigation &&
    owner.arbitration.kind == DecisionKind::kBaseMotion &&
    desired->kind == DecisionKind::kBaseMotion) ||
    (authority_ == ControlAuthority::kDocking &&
    ((owner.arbitration.kind == DecisionKind::kBaseMotion &&
    desired->kind == DecisionKind::kBaseMotion) ||
    (owner.arbitration.kind == DecisionKind::kDockingPivot &&
    desired->kind == DecisionKind::kDockingPivot))));
  const bool same_direction_response = traction_requested && traction_feedback_fresh &&
    ((desired->drive_action == DriveLiftAction::kForward &&
    traction_feedback_speed_mps_ >= minimum_motion_feedback_mps_) ||
    (desired->drive_action == DriveLiftAction::kReverse &&
    traction_feedback_speed_mps_ <= -minimum_motion_feedback_mps_));
  if (!same_direction_response) {
    motion_response_started_at_.reset();
  } else if (!motion_response_started_at_.has_value()) {
    motion_response_started_at_ = traction_feedback_at_;
  }
  // Confirm from successive physical CAN receptions. A single reverse recoil
  // or an unchanged cached sample cannot establish sustained driven motion.
  const bool motion_confirmed = motion_response_started_at_.has_value() &&
    traction_feedback_at_.has_value() &&
    *traction_feedback_at_ - *motion_response_started_at_ >=
    traction_no_response_config_.motion_confirmation;

  if (traction_recovery_stage_ == TractionRecoveryStage::kVerifyRecoveredMotion) {
    if (!traction_requested || owner.health.safe_hold) {
      // An obstacle/planning PARK pauses the existing attempt. Charge the
      // verification timeout only while traction is actually requested.
      if (recovery_verification_started_at_.has_value()) {
        recovery_verification_started_at_ = now;
      }
      return;
    }
    if (motion_confirmed && recovery_verification_started_at_.has_value() &&
      *motion_response_started_at_ >= *recovery_verification_started_at_)
    {
      traction_recovery_stage_ = TractionRecoveryStage::kRecovered;
      recovery_verification_started_at_.reset();
      zero_traction_since_.reset();
      return;
    }
    if (recovery_verification_started_at_.has_value() &&
      now >= *recovery_verification_started_at_ &&
      now - *recovery_verification_started_at_ >=
      traction_no_response_config_.fault_timeout)
    {
      traction_recovery_stage_ = TractionRecoveryStage::kFailedHold;
      owner_.discard_active_intent();
    }
    return;
  }

  if (traction_recovery_stage_ != TractionRecoveryStage::kMonitoring) {
    return;
  }
  if (motion_confirmed) {
    traction_recovery_stage_ = TractionRecoveryStage::kRecovered;
    zero_traction_since_.reset();
    return;
  }
  const bool controller_fault_fresh =
    controller_fault_feedback_at_.has_value() &&
    now >= *controller_fault_feedback_at_ &&
    now - *controller_fault_feedback_at_ <=
    traction_no_response_config_.controller_fault_feedback_timeout &&
    controller_fault_code_ == 0U;
  if (!traction_requested || owner.health.safe_hold ||
    !controller_fault_fresh || !fresh_below_minimum_traction(now))
  {
    zero_traction_since_.reset();
    return;
  }
  if (!zero_traction_since_.has_value()) {
    zero_traction_since_ = now;
    return;
  }
  if (now >= *zero_traction_since_ &&
    now - *zero_traction_since_ >= traction_no_response_config_.recovery_timeout)
  {
    traction_recovery_stage_ = TractionRecoveryStage::kWaitForParkingGroup;
    traction_recovery_due_.reset();
    traction_was_sent_ = false;
    owner_.discard_active_intent();
  }
}

void CanOwnerSendSession::send_fork_nonzero(
  const ForkHeightCommand &, MonotonicTime issued_at,
  CanOwnerSendCycleResult & result) noexcept
{
  if (operating_mode_ == CanOwnerOperatingMode::kParkOnlyAcceptance) {
    latch_session_fault(issued_at);
    return;
  }
  const auto scheduled = drive_lift_.take_due(issued_at);
  if (!scheduled.has_value()) {
    if (drive_lift_.fault_latched()) {
      latch_session_fault(issued_at);
      static_cast<void>(deliver_drive_lift_completion(result));
    }
    return;
  }

  auto transport_result = transport_->send(scheduled->bus, scheduled->frame);
  const auto completed_at = clock_->now();
  if (asynchronous_fault_requested_.exchange(false, std::memory_order_acq_rel)) {
    latch_session_fault(completed_at);
    if (transport_result.success) {
      transport_result = {false, EDEADLK};
    }
  }
  const bool health_accepted = owner_.record_nonparking_send_result(
    scheduled->bus, transport_result.success, completed_at);
  const auto acknowledgement = drive_lift_.acknowledge_frame(
    scheduled->frame_token, scheduled->bus, scheduled->frame,
    transport_result.success, completed_at);
  const bool receipt_accepted = health_accepted &&
    acknowledgement == DriveLiftFrameAckResult::kAccepted;
  result.write = OwnerSessionWriteAttempt{
    OwnerSessionWriteKind::kForkNonzero, scheduled->bus, scheduled->frame,
    scheduled->issued_at, completed_at, transport_result.success,
    transport_result.system_error, receipt_accepted};
  if (!receipt_accepted) {
    latch_session_fault(completed_at);
  }
  static_cast<void>(deliver_drive_lift_completion(result));
}

void CanOwnerSendSession::send_steering_target(
  MonotonicTime issued_at, CanOwnerSendCycleResult & result) noexcept
{
  if (operating_mode_ == CanOwnerOperatingMode::kParkOnlyAcceptance) {
    latch_session_fault(issued_at);
    return;
  }
  const auto scheduled = steering_target_.take_due(issued_at);
  if (!scheduled.has_value()) {
    if (steering_target_.fault_latched()) {
      latch_session_fault(issued_at);
      static_cast<void>(deliver_steering_target_completion(result));
    }
    return;
  }

  auto transport_result = transport_->send(scheduled->bus, scheduled->frame);
  const auto completed_at = clock_->now();
  if (asynchronous_fault_requested_.exchange(false, std::memory_order_acq_rel)) {
    latch_session_fault(completed_at);
    if (transport_result.success) {
      transport_result = {false, EDEADLK};
    }
  }
  const bool health_accepted = owner_.record_nonparking_send_result(
    scheduled->bus, transport_result.success, completed_at);
  const auto acknowledgement = steering_target_.acknowledge_frame(
    scheduled->frame_token, scheduled->bus, scheduled->frame,
    transport_result.success, completed_at);
  const bool receipt_accepted = health_accepted &&
    acknowledgement == SteeringTargetFrameAckResult::kAccepted;
  result.write = OwnerSessionWriteAttempt{
    OwnerSessionWriteKind::kSteeringTarget, scheduled->bus, scheduled->frame,
    scheduled->issued_at, completed_at, transport_result.success,
    transport_result.system_error, receipt_accepted};
  if (!receipt_accepted) {
    latch_session_fault(completed_at);
  }
  static_cast<void>(deliver_steering_target_completion(result));
}

void CanOwnerSendSession::send_base_nonzero(
  MonotonicTime issued_at, CanOwnerSendCycleResult & result) noexcept
{
  if (operating_mode_ == CanOwnerOperatingMode::kParkOnlyAcceptance) {
    latch_session_fault(issued_at);
    return;
  }
  const auto scheduled = drive_lift_.take_due(issued_at);
  if (!scheduled.has_value()) {
    if (drive_lift_.fault_latched()) {
      latch_session_fault(issued_at);
      static_cast<void>(deliver_drive_lift_completion(result));
    }
    return;
  }

  auto transport_result = transport_->send(scheduled->bus, scheduled->frame);
  const auto completed_at = clock_->now();
  if (asynchronous_fault_requested_.exchange(false, std::memory_order_acq_rel)) {
    latch_session_fault(completed_at);
    if (transport_result.success) {
      transport_result = {false, EDEADLK};
    }
  }
  const bool health_accepted = owner_.record_nonparking_send_result(
    scheduled->bus, transport_result.success, completed_at);
  const auto acknowledgement = drive_lift_.acknowledge_frame(
    scheduled->frame_token, scheduled->bus, scheduled->frame,
    transport_result.success, completed_at);
  const bool receipt_accepted = health_accepted &&
    acknowledgement == DriveLiftFrameAckResult::kAccepted;
  result.write = OwnerSessionWriteAttempt{
    OwnerSessionWriteKind::kBaseNonzero, scheduled->bus, scheduled->frame,
    scheduled->issued_at, completed_at, transport_result.success,
    transport_result.system_error, receipt_accepted};
  if (!receipt_accepted) {
    latch_session_fault(completed_at);
  }
  static_cast<void>(deliver_drive_lift_completion(result));
}

void CanOwnerSendSession::receive_one(
  CanBusRole bus, CanOwnerSendCycleResult & result) noexcept
{
  if (result.receive_count >= result.receives.size()) {
    latch_session_fault(clock_->now());
    return;
  }

  const auto received = transport_->receive(bus);
  const auto received_at = clock_->now();
  auto & attempt = result.receives[result.receive_count++];
  attempt.polled_bus = bus;
  attempt.returned_bus = received.bus;
  attempt.kind = received.kind;
  attempt.frame = received.frame;
  attempt.error_class_mask = received.error_class_mask;
  attempt.system_error = received.system_error;
  attempt.bus_off = received.bus_off;

  const bool bus_matches = received.bus == bus;
  const bool plain_result = received.error_class_mask == 0U &&
    received.system_error == 0 && !received.bus_off;
  if (!bus_matches) {
    latch_session_fault(received_at);
    return;
  }

  switch (received.kind) {
    case TransportReceiveKind::kData: {
        if (!received.frame.has_value() || !plain_result) {
          latch_session_fault(received_at);
          return;
        }
        attempt.route_status = feedback_.observe(
          bus, *received.frame, received_at, owner_);
        if (*attempt.route_status != FeedbackRouteStatus::kAccepted) {
          if (*attempt.route_status != FeedbackRouteStatus::kIgnored) {
            latch_session_fault(received_at);
          }
          return;
        }
        const auto & accepted_snapshot = feedback_.snapshot();
        if (received.frame->id == kTractionFeedbackId &&
          accepted_snapshot.traction.has_value())
        {
          traction_feedback_at_ = received_at;
          traction_feedback_speed_mps_ =
            accepted_snapshot.traction->speed_mps;
        } else if (received.frame->id == kSteeringFeedbackId &&
          accepted_snapshot.steering.has_value())
        {
          latest_steering_feedback_raw_ =
            accepted_snapshot.steering->encoder_raw;
        } else if (received.frame->id == kFaultFeedbackId &&
          accepted_snapshot.controller_fault.has_value())
        {
          controller_fault_feedback_at_ = received_at;
          controller_fault_code_ = accepted_snapshot.controller_fault->code;
        }
        if (startup_config_.enabled &&
          startup_stage_ == StartupStage::kWaitForFreshFaultFeedback &&
          received.frame->id == kFaultFeedbackId && startup_due_.has_value() &&
          received_at >= *startup_due_)
        {
          const auto & snapshot = feedback_.snapshot();
          if (snapshot.controller_fault.has_value() &&
            snapshot.controller_fault->code == 0U)
          {
            // 只接受吸合等待完成后的新鲜0x288=0；旧缓存不能解锁运动。
            startup_stage_ = StartupStage::kReady;
            startup_due_.reset();
          }
        }
        if (traction_no_response_config_.enabled &&
          traction_recovery_stage_ ==
          TractionRecoveryStage::kWaitForFreshFaultFeedback &&
          received.frame->id == kFaultFeedbackId &&
          traction_recovery_due_.has_value() &&
          received_at >= *traction_recovery_due_ &&
          accepted_snapshot.controller_fault.has_value() &&
          accepted_snapshot.controller_fault->code == 0U)
        {
          // 只接受吸合等待完成后的新鲜0x288=0，并丢弃恢复期间缓存的牵引意图。
          traction_recovery_stage_ =
            TractionRecoveryStage::kWaitForFreshTractionIntent;
          traction_recovery_due_.reset();
          owner_.discard_active_intent();
        }
        if (received.frame->id == kForkHeightPdoId ||
          received.frame->id == kHeightResponseId)
        {
          const auto & snapshot = feedback_.snapshot();
          const bool accepted = snapshot.fork_height.has_value() &&
            fork_height_.observe_height(
            snapshot.fork_height->height_m, snapshot.revision, received_at);
          attempt.fork_height_accepted = accepted;
          if (!accepted) {
            latch_session_fault(received_at);
          }
        }
        return;
      }
    case TransportReceiveKind::kWouldBlock:
      if (received.frame.has_value() || !plain_result) {
        latch_session_fault(received_at);
      }
      return;
    case TransportReceiveKind::kError:
      if (received.frame.has_value() || received.system_error != 0 ||
        received.error_class_mask == 0U)
      {
        latch_session_fault(received_at);
        return;
      }
      if (received.bus_off) {
        if (!owner_.observe_link(
            {bus, CanLinkState::kBusOff, {}}, received_at))
        {
          latch_session_fault(received_at);
        }
      } else if (ordinary_bus_error_is_terminal_) {
        latch_session_fault(received_at);
      }
      // 普通ACK/位错误可能瞬时出现，错误类别已经保留用于诊断；
      // 配置明确其非终止时不能把一次错误升级为永久PARK。
      return;
    case TransportReceiveKind::kUnsupportedFrame:
      if (received.frame.has_value() || !plain_result) {
        latch_session_fault(received_at);
        return;
      }
      latch_session_fault(received_at);
      return;
    case TransportReceiveKind::kIoFailure:
      if (received.frame.has_value() || received.system_error == 0 ||
        received.error_class_mask != 0U || received.bus_off)
      {
        latch_session_fault(received_at);
        return;
      }
      latch_session_fault(received_at);
      return;
  }
  latch_session_fault(received_at);
}

CanOwnerSendCycleResult CanOwnerSendSession::run_once(
  const OwnerExternalGates & external,
  const ForkHeightAdmission & external_fork_admission) noexcept
{
  CanOwnerSendCycleResult result;
  if (in_run_once_.test_and_set(std::memory_order_acquire)) {
    asynchronous_fault_requested_.store(true, std::memory_order_release);
    result.session_fault_latched = true;
    return result;
  }
  RunGuard guard(in_run_once_);

  const auto cycle_started_at = clock_->now();
  if (asynchronous_fault_requested_.exchange(false, std::memory_order_acq_rel)) {
    latch_session_fault(cycle_started_at);
  }

  auto effective_external = external;
  if (!transport_->owns_pair()) {
    latch_session_fault(cycle_started_at);
    effective_external.dual_owner_ready = false;
  } else {
    // The fixed H0-then-H2 order is deterministic, and one nonblocking read per
    // bus bounds receive work so a flood cannot starve the one allowed write.
    receive_one(CanBusRole::kSteering, result);
    receive_one(CanBusRole::kDriveLift, result);
  }
  const auto now = clock_->now();
  if (traction_recovery_holds_motion()) {
    // 内部恢复保持不伪造外部安全位；只丢当前意图并让原PARK调度器工作。
    owner_.discard_active_intent();
  }
  // While the one-shot startup writes are still pending, restrict the core to
  // the drive/lift bus. The cold-start steering keepalive shares the single
  // per-cycle write slot and must never starve the fault-clear/contactor-close
  // sequence; once startup completes, the keepalive resumes and the first
  // measured steering angle arms the H0 target group.
  const bool startup_writes_pending =
    startup_config_.enabled && !startup_motion_ready();
  result.owner = startup_writes_pending ?
    owner_.step(effective_external, now, CanBusRole::kDriveLift, false) :
    owner_.step(effective_external, now);
  const auto refresh_owner =
    [&](std::optional<CanBusRole> bus, bool force) {
      // A second policy evaluation may be needed after the fork controller
      // changes state. It must not hide a frame already issued by the first
      // evaluation; that frame still has one outstanding synchronous receipt.
      const auto already_issued = result.owner.parking_frame;
      result.owner = owner_.step(effective_external, now, bus, force);
      if (!result.owner.parking_frame.has_value() && already_issued.has_value()) {
        result.owner.parking_frame = already_issued;
      }
    };
  std::optional<ActiveMotionPlan> desired_motion_plan;
  bool zero_motion_parking = false;
  if (result.owner.arbitration.kind == DecisionKind::kBaseMotion) {
    const auto * intent = std::get_if<BaseMotionIntent>(
      &result.owner.arbitration.payload);
    if (intent == nullptr ||
      (operating_mode_ == CanOwnerOperatingMode::kMotionAcceptance &&
      (intent->angular_z_rad_s != 0.0 ||
      std::abs(intent->linear_x_mps) >
      motion_acceptance_limits_.straight_speed_limit_mps)))
    {
      latch_session_fault(now);
    } else {
      result.encoded_base_motion = command_encoder_.encode_base_motion(*intent);
      if (result.encoded_base_motion->status == CommandEncodingStatus::kEncoded &&
        result.encoded_base_motion->steering_target_raw.has_value())
      {
        desired_motion_plan = ActiveMotionPlan{
          DecisionKind::kBaseMotion,
          result.owner.arbitration.authority_epoch,
          result.owner.arbitration.sequence,
          *result.encoded_base_motion->steering_target_raw,
          result.encoded_base_motion->drive_action,
          result.encoded_base_motion->traction_demand,
          false,
          false};
      } else if (
        result.encoded_base_motion->status == CommandEncodingStatus::kParkRequested)
      {
        zero_motion_parking = true;
      } else {
        latch_session_fault(now);
      }
    }
  } else if (result.owner.arbitration.kind == DecisionKind::kSteeringPreparation) {
    const auto * intent = std::get_if<SteeringPreparationIntent>(
      &result.owner.arbitration.payload);
    if (intent == nullptr ||
      (operating_mode_ == CanOwnerOperatingMode::kMotionAcceptance &&
      std::abs(intent->target_angle_rad) >
      motion_acceptance_limits_.steering_limit_rad &&
      std::abs(std::abs(intent->target_angle_rad) -
      motion_acceptance_limits_.pivot_steering_rad) > 1.0e-9))
    {
      latch_session_fault(now);
    } else {
      result.encoded_steering_preparation =
        command_encoder_.encode_steering_preparation(*intent);
      if (result.encoded_steering_preparation->status ==
        CommandEncodingStatus::kEncoded &&
        result.encoded_steering_preparation->steering_target_raw.has_value())
      {
        desired_motion_plan = ActiveMotionPlan{
          DecisionKind::kSteeringPreparation,
          result.owner.arbitration.authority_epoch,
          result.owner.arbitration.sequence,
          *result.encoded_steering_preparation->steering_target_raw,
          DriveLiftAction::kStop,
          0U,
          false,
          false};
      } else {
        latch_session_fault(now);
      }
    }
  } else if (result.owner.arbitration.kind == DecisionKind::kDockingPivot) {
    const auto * intent = std::get_if<DockingPivotIntent>(
      &result.owner.arbitration.payload);
    if (intent == nullptr) {
      latch_session_fault(now);
    } else {
      result.encoded_docking_pivot = command_encoder_.encode_docking_pivot(*intent);
      if (result.encoded_docking_pivot->status == CommandEncodingStatus::kEncoded &&
        (operating_mode_ != CanOwnerOperatingMode::kMotionAcceptance ||
        std::abs(result.encoded_docking_pivot->encoded_wheel_speed_mps) <=
        motion_acceptance_limits_.pivot_wheel_speed_limit_mps) &&
        result.encoded_docking_pivot->steering_target_raw.has_value())
      {
        desired_motion_plan = ActiveMotionPlan{
          DecisionKind::kDockingPivot,
          result.owner.arbitration.authority_epoch,
          result.owner.arbitration.sequence,
          *result.encoded_docking_pivot->steering_target_raw,
          result.encoded_docking_pivot->drive_action,
          result.encoded_docking_pivot->traction_demand,
          false,
          false};
      } else {
        latch_session_fault(now);
      }
    }
  }

  evaluate_traction_no_response(now, result.owner, desired_motion_plan);
  if (traction_recovery_holds_motion()) {
    desired_motion_plan.reset();
    zero_motion_parking = false;
    owner_.discard_active_intent();
    const auto already_issued_parking = result.owner.parking_frame;
    result.owner = owner_.step(effective_external, now);
    if (!result.owner.parking_frame.has_value() &&
      already_issued_parking.has_value())
    {
      // 同一周期的第二次策略求值不能丢掉已经取得同步回执令牌的PARK帧。
      result.owner.parking_frame = already_issued_parking;
    }
  }

  if (zero_motion_parking && !zero_motion_parking_) {
    force_zero_parking_drive_lift_ = true;
    force_zero_parking_steering_ = true;
  } else if (!zero_motion_parking) {
    force_zero_parking_drive_lift_ = false;
    force_zero_parking_steering_ = false;
  }
  zero_motion_parking_ = zero_motion_parking;

  if (active_motion_plan_.has_value()) {
    const bool has_current_desired = desired_motion_plan.has_value() &&
      active_motion_plan_->same_identity(*desired_motion_plan);
    const bool finish_prepared_base_group =
      should_finish_prepared_base_group(desired_motion_plan, now);
    if (!has_current_desired && desired_motion_plan.has_value() &&
      !session_fault_latched_ && !owner_.core_fault_latched())
    {
      // 连续刷新控制量时，新sequence只替换尚未触碰物理总线的计划。
      // H0目标一旦完整执行，就先发送同一旧sequence绑定的一个H2组；否则
      // 连续控制流会在H0和H2之间反复换代，车辆只有转向而永远没有牵引。
      // PARK、门禁关闭和权限切换不会进入此保留条件，仍在本周期立即停车。
      if (finish_prepared_base_group) {
        // 最新意图仍由arbiter缓存，当前不可拆分事务完成后立即采用。
      } else {
        // A newer intent may replace a reserved-but-untouched group. Once any
        // physical action might have applied, finish that immutable group before
        // changing identity so bytes from two commands can never be mixed.
        if (steering_target_.active() &&
          !steering_target_.target_may_have_applied())
        {
          if (!steering_target_.abort_reserved_before_issue(now)) {
            latch_session_fault(now);
          }
          static_cast<void>(deliver_steering_target_completion(result));
        }
        if (drive_lift_.active() && !drive_lift_.action_may_have_applied()) {
          abort_drive_lift_for_hold(now, result);
        }
        if (!steering_target_.active() && !drive_lift_.active() &&
          !session_fault_latched_)
        {
          active_motion_plan_ = desired_motion_plan;
        }
      }
    } else if (!has_current_desired) {
      abort_steering_target_for_hold(now, result);
      abort_drive_lift_for_hold(now, result);
      active_motion_plan_.reset();
      initial_pivot_alignment_required_ = true;
    }
  } else if (desired_motion_plan.has_value() && !session_fault_latched_ &&
    !owner_.core_fault_latched())
  {
    // A lift group belongs to the fork controller. It must be closed before
    // the shared H2 scheduler can be rebound to a base-motion identity.
    if (drive_lift_.active()) {
      abort_drive_lift_for_hold(now, result);
    }
    if (steering_target_.active()) {
      latch_session_fault(now);
      abort_steering_target_for_hold(now, result);
    }
    if (!drive_lift_.active() && !steering_target_.active() &&
      !session_fault_latched_)
    {
      active_motion_plan_ = desired_motion_plan;
    }
  }

  auto admission = effective_fork_admission(result.owner, external_fork_admission);
  if (startup_motion_ready() &&
    result.owner.arbitration.kind == DecisionKind::kForkHeight &&
    !active_motion_plan_.has_value() && !session_fault_latched_)
  {
    const auto * fork_intent = latest_fork_intent_.has_value() ?
      std::get_if<ForkHeightIntent>(&latest_fork_intent_->payload) : nullptr;
    if (fork_intent == nullptr ||
      latest_fork_intent_->authority_epoch != result.owner.arbitration.authority_epoch ||
      latest_fork_intent_->sequence != result.owner.arbitration.sequence)
    {
      latch_session_fault(now);
    } else {
      result.fork_request = fork_height_.request(
        {fork_intent->target_height_m, fork_intent->tolerance_m,
          latest_fork_intent_->authority_epoch, latest_fork_intent_->sequence},
        admission, now);
      if (!fork_request_admitted(*result.fork_request) &&
        fork_height_.state() != ForkHeightState::kManualReviewHold)
      {
        latch_session_fault(now);
      }
    }
  } else if (fork_state_active(fork_height_.state()) &&
    !admission.irreversible_fault)
  {
    static_cast<void>(fork_height_.enter_operational_hold(
      ForkHeightOperationalHoldReason::kSafetyGate, now));
  }

  result.fork_height = fork_height_.step(admission, now);
  const bool motion_intent_eligible_before_alignment_parking =
    result.owner.motion_intent_eligible;
  const bool entering_stop =
    (last_fork_action_ == DriveLiftAction::kLiftUp ||
    last_fork_action_ == DriveLiftAction::kLiftDown) &&
    result.fork_height.action == DriveLiftAction::kStop;

  const auto pending_fork_group = fork_height_.expected_group();
  // Lift-up is prefix -> pump demand -> zero-traction STOP. If fresh height
  // reaches the target after the pump frame, only that final STOP remains.
  // Complete it at the existing frame gap, then force the complete PARK group;
  // aborting here would misclassify a normal target arrival as a partial action.
  // Synchronous write acknowledgement means no unacknowledged action is hidden
  // here. H0 parking may temporarily reserve the write slot without revoking
  // fork admission, so it must not abort the pending H2 STOP. Gate loss, stale
  // feedback, cancellation and real faults still leave the settling state.
  const bool finish_lift_stop_tail =
    !session_fault_latched_ && !owner_.core_fault_latched() &&
    result.owner.arbitration.kind == DecisionKind::kForkHeight &&
    result.fork_height.state == ForkHeightState::kSettling &&
    pending_fork_group.has_value() &&
    pending_fork_group->identity.authority_epoch == result.fork_height.authority_epoch &&
    pending_fork_group->identity.action == DriveLiftAction::kLiftUp &&
    drive_lift_.active() && !drive_lift_.fault_latched() &&
    drive_lift_.action_may_have_applied();

  if (session_fault_latched_ || owner_.core_fault_latched()) {
    abort_steering_target_for_hold(now, result);
    abort_drive_lift_for_hold(now, result);
    active_motion_plan_.reset();
    initial_pivot_alignment_required_ = true;
    refresh_owner(std::nullopt, false);
  } else if (result.owner.arbitration.kind == DecisionKind::kPark) {
    abort_steering_target_for_hold(now, result);
    abort_drive_lift_for_hold(now, result);
    active_motion_plan_.reset();
    initial_pivot_alignment_required_ = true;
  } else if (result.owner.arbitration.kind == DecisionKind::kForkHeight &&
    result.fork_height.action == DriveLiftAction::kStop)
  {
    abort_steering_target_for_hold(now, result);
    initial_pivot_alignment_required_ = true;
    if (!finish_lift_stop_tail) {
      abort_drive_lift_for_hold(now, result);
      refresh_owner(CanBusRole::kDriveLift, entering_stop);
    }
  } else if (zero_motion_parking) {
    abort_steering_target_for_hold(now, result);
    abort_drive_lift_for_hold(now, result);
    active_motion_plan_.reset();
    initial_pivot_alignment_required_ = true;
    refresh_owner(
      CanBusRole::kDriveLift, force_zero_parking_drive_lift_);
    if (result.owner.parking_frame.has_value()) {
      force_zero_parking_drive_lift_ = false;
    } else {
      refresh_owner(
        CanBusRole::kSteering, force_zero_parking_steering_);
      if (result.owner.parking_frame.has_value()) {
        force_zero_parking_steering_ = false;
      }
    }
  }

  const bool waiting_for_initial_pivot_steering =
    active_motion_plan_.has_value() &&
    active_motion_plan_->kind == DecisionKind::kDockingPivot &&
    active_motion_plan_->steering_prepared &&
    initial_pivot_alignment_required_ && !steering_target_reached();
  if (waiting_for_initial_pivot_steering &&
    motion_intent_eligible_before_alignment_parking &&
    !session_fault_latched_ && !owner_.core_fault_latched())
  {
    // 舵角未到位时H2仍发送完整PARK组；H0继续重复目标心跳，不能用静默等待。
    refresh_owner(CanBusRole::kDriveLift, false);
    // 总线调度临时借用H2 PARK时隙，不代表上层意图被拒绝；真正的非零H2
    // 仍由下方舵角到位条件约束，避免Docking把正常等待误判为动作丢失。
    result.owner.motion_intent_eligible =
      motion_intent_eligible_before_alignment_parking;
  }

  if (active_motion_plan_.has_value() &&
    (active_motion_plan_->kind == DecisionKind::kBaseMotion ||
    active_motion_plan_->kind == DecisionKind::kDockingPivot) &&
    active_motion_plan_->steering_prepared &&
    active_motion_plan_->drive_lift_group_completed &&
    steering_target_.ready_for_new_group(now) && !drive_lift_.active())
  {
    // Refresh H0 only when its own period is due. Between H0 updates the
    // prepared steering identity continues its independent 60 ms H2 stream.
    active_motion_plan_->steering_prepared = false;
    active_motion_plan_->drive_lift_group_completed = false;
  }

  if (result.owner.parking_frame.has_value()) {
    send_parking(*result.owner.parking_frame, result);
  } else if (traction_recovery_write_due(now)) {
    // PARK帧始终优先；清障/吸合各一次，只能占用两次停车心跳空隙。
    send_traction_recovery_frame(now, result);
  } else if (startup_write_due(now)) {
    // 两个H2启动单次帧在停车空隙优先发送；等待300/200 ms期间不能阻塞
    // 独立H0转向周期，也不能占用尚未到期的写时隙。
    send_startup_frame(now, result);
  } else if (finish_lift_stop_tail) {
    // This existing immutable group can emit only its zero-traction tail;
    // never request another group or issue another nonzero pump frame.
    send_fork_nonzero(result.fork_height, now, result);
  } else if (!session_fault_latched_ &&
    result.owner.arbitration.kind == DecisionKind::kForkHeight &&
    result.owner.motion_intent_eligible &&
    (result.fork_height.action == DriveLiftAction::kLiftUp ||
    result.fork_height.action == DriveLiftAction::kLiftDown))
  {
    if (!drive_lift_.active()) {
      const DriveLiftCommandIdentity identity{
        result.fork_height.authority_epoch, result.fork_height.sequence,
        result.fork_height.action, result.fork_height.demand};
      const auto receipt = drive_lift_.request(identity, now);
      if ((receipt.result != DriveLiftGroupRequestResult::kAccepted &&
        receipt.result != DriveLiftGroupRequestResult::kIdempotent) ||
        !receipt.binding.has_value() ||
        !fork_height_.bind_expected_group(*receipt.binding, now))
      {
        latch_session_fault(now);
        abort_drive_lift_for_hold(now, result);
      }
    } else {
      const auto expected = fork_height_.expected_group();
      if (!expected.has_value() ||
        expected->identity.authority_epoch != result.fork_height.authority_epoch ||
        expected->identity.action != result.fork_height.action ||
        expected->identity.demand != result.fork_height.demand)
      {
        latch_session_fault(now);
        abort_drive_lift_for_hold(now, result);
      }
    }
    if (!session_fault_latched_) {
      send_fork_nonzero(result.fork_height, now, result);
    }
  } else if (!session_fault_latched_ && active_motion_plan_.has_value() &&
    result.owner.motion_intent_eligible &&
    (startup_motion_ready() ||
    active_motion_plan_->kind == DecisionKind::kSteeringPreparation))
  {
    const bool plan_is_current = desired_motion_plan.has_value() &&
      active_motion_plan_->same_identity(*desired_motion_plan);
    const bool may_finish_prepared_base_group =
      should_finish_prepared_base_group(desired_motion_plan, now);
    const bool h0_may_start =
      active_motion_plan_->kind == DecisionKind::kSteeringPreparation ||
      !active_motion_plan_->steering_prepared ||
      active_motion_plan_->drive_lift_group_completed ||
      (active_motion_plan_->kind == DecisionKind::kDockingPivot &&
      initial_pivot_alignment_required_ && !steering_target_reached());
    if (plan_is_current && steering_target_.ready_for_new_group(now) && h0_may_start) {
      const SteeringTargetIdentity identity{
        active_motion_plan_->authority_epoch,
        active_motion_plan_->sequence,
        active_motion_plan_->steering_target_raw};
      const auto receipt = steering_target_.request(identity, now);
      if ((receipt.result != SteeringTargetRequestResult::kAccepted &&
        receipt.result != SteeringTargetRequestResult::kIdempotent) ||
        !receipt.binding.has_value() ||
        !(receipt.binding->identity == identity))
      {
        latch_session_fault(now);
        abort_steering_target_for_hold(now, result);
        abort_drive_lift_for_hold(now, result);
      }
    }

    if (!session_fault_latched_ &&
      (plan_is_current || may_finish_prepared_base_group) &&
      (active_motion_plan_->kind == DecisionKind::kBaseMotion ||
      active_motion_plan_->kind == DecisionKind::kDockingPivot) &&
      active_motion_plan_->steering_prepared &&
      (active_motion_plan_->kind != DecisionKind::kDockingPivot ||
      !initial_pivot_alignment_required_ || steering_target_reached()) &&
      drive_lift_.ready_for_new_group(now))
    {
      const DriveLiftCommandIdentity identity{
        active_motion_plan_->authority_epoch,
        active_motion_plan_->sequence,
        active_motion_plan_->drive_action,
        active_motion_plan_->traction_demand};
      const auto receipt = drive_lift_.request(identity, now);
      if ((receipt.result != DriveLiftGroupRequestResult::kAccepted &&
        receipt.result != DriveLiftGroupRequestResult::kIdempotent) ||
        !receipt.binding.has_value() ||
        !(receipt.binding->identity == identity))
      {
        latch_session_fault(now);
        abort_steering_target_for_hold(now, result);
        abort_drive_lift_for_hold(now, result);
      } else {
        active_motion_plan_->drive_lift_group_completed = false;
      }
    }

    if (!session_fault_latched_ && steering_target_.active()) {
      send_steering_target(now, result);
    }
    if (!session_fault_latched_ && !result.write.has_value() &&
      (active_motion_plan_->kind == DecisionKind::kBaseMotion ||
      active_motion_plan_->kind == DecisionKind::kDockingPivot) &&
      active_motion_plan_->steering_prepared &&
      (active_motion_plan_->kind != DecisionKind::kDockingPivot ||
      !initial_pivot_alignment_required_ || steering_target_reached()) &&
      drive_lift_.active())
    {
      send_base_nonzero(now, result);
    }
  }

  result.fork_height = fork_height_.step(
    effective_fork_admission(result.owner, external_fork_admission),
    clock_->now());
  if (result.write.has_value() &&
    is_periodic_heartbeat_write(result.write->kind) &&
    result.write->transport_success && result.write->receipt_accepted)
  {
    switch (result.write->bus) {
      case CanBusRole::kDriveLift:
        successful_heartbeat_write_at_[0U] = result.write->completed_at;
        break;
      case CanBusRole::kSteering:
        successful_heartbeat_write_at_[1U] = result.write->completed_at;
        break;
      default:
        latch_session_fault(result.write->completed_at);
        break;
    }
  }
  if (result.write.has_value() &&
    result.write->kind == OwnerSessionWriteKind::kBaseNonzero &&
    result.write->frame.id == kDriveCommandId &&
    result.write->transport_success && result.write->receipt_accepted)
  {
    traction_was_sent_ = authority_ == ControlAuthority::kNavigation ||
      authority_ == ControlAuthority::kDocking;
    if (traction_recovery_stage_ ==
      TractionRecoveryStage::kVerifyRecoveredMotion &&
      !recovery_verification_started_at_.has_value())
    {
      recovery_verification_started_at_ = result.write->completed_at;
    }
  }
  result.successful_heartbeat_write_at = successful_heartbeat_write_at_;
  result.feedback = feedback_.snapshot();
  // Preserve the stop edge until the tail completes so PARK starts on the very
  // next owner cycle rather than waiting for the periodic parking deadline.
  last_fork_action_ = finish_lift_stop_tail ?
    DriveLiftAction::kLiftUp : result.fork_height.action;
  result.session_fault_latched = session_fault_latched_;
  result.process_should_exit = false;
  return result;
}

bool CanOwnerSendSession::session_fault_latched() const noexcept
{
  return session_fault_latched_;
}

}  // namespace tjy_forklift_hardware
