#include "tjy_forklift_hardware/can_owner_core.hpp"

#include <stdexcept>

namespace tjy_forklift_hardware
{

CanOwnerCore::CanOwnerCore(CanOwnerCoreConfig config)
: config_(config), arbiter_(config.arbiter), health_(config.health),
  parking_(std::in_place, config.parking, MonotonicTime{})
{
  if (config_.steering_hold_min_raw > config_.steering_hold_max_raw) {
    throw std::invalid_argument("steering hold raw range is reversed");
  }
  // Cold start: the steering controller answers 0x18F telemetry only while
  // the 1 M bus carries the 080# keepalive, so the steering stream starts as
  // that bare keepalive. Without it the controller would stay silent and the
  // H0 target group could never arm with a measured angle.
  parking_->set_steering_bootstrap(true);
}

bool CanOwnerCore::set_authority(
  ControlAuthority authority, std::uint64_t epoch) noexcept
{
  return arbiter_.set_authority(authority, epoch);
}

SubmitResult CanOwnerCore::submit(
  const IntentEnvelope & intent, MonotonicTime received_at) noexcept
{
  return arbiter_.submit(intent, received_at);
}

bool CanOwnerCore::observe_link(
  const LinkSnapshot & snapshot, MonotonicTime now) noexcept
{
  return health_.observe_link(snapshot, now);
}

bool CanOwnerCore::observe_feedback(
  FeedbackChannel channel, MonotonicTime now) noexcept
{
  if (channel == FeedbackChannel::kSteering) {
    // The H0 parking target must be the measured wheel angle, not a guessed
    // center. Steering feedback therefore enters through the raw-value API.
    core_fault_latched_ = true;
    return false;
  }
  return health_.observe_feedback(channel, now);
}

bool CanOwnerCore::observe_steering_feedback(
  std::int32_t encoder_raw, MonotonicTime now) noexcept
{
  if (encoder_raw < config_.steering_hold_min_raw ||
    encoder_raw > config_.steering_hold_max_raw)
  {
    core_fault_latched_ = true;
    return false;
  }
  if (!health_.observe_feedback(FeedbackChannel::kSteering, now)) {
    core_fault_latched_ = true;
    return false;
  }

  // H2停车流必须能在冷启动时先建立；H0仍只允许使用本次收到的实测角度，
  // 绝不能把配置零位或占位值当作当前转向角发送到车辆。
  parking_->set_steering_hold_raw(encoder_raw);
  steering_hold_valid_ = true;
  // First measured angle received: the keepalive bootstrap has done its job,
  // so the steering stream returns to the framed H0 group (target + 080#).
  parking_->set_steering_bootstrap(false);
  return true;
}

bool CanOwnerCore::observe_controller_fault(
  std::uint16_t code, MonotonicTime now) noexcept
{
  const bool freshness_ok = health_.observe_feedback(
    FeedbackChannel::kControllerFault, now);
  const bool fault_ok = health_.report_controller_fault(code, now);
  if (!freshness_ok || !fault_ok) {
    core_fault_latched_ = true;
    return false;
  }
  return true;
}

bool CanOwnerCore::report_protocol_fault() noexcept
{
  core_fault_latched_ = true;
  return false;
}

bool CanOwnerCore::arm_feedback_monitoring(MonotonicTime now) noexcept
{
  return health_.arm_feedback_monitoring(now);
}

bool CanOwnerCore::report_feedback_recovery_failed(
  std::uint32_t channel_mask, MonotonicTime now) noexcept
{
  return health_.report_feedback_recovery_failed(channel_mask, now);
}

void CanOwnerCore::discard_active_intent() noexcept
{
  arbiter_.discard_active_intent();
}

SafetyGateInput CanOwnerCore::make_gate_input(
  const OwnerExternalGates & external, const HealthDecision & health) const noexcept
{
  SafetyGateInput input;
  input.dual_owner_ready = external.dual_owner_ready && parking_.has_value();
  input.safety_permit_fresh = external.safety_permit_fresh;
  input.stationary_feedback_fresh = external.stationary_feedback_fresh;
  input.stationary = external.stationary;
  input.owner_core_fault = core_fault_latched_;
  input.external_hard_hold_mask = external.hard_hold_mask;
  input.external_gate_revision = external.gate_revision;
  input.hardware_health = health;
  return input;
}

CanOwnerCoreDecision CanOwnerCore::step(
  const OwnerExternalGates & external, MonotonicTime now,
  std::optional<CanBusRole> parking_bus_override,
  bool force_parking_override) noexcept
{
  if (parking_.has_value() && parking_->internal_fault_latched()) {
    core_fault_latched_ = true;
  }
  auto health = health_.evaluate(now);
  auto gate_decision = gate_aggregator_.aggregate(make_gate_input(external, health));
  constexpr std::uint32_t kH2InitializationOnlyHolds =
    kFeedbackNotArmed | kFeedbackStale;
  // 独立H0转向只绕过“H2尚未完成初始化/反馈尚未齐全”。BUS-OFF、任一路
  // 发送失败、控制器故障、owner故障及外部安全hold仍全部禁止转向输出。
  gate_decision.gates.steering_preparation_permitted =
    external.dual_owner_ready && external.safety_permit_fresh &&
    external.stationary_feedback_fresh && external.stationary &&
    external.hard_hold_mask == 0U && !core_fault_latched_ &&
    health.persistent_reasons == 0U &&
    (health.transient_reasons & ~kH2InitializationOnlyHolds) == 0U;
  auto arbitration = arbiter_.evaluate(gate_decision.gates, now);

  if (last_decision_kind_.has_value() &&
    *last_decision_kind_ != DecisionKind::kPark &&
    arbitration.kind == DecisionKind::kPark)
  {
    // A hold must not wait for a pre-motion heartbeat deadline. Force both
    // buses to restart complete parking groups as soon as any outstanding
    // synchronous receipt has been closed.
    force_drive_lift_parking_ = true;
    force_steering_parking_ = true;
  }
  last_decision_kind_ = arbitration.kind;
  if (force_parking_override) {
    if (!parking_bus_override.has_value()) {
      core_fault_latched_ = true;
    } else if (*parking_bus_override == CanBusRole::kDriveLift) {
      force_drive_lift_parking_ = true;
    } else if (*parking_bus_override == CanBusRole::kSteering) {
      force_steering_parking_ = true;
    } else {
      core_fault_latched_ = true;
    }
  }

  std::optional<ScheduledCanFrame> frame;
  if (gate_decision.gates.dual_owner_ready && parking_.has_value() &&
    !outstanding_parking_frame_.has_value())
  {
    if (force_drive_lift_parking_) {
      if (parking_->force_group_due(CanBusRole::kDriveLift, now)) {
        force_drive_lift_parking_ = false;
      } else {
        core_fault_latched_ = true;
      }
    }
    if (force_steering_parking_ && steering_hold_valid_) {
      if (parking_->force_group_due(CanBusRole::kSteering, now)) {
        force_steering_parking_ = false;
      } else {
        core_fault_latched_ = true;
      }
    }
    if (parking_bus_override.has_value()) {
      if (*parking_bus_override != CanBusRole::kSteering || steering_hold_valid_) {
        frame = parking_->take_due_for_bus(*parking_bus_override, now);
      }
    } else if (parking_->group_in_progress(CanBusRole::kDriveLift)) {
      // Finish a stop group before the same H2 bus can be transferred to a
      // nonzero scheduler. A prefix or zero-action middle frame must never be
      // stranded and later mixed with another group's action bytes.
      frame = parking_->take_due_for_bus(CanBusRole::kDriveLift, now);
    } else if (steering_hold_valid_ &&
      parking_->group_in_progress(CanBusRole::kSteering))
    {
      frame = parking_->take_due_for_bus(CanBusRole::kSteering, now);
    } else if (arbitration.kind == DecisionKind::kPark) {
      // 冷启动时先持续建立H2停车组，同时转向总线以080#保活帧引导：转向
      // 控制器只有持续收到1M总线上的保活帧才回报0x18F（2026-10-27实车
      // 验证：591个保活帧→591个遥测帧，1:1）。拿到新鲜0x18F后调度器才
      // 竞争H0时隙，从而既不阻塞停车，也不猜测转向保持目标。
      if (steering_hold_valid_) {
        frame = parking_->take_due(now);
      } else {
        frame = parking_->take_due_for_bus(CanBusRole::kDriveLift, now);
        if (!frame.has_value()) {
          // Drive/lift group idle until its next period: keep the steering
          // bus alive so the controller starts reporting 0x18F.
          frame = parking_->take_due_for_bus(CanBusRole::kSteering, now);
        }
      }
    } else if (arbitration.kind == DecisionKind::kForkHeight) {
      // H2 may be owned by a reviewed lift group, but H0 must keep holding the
      // latest measured steering angle for the entire lift operation.
      if (steering_hold_valid_) {
        frame = parking_->take_due_for_bus(CanBusRole::kSteering, now);
      }
    } else if (arbitration.kind == DecisionKind::kSteeringPreparation) {
      // Until the H0 target scheduler is integrated, keep H2 explicitly
      // parked. The future send session fails closed rather than treating this
      // as permission to omit the drive/lift heartbeat.
      frame = parking_->take_due_for_bus(CanBusRole::kDriveLift, now);
    }
    if (frame.has_value()) {
      outstanding_parking_frame_ = frame;
    } else if (parking_->internal_fault_latched()) {
      core_fault_latched_ = true;
      gate_decision = gate_aggregator_.aggregate(make_gate_input(external, health));
      arbitration = arbiter_.evaluate(gate_decision.gates, now);
    }
  }

  const bool steering_preparation =
    arbitration.kind == DecisionKind::kSteeringPreparation;
  // A steering-preparation arbitration stays motion-eligible even when the
  // parking evaluation is bus-restricted: the send session restricts the core
  // to drive/lift while one-shot startup writes are pending so the cold-start
  // steering keepalive can never starve them. A commanded H0 target carries
  // the intent's own angle (never a guessed hold value), so this exemption
  // cannot move the vehicle on its own; every other gate, including an
  // in-flight parking group, still applies.
  const bool motion_eligible =
    arbitration.kind != DecisionKind::kPark &&
    (!parking_bus_override.has_value() || steering_preparation) &&
    !outstanding_parking_frame_.has_value() && parking_.has_value() &&
    (steering_preparation || steering_hold_valid_) &&
    !parking_->group_in_progress(CanBusRole::kDriveLift) &&
    !parking_->group_in_progress(CanBusRole::kSteering) &&
    !core_fault_latched_;
  return {
    arbitration,
    health,
    gate_decision.gates,
    frame,
    motion_eligible,
    false};
}

bool CanOwnerCore::complete_parking_attempt(
  std::uint64_t token, CanBusRole written_bus,
  const CanFrame & written_frame, bool success,
  MonotonicTime completed_at) noexcept
{
  if (!outstanding_parking_frame_.has_value() ||
    outstanding_parking_frame_->token != token || !parking_.has_value() ||
    outstanding_parking_frame_->bus != written_bus ||
    !(outstanding_parking_frame_->frame == written_frame))
  {
    core_fault_latched_ = true;
    if (outstanding_parking_frame_.has_value() && parking_.has_value()) {
      health_.record_send_result(
        outstanding_parking_frame_->bus, false, completed_at);
      if (parking_->acknowledge_failed(
          outstanding_parking_frame_->token, completed_at))
      {
        outstanding_parking_frame_.reset();
      }
    }
    return false;
  }

  const auto bus = outstanding_parking_frame_->bus;
  const bool health_ok = health_.record_send_result(bus, success, completed_at);
  const bool scheduler_ok = success ?
    parking_->acknowledge_sent(token, completed_at) :
    parking_->acknowledge_failed(token, completed_at);
  if (!health_ok || !scheduler_ok) {
    core_fault_latched_ = true;
    return false;
  }
  outstanding_parking_frame_.reset();
  return true;
}

bool CanOwnerCore::record_nonparking_send_result(
  CanBusRole bus, bool success, MonotonicTime completed_at) noexcept
{
  if (!health_.record_send_result(bus, success, completed_at)) {
    core_fault_latched_ = true;
    return false;
  }
  return true;
}

bool CanOwnerCore::parking_armed() const noexcept
{
  return parking_.has_value() && steering_hold_valid_;
}

bool CanOwnerCore::feedback_monitoring_armed() const noexcept
{
  return health_.feedback_armed();
}

bool CanOwnerCore::core_fault_latched() const noexcept
{
  return core_fault_latched_;
}

}  // namespace tjy_forklift_hardware
