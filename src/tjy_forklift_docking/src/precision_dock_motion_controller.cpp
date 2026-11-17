#include "tjy_forklift_docking/precision_dock_motion_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace tjy_forklift_docking
{
namespace
{

using Action = tjy_forklift_interfaces::action::PrecisionDock;
using Feedback = tjy_forklift_interfaces::msg::HardwareFeedback;
using Intent = tjy_forklift_interfaces::msg::VehicleIntent;
using Duration = std::chrono::steady_clock::duration;

Duration seconds(double value)
{
  if (!std::isfinite(value) || value <= 0.0) {
    throw std::invalid_argument("precision motion duration must be finite and positive");
  }
  return std::chrono::duration_cast<Duration>(std::chrono::duration<double>(value));
}

bool positive(double value) noexcept
{
  return std::isfinite(value) && value > 0.0;
}

bool valid_maneuver(std::uint8_t maneuver) noexcept
{
  return maneuver == Action::Goal::MANEUVER_APPROACH ||
         maneuver == Action::Goal::MANEUVER_INSERT ||
         maneuver == Action::Goal::MANEUVER_WITHDRAW;
}

bool valid_station(const std::string & station) noexcept
{
  return station == "station_1" || station == "station_2" || station == "station_3";
}

}  // namespace

PrecisionDockMotionConfig make_precision_dock_motion_config(
  const tjy_forklift_config::VehicleConfiguration & vehicle,
  const tjy_forklift_config::MissionConfiguration & mission,
  const tjy_forklift_sensors::SensorConfiguration & sensors)
{
  if (!sensors.d435i.precision_observation.desired_face_longitudinal_m.has_value()) {
    throw std::invalid_argument("D435i desired pallet-face longitudinal target is missing");
  }
  return {
    vehicle.base_frame,
    sensors.d435i.precision_observation.expected_frame_id,
    seconds(vehicle.can.intent_timeout_s),
    seconds(vehicle.can.safety_gate_timeout_s),
    seconds(sensors.d435i.precision_observation.source_timeout_s),
    seconds(std::min(
        vehicle.can.feedback_timeout_s.at(2), vehicle.can.feedback_timeout_s.at(3))),
    seconds(mission.docking_runtime.precision_action_timeout_s),
    seconds(mission.docking_runtime.precision_intent_publish_period_s),
    vehicle.motion.effective_wheelbase_m,
    vehicle.motion.precision_speed_min_mps,
    vehicle.motion.precision_speed_max_mps,
    vehicle.motion.pickup_outside_speed_max_mps,
    vehicle.motion.withdrawal_speed_max_mps,
    vehicle.motion.transfer_acceleration_mps2,
    mission.docking_runtime.precision_longitudinal_tolerance_m,
    mission.docking_runtime.precision_longitudinal_gain,
    mission.acceptance.pickup_lateral_tolerance_m,
    mission.acceptance.pickup_heading_limit_rad,
    mission.acceptance.placement_center_tolerance_m,
    mission.acceptance.placement_yaw_tolerance_rad,
    vehicle.motion.docking_correction_steering_limit_deg *
    3.14159265358979323846 / 180.0,
    mission.acceptance.pickup_correction_max_lateral_error_m,
    mission.acceptance.pickup_correction_max_heading_error_rad,
    mission.acceptance.pickup_correction_curve_max_lateral_error_m,
    mission.acceptance.pickup_correction_recenter_heading_rad,
    mission.acceptance.pickup_correction_recenter_min_distance_m,
    mission.acceptance.pickup_arrival_axis_tolerance_m,
    mission.acceptance.pickup_correction_max_distance_m,
    mission.acceptance.pickup_correction_recovery_min_distance_m,
    mission.acceptance.pickup_correction_recovery_max_distance_m,
    mission.acceptance.pickup_correction_straight_tail_distance_m,
    mission.acceptance.pickup_correction_curve_target_offset_m,
    mission.acceptance.pickup_heading_limit_rad,
    vehicle.motion.docking_pivot_steering_deg *
    3.14159265358979323846 / 180.0,
    vehicle.motion.docking_pivot_yaw_rate_rad_s,
    *sensors.d435i.precision_observation.desired_face_longitudinal_m,
    vehicle.geometry.fork_tip_x_m,
    mission.acceptance.stable_observations,
    vehicle.motion.insertion_speed_max_mps};
}

PrecisionDockMotionController::PrecisionDockMotionController(
  PrecisionDockMotionConfig config)
: config_(std::move(config))
{
  if (config_.base_frame.empty() || config_.geometry_frame.empty() ||
    config_.owner_feedback_timeout <= Duration::zero() ||
    config_.safety_timeout <= Duration::zero() ||
    config_.geometry_timeout <= Duration::zero() ||
    config_.physical_timeout <= Duration::zero() ||
    config_.action_timeout <= Duration::zero() ||
    config_.publish_period <= Duration::zero() ||
    !positive(config_.effective_wheelbase_m) ||
    !positive(config_.speed_min_mps) || !positive(config_.speed_max_mps) ||
    !positive(config_.insertion_speed_max_mps) ||
    config_.insertion_speed_max_mps < config_.speed_min_mps ||
    config_.speed_min_mps > config_.speed_max_mps ||
    !positive(config_.pickup_speed_max_mps) ||
    config_.pickup_speed_max_mps > config_.speed_max_mps ||
    !positive(config_.withdrawal_speed_max_mps) ||
    config_.withdrawal_speed_max_mps < config_.speed_min_mps ||
    !positive(config_.transfer_acceleration_mps2) ||
    !positive(config_.longitudinal_tolerance_m) ||
    !positive(config_.longitudinal_gain) ||
    !positive(config_.pickup_lateral_tolerance_m) ||
    !positive(config_.pickup_heading_limit_rad) ||
    !positive(config_.placement_center_tolerance_m) ||
    !positive(config_.placement_yaw_tolerance_rad) ||
    !positive(config_.correction_steering_limit_rad) ||
    config_.correction_steering_limit_rad > 3.14159265358979323846 / 4.0 ||
    !positive(config_.correction_max_lateral_error_m) ||
    config_.correction_max_lateral_error_m < config_.pickup_lateral_tolerance_m ||
    !positive(config_.correction_max_heading_error_rad) ||
    config_.correction_max_heading_error_rad < config_.pickup_heading_limit_rad ||
    !positive(config_.correction_curve_max_lateral_error_m) ||
    config_.correction_curve_max_lateral_error_m < config_.pickup_lateral_tolerance_m ||
    config_.correction_curve_max_lateral_error_m > config_.correction_max_lateral_error_m ||
    !positive(config_.correction_recenter_heading_rad) ||
    config_.correction_recenter_heading_rad <= config_.pickup_heading_limit_rad ||
    config_.correction_recenter_heading_rad > config_.correction_max_heading_error_rad ||
    !positive(config_.correction_recenter_min_distance_m) ||
    config_.correction_recenter_min_distance_m <=
    config_.correction_straight_tail_distance_m ||
    !positive(config_.correction_recenter_target_lateral_error_m) ||
    config_.correction_recenter_target_lateral_error_m >=
    config_.correction_curve_max_lateral_error_m ||
    !positive(config_.correction_max_distance_m) ||
    !positive(config_.correction_recovery_min_distance_m) ||
    config_.correction_recovery_min_distance_m > config_.correction_recovery_max_distance_m ||
    config_.correction_recovery_max_distance_m >= config_.correction_max_distance_m ||
    !positive(config_.correction_straight_tail_distance_m) ||
    config_.correction_straight_tail_distance_m >= config_.correction_recovery_min_distance_m ||
    !positive(config_.correction_curve_target_offset_m) ||
    config_.correction_curve_target_offset_m >= config_.correction_straight_tail_distance_m ||
    !positive(config_.steering_center_tolerance_rad) ||
    !positive(config_.docking_pivot_steering_rad) ||
    !positive(config_.docking_pivot_yaw_rate_rad_s) ||
    !std::isfinite(config_.desired_face_longitudinal_m) ||
    !std::isfinite(config_.fork_tip_x_m) || config_.fork_tip_x_m >= 0.0 ||
    config_.stable_observations_required == 0U)
  {
    throw std::invalid_argument("invalid precision dock motion configuration");
  }
  snapshot_.detail = "precision motion controller inactive";
}

bool PrecisionDockMotionController::activate(TimePoint now) noexcept
{
  if (!accept_time(now) || lifecycle_active_ || fault_latched_ || manual_review_latched_) {
    return false;
  }
  lifecycle_active_ = true;
  snapshot_ = no_output(
    PrecisionMotionState::kAwaitingAuthority,
    precision_motion_issue_bit(PrecisionMotionIssue::kAuthorityUnavailable),
    "active and awaiting a token-bound docking authority");
  return true;
}

bool PrecisionDockMotionController::deactivate(TimePoint now) noexcept
{
  if (!accept_time(now) || !lifecycle_active_) {
    return false;
  }
  lifecycle_active_ = false;
  if (goal_.has_value() && irreversible_motion()) {
    enter_manual_review(
      "lifecycle ended after irreversible precision motion began",
      precision_motion_issue_bit(PrecisionMotionIssue::kManualReview));
  } else if (authority_granted_) {
    snapshot_ = emit_park(
      PrecisionMotionState::kInactive,
      precision_motion_issue_bit(PrecisionMotionIssue::kLifecycleInactive),
      "lifecycle inactive; task preserved in parking hold");
  } else {
    snapshot_ = no_output(
      PrecisionMotionState::kInactive,
      precision_motion_issue_bit(PrecisionMotionIssue::kLifecycleInactive),
      "lifecycle inactive before owner authority acknowledgement");
  }
  return true;
}

bool PrecisionDockMotionController::bind_goal(
  const Action::Goal & goal,
  PrecisionDockAuthorityBinding binding,
  TimePoint now) noexcept
{
  if (!accept_time(now) || !lifecycle_active_ || goal_.has_value() ||
    fault_latched_ || manual_review_latched_ || goal.mission_epoch == 0U ||
    goal.action_token == 0U || binding.mission_epoch != goal.mission_epoch ||
    binding.action_token != goal.action_token || binding.owner_authority_epoch == 0U ||
    binding.authority_token == 0U || !valid_maneuver(goal.maneuver) ||
    !valid_station(goal.station_id))
  {
    return false;
  }
  if ((goal.station_id == "station_1" && goal.maneuver == Action::Goal::MANEUVER_WITHDRAW) ||
    (goal.station_id != "station_1" && goal.maneuver == Action::Goal::MANEUVER_INSERT))
  {
    return false;
  }

  goal_ = goal;
  binding_ = binding;
  goal_started_at_ = now;
  owner_feedback_floor_ = owner_feedback_.has_value() ? owner_feedback_->feedback_revision : 0U;
  geometry_.reset();
  physical_.reset();
  geometry_received_at_.reset();
  physical_received_at_.reset();
  last_geometry_revision_ = 0U;
  last_decided_geometry_revision_ = 0U;
  last_physical_revision_ = 0U;
  sequence_ = 0U;
  authority_granted_ = false;
  initial_park_pending_ = true;
  motion_started_ = false;
  pickup_phase_ = PickupApproachPhase::kCurve;
  pickup_recovery_distance_m_ = 0.0;
  pickup_recovery_used_ = false;
  pickup_recenter_heading_rad_ = 0.0;
  recenter_axis_sign_ = 0.0;
  recenter_axis_confirmation_count_ = 0U;
  correction_envelope_violation_count_ = 0U;
  straight_tail_alignment_violation_count_ = 0U;
  straight_tail_alignment_confirmation_count_ = 0U;
  snapshot_ = no_output(
    PrecisionMotionState::kAwaitingAuthority,
    precision_motion_issue_bit(PrecisionMotionIssue::kAuthorityUnavailable),
    "goal bound; awaiting exact sole-owner docking authority acknowledgement");
  return true;
}

bool PrecisionDockMotionController::release_goal(
  PrecisionDockAuthorityBinding binding, TimePoint now) noexcept
{
  if (!accept_time(now) || !binding_.has_value() ||
    binding.mission_epoch != binding_->mission_epoch ||
    binding.action_token != binding_->action_token ||
    binding.owner_authority_epoch != binding_->owner_authority_epoch ||
    binding.authority_token != binding_->authority_token)
  {
    return false;
  }
  goal_.reset();
  binding_.reset();
  goal_started_at_.reset();
  geometry_.reset();
  physical_.reset();
  authority_granted_ = false;
  initial_park_pending_ = false;
  motion_started_ = false;
  pickup_phase_ = PickupApproachPhase::kCurve;
  pickup_recovery_distance_m_ = 0.0;
  pickup_recovery_used_ = false;
  pickup_recenter_heading_rad_ = 0.0;
  recenter_axis_sign_ = 0.0;
  recenter_axis_confirmation_count_ = 0U;
  correction_envelope_violation_count_ = 0U;
  straight_tail_alignment_violation_count_ = 0U;
  straight_tail_alignment_confirmation_count_ = 0U;
  snapshot_ = no_output(
    lifecycle_active_ ? PrecisionMotionState::kAwaitingAuthority :
    PrecisionMotionState::kInactive,
    precision_motion_issue_bit(PrecisionMotionIssue::kAuthorityUnavailable),
    "precision goal released; no docking authority is bound");
  return true;
}

bool PrecisionDockMotionController::observe_owner_feedback(
  const Feedback & feedback, TimePoint received_at) noexcept
{
  if (!accept_time(received_at) || feedback.header.frame_id != config_.base_frame ||
    feedback.feedback_revision == 0U || feedback.health_revision == 0U ||
    feedback.feedback_revision < last_owner_feedback_revision_)
  {
    enter_fault(
      "malformed or regressed sole-owner feedback",
      precision_motion_issue_bit(PrecisionMotionIssue::kHardwareFault));
    return false;
  }
  last_owner_feedback_revision_ = feedback.feedback_revision;
  owner_feedback_ = feedback;
  owner_received_at_ = received_at;
  if (!binding_.has_value()) {
    return true;
  }
  if (feedback.authority_ack_valid &&
    feedback.accepted_authority_epoch > binding_->owner_authority_epoch)
  {
    enter_fault(
      "sole owner advanced beyond the bound docking authority epoch",
      precision_motion_issue_bit(PrecisionMotionIssue::kIdentityFault));
    return false;
  }
  const bool exact_ack = feedback.authority_ack_valid &&
    feedback.accepted_authority == Feedback::AUTHORITY_DOCKING &&
    feedback.accepted_authority_epoch == binding_->owner_authority_epoch;
  if (exact_ack && feedback.feedback_revision > owner_feedback_floor_ &&
    owner_healthy(feedback))
  {
    authority_granted_ = true;
    return true;
  }
  if (authority_granted_) {
    // 实际插退叉位移是否已发生由三源证据模块判定；这里只撤销运动许可。
    // 不能把“发过一条意图”误当成“车辆已经发生不可逆运动”。
    authority_granted_ = false;
  }
  return exact_ack;
}

bool PrecisionDockMotionController::observe_safety_gate(
  const tjy_forklift_interfaces::msg::SafetyGate & gate,
  TimePoint received_at) noexcept
{
  if (!accept_time(received_at) || gate.header.frame_id != config_.base_frame ||
    gate.gate_revision == 0U || gate.gate_revision < last_safety_revision_)
  {
    enter_fault(
      "malformed or regressed safety gate",
      precision_motion_issue_bit(PrecisionMotionIssue::kSafetyUnavailable));
    return false;
  }
  last_safety_revision_ = gate.gate_revision;
  safety_gate_ = gate;
  safety_received_at_ = received_at;
  // 障碍保持由tick持续发送PARK；三源证据仍连续时，障碍移开后可从当前
  // 行程继续。是否需要人工复核由证据缺失/矛盾决定，而不是由障碍本身决定。
  return !fault_latched_;
}

bool PrecisionDockMotionController::observe_geometry(
  const tjy_forklift_interfaces::msg::BoundPrecisionGeometry & geometry,
  TimePoint received_at) noexcept
{
  if (!accept_time(received_at) || !goal_.has_value() ||
    goal_->maneuver != Action::Goal::MANEUVER_APPROACH ||
    !identity_matches(geometry.mission_epoch, geometry.action_token))
  {
    return false;
  }
  // Delayed/duplicate observations cannot refresh the lease or erase the newest
  // accepted sample. If no new camera frame arrives, its original lease expires.
  if (geometry.binding_revision != 0U &&
    geometry.binding_revision <= last_geometry_revision_) {
    return false;
  }
  if (!geometry.valid || geometry.header.frame_id != config_.geometry_frame ||
    geometry.binding_revision == 0U ||
    !std::isfinite(geometry.longitudinal_error_m) ||
    !std::isfinite(geometry.lateral_error_m) ||
    !std::isfinite(geometry.heading_error_rad))
  {
    geometry_.reset();
    geometry_received_at_.reset();
    recenter_axis_confirmation_count_ = 0U;
    return false;
  }
  last_geometry_revision_ = geometry.binding_revision;
  geometry_ = geometry;
  geometry_received_at_ = received_at;
  return true;
}

bool PrecisionDockMotionController::observe_physical(
  const tjy_forklift_interfaces::msg::DockingTransferStatus & physical,
  TimePoint received_at) noexcept
{
  if (!accept_time(received_at) || !goal_.has_value() ||
    !identity_matches(physical.mission_epoch, physical.action_token) ||
    physical.feedback_revision == 0U ||
    physical.feedback_revision <= last_physical_revision_ ||
    !physical.feedback_consistent)
  {
    if (goal_.has_value() && irreversible_motion()) {
      enter_manual_review(
        "invalid physical feedback during irreversible fork motion",
        precision_motion_issue_bit(PrecisionMotionIssue::kManualReview));
    }
    return false;
  }
  last_physical_revision_ = physical.feedback_revision;
  physical_ = physical;
  physical_received_at_ = received_at;
  return physical_known_and_allowed();
}

PrecisionMotionDecision PrecisionDockMotionController::tick(
  TimePoint now, bool fork_travel_evidence_ready,
  std::optional<double> remaining_travel_m) noexcept
{
  if (!accept_time(now)) {
    return snapshot_;
  }
  if (!lifecycle_active_) {
    return authority_granted_ ? emit_park(
      PrecisionMotionState::kInactive,
      precision_motion_issue_bit(PrecisionMotionIssue::kLifecycleInactive),
      "lifecycle inactive; continuous parking intent") : snapshot_;
  }
  if (fault_latched_ || manual_review_latched_) {
    return authority_granted_ ? emit_park(
      fault_latched_ ? PrecisionMotionState::kPersistentFaultHold :
      PrecisionMotionState::kManualReviewHold,
      snapshot_.issue_mask, snapshot_.detail.c_str()) : snapshot_;
  }
  if (!goal_.has_value() || !binding_.has_value()) {
    return no_output(
      PrecisionMotionState::kAwaitingAuthority,
      precision_motion_issue_bit(PrecisionMotionIssue::kAuthorityUnavailable),
      "no precision goal is bound");
  }
  if (!authority_granted_) {
    return no_output(
      PrecisionMotionState::kAwaitingAuthority,
      precision_motion_issue_bit(PrecisionMotionIssue::kAuthorityUnavailable),
      "waiting for exact sole-owner docking authority acknowledgement");
  }
  if (initial_park_pending_) {
    initial_park_pending_ = false;
    return emit_park(PrecisionMotionState::kAwaitingInputs, 0U,
      "initial park crossed the newly acknowledged authority epoch");
  }
  if (goal_->maneuver != Action::Goal::MANEUVER_APPROACH &&
    !fork_travel_evidence_ready)
  {
    // 三源任一尚未建立或正在恢复时，立即覆盖为PARK。这样D435i/轮速/
    // 控制里程计的等待态不会在旧物理帧租约内漏发插退叉运动。
    goal_started_at_ = now;
    return emit_park(
      PrecisionMotionState::kOperationalHold,
      precision_motion_issue_bit(PrecisionMotionIssue::kPhysicalUnavailable),
      "three-source fork-travel evidence is not currently ready");
  }
  if (!owner_received_at_.has_value() || now - *owner_received_at_ >=
    config_.owner_feedback_timeout || !owner_feedback_.has_value() ||
    !owner_healthy(*owner_feedback_))
  {
    // 这里的motion_started_只说明发过运动意图，不能证明货叉已经发生位移。
    // 插退叉是否越过不可重放边界只由三源证据融合器判断；本控制器遇到
    // 短时Owner反馈缺口只撤销运动许可并持续PARK，避免重复租约造成误锁。
    straight_tail_alignment_confirmation_count_ = 0U;
    authority_granted_ = false;
    recenter_axis_confirmation_count_ = 0U;
    goal_started_at_ = now;
    return emit_park(
      PrecisionMotionState::kOperationalHold,
      precision_motion_issue_bit(PrecisionMotionIssue::kAuthorityStale),
      "sole-owner feedback lease expired; task preserved");
  }
  const bool safety_fresh = safety_gate_.has_value() && safety_received_at_.has_value() &&
    now - *safety_received_at_ < config_.safety_timeout;
  if (!safety_fresh) {
    straight_tail_alignment_confirmation_count_ = 0U;
    recenter_axis_confirmation_count_ = 0U;
    goal_started_at_ = now;
    return emit_park(
      PrecisionMotionState::kOperationalHold,
      precision_motion_issue_bit(PrecisionMotionIssue::kSafetyUnavailable),
      "fresh near-field safety gate is unavailable");
  }
  if (!safety_gate_->motion_permitted || safety_gate_->hard_hold_mask != 0U) {
    straight_tail_alignment_confirmation_count_ = 0U;
    recenter_axis_confirmation_count_ = 0U;
    goal_started_at_ = now;
    return emit_park(
      PrecisionMotionState::kOperationalHold,
      precision_motion_issue_bit(PrecisionMotionIssue::kSafetyHold),
      "near-field safety requests parking hold; task preserved");
  }
  // APPROACH止于托盘外100 mm安全位，尚未跨入不可逆插叉区。此时Owner已确认
  // 牵引/转向/货叉反馈健康，且AUTHORITY_DOCKING排除了升降指令；不能再要求
  // 只有提交首个运动意图后才产生的token-bound物理状态，否则会形成启动死锁。
  // INSERT/WITHDRAW仍必须取得独立物理状态，不能用D435i替代。
  const bool physical_required =
    goal_->maneuver != Action::Goal::MANEUVER_APPROACH;
  const bool physical_fresh = physical_.has_value() && physical_received_at_.has_value() &&
    now - *physical_received_at_ < config_.physical_timeout;
  if (physical_required && (!physical_fresh || !physical_known_and_allowed())) {
    // 该状态来自同一个三源证据融合器；短时发布调度延迟只PARK等待。
    // 已发生位移后的证据丢失/矛盾会由融合器升级为人工复核，避免两套
    // 不同租约重复判断并产生0.25 s误锁。
    goal_started_at_ = now;
    return emit_park(
      PrecisionMotionState::kAwaitingInputs,
      precision_motion_issue_bit(PrecisionMotionIssue::kPhysicalUnavailable),
      "required sole-owner physical facts are unavailable or unknown");
  }

  if (goal_->maneuver == Action::Goal::MANEUVER_APPROACH) {
    const bool geometry_fresh = geometry_.has_value() && geometry_received_at_.has_value() &&
      now - *geometry_received_at_ < config_.geometry_timeout;
    if (!geometry_fresh) {
      straight_tail_alignment_confirmation_count_ = 0U;
      recenter_axis_confirmation_count_ = 0U;
      goal_started_at_ = now;
      return emit_park(
        PrecisionMotionState::kAwaitingInputs,
        precision_motion_issue_bit(PrecisionMotionIssue::kGeometryUnavailable),
        "fresh identity-bound precision geometry is unavailable");
    }
  }

  // 60秒只约束“输入完整且Safety持续允许”的实际动作时间。障碍等待、
  // 生命周期启动和传感器首帧等待不会消耗该看门时间。
  if (!goal_started_at_.has_value() || now - *goal_started_at_ >= config_.action_timeout) {
    if (irreversible_motion()) {
      enter_manual_review(
        "precision action timed out after irreversible motion began",
        precision_motion_issue_bit(PrecisionMotionIssue::kManualReview));
      return emit_park(snapshot_.state, snapshot_.issue_mask, snapshot_.detail.c_str());
    }
    snapshot_ = emit_park(
      PrecisionMotionState::kAlignmentRetryRequired,
      precision_motion_issue_bit(PrecisionMotionIssue::kActionTimeout),
      "precision action timed out before contact; reviewed alignment retry required");
    snapshot_.alignment_retry_required = true;
    return snapshot_;
  }

  if (goal_->maneuver == Action::Goal::MANEUVER_APPROACH) {
    const bool pickup = goal_->station_id == "station_1";
    if (pickup) {
      return decide_pickup_approach();
    }

    // station_1已在上方进入取货专用几何。下方只处理2/3号放货，
    // 不保留永远不可达的取货分支，避免后续修改时误以为两套参数都会生效。
    const double lateral_limit = config_.placement_center_tolerance_m;
    const double heading_limit = config_.placement_yaw_tolerance_rad;
    const bool heading_ok =
      std::abs(geometry_->heading_error_rad) <= heading_limit;
    const double remaining = std::abs(geometry_->longitudinal_error_m);
    const bool lateral_ok = std::abs(geometry_->lateral_error_m) <= lateral_limit;
    if (!lateral_ok || !heading_ok) {
      snapshot_ = emit_park(
        PrecisionMotionState::kAlignmentRetryRequired,
        precision_motion_issue_bit(PrecisionMotionIssue::kOffAxis),
        "placement approach is outside its straight-motion tolerance");
      snapshot_.alignment_retry_required = true;
      return snapshot_;
    }
    if (remaining <= config_.longitudinal_tolerance_m) {
      if (owner_feedback_->traction_speed_mps != 0.0) {
        return emit_park(
          PrecisionMotionState::kAwaitingInputs, 0U,
          "final pose reached; waiting for zero traction before steering centering");
      }
      if (std::abs(owner_feedback_->steering_angle_rad) >=
        config_.steering_center_tolerance_rad)
      {
        if (!safety_gate_->stationary_feedback_fresh || !safety_gate_->stationary) {
          return emit_park(
            PrecisionMotionState::kAwaitingInputs,
            precision_motion_issue_bit(PrecisionMotionIssue::kSafetyUnavailable),
            "final pose reached; stationary proof required before steering centering");
        }
        return emit_steering_preparation(
          0.0, "final pose reached; centering steering before straight insertion");
      }
      snapshot_ = emit_park(
        PrecisionMotionState::kAtTarget, 0U,
        "longitudinal, lateral, heading and steering-center tolerances are satisfied");
      snapshot_.completion_candidate = true;
      return snapshot_;
    }
    const double maximum = pickup ? config_.pickup_speed_max_mps : config_.speed_max_mps;
    double speed = geometry_->longitudinal_error_m * config_.longitudinal_gain;
    speed = std::copysign(
      std::clamp(std::abs(speed), config_.speed_min_mps, maximum), speed);
    return emit_motion(speed, 0.0, "straight final precision approach admitted");
  }

  if (goal_->maneuver == Action::Goal::MANEUVER_INSERT) {
    if (physical_->fork_contact_known && physical_->fork_inserted_known &&
      physical_->fork_contact && physical_->fork_inserted && !physical_->lift_moving)
    {
      // 距离完成只启动制动；同一新鲜Owner轮速确认停稳后才能释放证据并进入升叉。
      // 否则执行器本tick交接会与融合器保存停稳几何的条件冲突，误升为永久复核。
      if (owner_feedback_->traction_speed_mps != 0.0) {
        return emit_park(
          PrecisionMotionState::kAwaitingInputs, 0U,
          "full insertion reached; waiting for zero traction before action handoff");
      }
      snapshot_ = emit_park(
        PrecisionMotionState::kAtTarget, 0U,
        "sole-owner physical feedback confirms full insertion");
      snapshot_.completion_candidate = true;
      return snapshot_;
    }
    if (physical_->fork_contact_known && physical_->fork_inserted_known &&
      physical_->fork_contact && !physical_->fork_inserted)
    {
      enter_manual_review(
        "contact without verified insertion; blind pushing is prohibited",
        precision_motion_issue_bit(PrecisionMotionIssue::kManualReview));
      return emit_park(snapshot_.state, snapshot_.issue_mask, snapshot_.detail.c_str());
    }
    motion_started_ = true;
    if (std::abs(owner_feedback_->steering_angle_rad) >=
      config_.steering_center_tolerance_rad)
    {
      enter_manual_review(
        "fork insertion requested before steering center was verified",
        precision_motion_issue_bit(PrecisionMotionIssue::kManualReview));
      return emit_park(snapshot_.state, snapshot_.issue_mask, snapshot_.detail.c_str());
    }
    double speed = config_.speed_min_mps;
    if (remaining_travel_m.has_value()) {
      if (!std::isfinite(*remaining_travel_m) || *remaining_travel_m < 0.0) {
        return emit_park(
          PrecisionMotionState::kOperationalHold,
          precision_motion_issue_bit(PrecisionMotionIssue::kPhysicalUnavailable),
          "verified remaining insertion travel is invalid");
      }
      speed = std::clamp(*remaining_travel_m * config_.longitudinal_gain,
        config_.speed_min_mps, config_.insertion_speed_max_mps);
    }
    // Legacy callers without quantitative evidence retain the accepted crawl.
    // Fresh measured travel permits the peak and a continuous terminal slowdown.
    return emit_motion(-bounded_transfer_speed(speed, now), 0.0,
      "straight insertion with verified remaining-travel speed limit");
  }

  if (!physical_->fork_contact && !physical_->fork_inserted &&
    !physical_->lift_moving && physical_->target_height_reached)
  {
    if (owner_feedback_->traction_speed_mps != 0.0) {
      return emit_park(
        PrecisionMotionState::kAwaitingInputs, 0U,
        "withdrawal clearance reached; waiting for zero traction before action handoff");
    }
    snapshot_ = emit_park(
      PrecisionMotionState::kAtTarget, 0U,
      "sole-owner physical feedback confirms withdrawal clearance");
    snapshot_.completion_candidate = true;
    return snapshot_;
  }
  motion_started_ = true;
  return emit_motion(bounded_transfer_speed(config_.withdrawal_speed_max_mps, now),
    0.0, "straight fork withdrawal at independently configured speed");
}

double PrecisionDockMotionController::bounded_transfer_speed(
  double target_speed_mps, TimePoint now) noexcept
{
  const double elapsed_s = last_transfer_command_at_.has_value() ?
    std::chrono::duration<double>(now - *last_transfer_command_at_).count() : 0.0;
  const double speed = std::min(target_speed_mps, std::max(config_.speed_min_mps,
    last_transfer_speed_mps_ + config_.transfer_acceleration_mps2 * elapsed_s));
  last_transfer_command_at_ = now;
  last_transfer_speed_mps_ = speed;
  return speed;
}

PrecisionMotionDecision PrecisionDockMotionController::decide_pickup_approach() noexcept
{
  // A 20 Hz control tick may consume one camera sample several times. Count
  // evidence, not scheduler invocations, when confirming persistent drift.
  const bool new_observation = geometry_->binding_revision != last_decided_geometry_revision_;
  last_decided_geometry_revision_ = geometry_->binding_revision;
  const double longitudinal = geometry_->longitudinal_error_m;
  const double lateral = geometry_->lateral_error_m;
  const double heading = geometry_->heading_error_rad;
  const double c = std::cos(heading);
  const double s = std::sin(heading);
  // 误差均在base_footprint：+x为红色车头，取货精靠沿-x倒向托盘。
  // distance是沿目标插叉轴仍需倒行的正距离，axis是固定轮轴到目标轴的横偏。
  const double distance = -(longitudinal * c + lateral * s);
  // 轴线横偏必须使用D435i测得的托盘面原始x，而不是“原始x减目标x”后的
  // 纵向误差；这是旧完整循环控制器的坐标定义。两者混用会在车辆转向时
  // 人为制造横偏，进而把控制器自己的外退动作误判为超界。
  const double pallet_face_longitudinal =
    longitudinal + config_.desired_face_longitudinal_m;
  const double axis = lateral * c - pallet_face_longitudinal * s;
  // 托盘面x小于货叉尖x，表示托盘仍在叉尖外侧，尚可向+x退让后重新精靠。
  // 这里使用vehicle.yaml内的实测叉尖位置，而不是把目标位的±2 cm到位容差
  // 错当成接触边界；托盘面到达或越过叉尖后仍拒绝自动纠偏和动作重放。
  const bool pallet_still_outside_fork_tip =
    pallet_face_longitudinal < config_.fork_tip_x_m;
  const bool terminal_aligned =
    std::abs(lateral) <= config_.pickup_lateral_tolerance_m &&
    std::abs(heading) < config_.pickup_heading_limit_rad;
  if (!terminal_aligned || pickup_phase_ != PickupApproachPhase::kCurve) {
    straight_tail_alignment_confirmation_count_ = 0U;
  } else if (new_observation &&
    straight_tail_alignment_confirmation_count_ < config_.stable_observations_required)
  {
    ++straight_tail_alignment_confirmation_count_;
  }
  // 车辆已经到达纵向容差带、但横向或航向尚未收敛时，仍属于托盘外可逆阶段。
  // 允许同一控制器先沿+x离开托盘建立纠偏空间；否则该小误差会落在“不能完成、
  // 也不能纠偏”的判断空档。只容许最多一个纵向容差的轻微越界，防止已经明显
  // 越过100 mm安全位的车辆被当作托盘外纠偏。
  // 沿用旧工程已完成整循环的取货外退规则：纠偏包络约束的是目标轴横偏，
  // 不是会随距离和航向变化的相机瞬时y值。外退期间仅借用最终3 cm容差的
  // 一半吸收D435i平面角抖动；最终到位标准仍保持3 cm/1°不变。
  const double correction_axis_limit = config_.correction_max_lateral_error_m +
    (pickup_phase_ == PickupApproachPhase::kRecoverOutward ?
    0.5 * config_.pickup_lateral_tolerance_m : 0.0);
  const bool correction_geometry_admitted =
    pallet_still_outside_fork_tip &&
    distance <= config_.correction_max_distance_m &&
    std::abs(axis) <= correction_axis_limit &&
    std::abs(heading) <= config_.correction_max_heading_error_rad;
  const bool inside_envelope =
    (std::abs(longitudinal) <= config_.longitudinal_tolerance_m && terminal_aligned) ||
    correction_geometry_admitted;

  const auto retry_alignment = [this](const char * detail) {
      snapshot_ = emit_park(
        PrecisionMotionState::kAlignmentRetryRequired,
        precision_motion_issue_bit(PrecisionMotionIssue::kOffAxis), detail);
      snapshot_.alignment_retry_required = true;
      return snapshot_;
    };
  const auto speed_toward_target = [this, longitudinal]() {
      return -std::clamp(
        std::abs(longitudinal) * config_.longitudinal_gain,
        config_.speed_min_mps, config_.pickup_speed_max_mps);
    };
  const double curvature_bound =
    std::tan(config_.correction_steering_limit_rad) / config_.effective_wheelbase_m;
  const auto emit_outward_curve =
    [this, distance, axis, heading, curvature_bound]() {
      const double remaining = pickup_recovery_distance_m_ - distance;
      if (remaining <= config_.longitudinal_tolerance_m) {
        return emit_park(
          PrecisionMotionState::kAwaitingInputs, 0U,
          "outward correction distance reached; stopping before direction reversal");
      }
      const double slope = std::tan(heading);
      const double curvature = std::clamp(
        (4.0 * slope / remaining + 6.0 * axis / (remaining * remaining)) /
        std::pow(1.0 + slope * slope, 1.5),
        -curvature_bound, curvature_bound);
      const double speed = config_.pickup_speed_max_mps;
      return emit_motion(
        speed, speed * curvature,
        "moving outward on bounded curve to create pickup alignment room");
    };

  if (!inside_envelope && !pallet_still_outside_fork_tip) {
    // 托盘面已经到达或越过货叉尖属于接触边界，不得用视觉抗抖延后处理。
    enter_manual_review(
      "pickup pallet face reached the fork-tip boundary; automatic correction is prohibited",
      precision_motion_issue_bit(PrecisionMotionIssue::kOffAxis));
    return emit_park(
      PrecisionMotionState::kManualReviewHold,
      precision_motion_issue_bit(PrecisionMotionIssue::kOffAxis),
      "pickup pallet face reached the fork-tip boundary; physical review is required");
  }
  if (!inside_envelope) {
    recenter_axis_confirmation_count_ = 0U;
    // D435i平面角在远距离可出现单帧跳变。旧工程已跑通的精靠实现要求连续
    // stable_observations帧确认后才改变阶段；这里沿用同一规则。确认期间只发
    // PARK，不扩大运动包络，也不让一次瞬时观测终止整条生产任务。
    if (new_observation) {++correction_envelope_violation_count_;}
    if (correction_envelope_violation_count_ < config_.stable_observations_required) {
      return emit_park(
        PrecisionMotionState::kAwaitingInputs, 0U,
        "waiting for consecutive D435i observations before rejecting pickup geometry");
    }
    return retry_alignment(
      "pickup geometry remains outside the correction envelope; returning to the reviewed outside approach");
  }
  correction_envelope_violation_count_ = 0U;

  if (longitudinal > config_.longitudinal_tolerance_m &&
    pickup_phase_ != PickupApproachPhase::kRecoverOutward)
  {
    // 横向/航向已对正也可能越过100 mm安全位。倒行尾段的负速度只适用于
    // 尚未到点；托盘仍在叉尖外时复用既有的一次外退，不继续向接触边界走。
    if (owner_feedback_->traction_speed_mps < 0.0) {
      return emit_park(
        PrecisionMotionState::kAwaitingInputs, 0U,
        "pickup target overshot; stopping reverse travel before outward correction");
    }
    if (pickup_recovery_used_) {
      return retry_alignment(
        "pickup target overshot again after bounded outward correction");
    }
    begin_pickup_outward_recovery(axis, heading);
  }

  // 旧工程实车循环在滚动曲线前先处理10～15 cm的轴心横偏：远离托盘时
  // Pivot到小角度，直线倒行消除横偏，再Pivot回到插叉轴。这里仍由同一个
  // 精靠控制器输出意图，不增加节点、状态所有者或第二套任务流程。
  const bool recenter_axis_candidate =
    pickup_phase_ == PickupApproachPhase::kCurve && !pickup_recovery_used_ &&
    std::abs(axis) > config_.correction_curve_max_lateral_error_m;
  if (new_observation) {
    if (!recenter_axis_candidate || axis * recenter_axis_sign_ <= 0.0) {
      recenter_axis_confirmation_count_ = 0U;
    }
    recenter_axis_sign_ = std::copysign(1.0, axis);
    if (recenter_axis_candidate) {
      recenter_axis_confirmation_count_ = std::min(
        recenter_axis_confirmation_count_ + 1U, config_.stable_observations_required);
    }
  }
  const bool recenter_confirmation_pending = recenter_axis_candidate &&
    recenter_axis_confirmation_count_ < config_.stable_observations_required;
  if (recenter_axis_candidate && !recenter_confirmation_pending)
  {
    const double tolerance = config_.pickup_heading_limit_rad;
    const double correction = std::max(
      0.0, std::abs(axis) - config_.correction_recenter_target_lateral_error_m);
    const double usable = std::max(
      0.0, distance - config_.correction_recenter_min_distance_m - 0.01);
    double selected = config_.correction_max_heading_error_rad;
    if (correction > 0.0 && correction < usable) {
      selected = std::asin(std::min(1.0, correction / usable)) + tolerance;
    }
    selected = std::clamp(
      selected, config_.correction_recenter_heading_rad,
      config_.correction_max_heading_error_rad);
    const double available_translation = std::max(
      0.0, distance - config_.correction_recenter_min_distance_m);
    const double required_translation = correction /
      std::sin(std::max(tolerance, selected - tolerance));
    if (available_translation >= required_translation)
    {
      pickup_recenter_heading_rad_ = std::copysign(selected, axis);
      pickup_phase_ = PickupApproachPhase::kRecenterPivotOut;
    } else {
      begin_pickup_outward_recovery(axis, heading);
    }
  }

  // Entry requires stopped translation. An admitted Pivot necessarily has
  // nonzero driven-wheel feedback while the body rotates. The preceding
  // intent belongs to this controller and is cleared by every PARK/hold, so
  // it distinguishes continuous rotation from entry or resumption.
  const bool continuing_recenter_pivot = snapshot_.publish_intent &&
    snapshot_.intent.kind == Intent::KIND_DOCKING_PIVOT;
  if (pickup_phase_ == PickupApproachPhase::kRecenterPivotOut) {
    if (owner_feedback_->traction_speed_mps != 0.0 && !continuing_recenter_pivot) {
      return emit_park(
        PrecisionMotionState::kAwaitingInputs, 0U,
        "stopping traction before pickup lateral recenter pivot");
    }
    // D435i给出的是“托盘相对车体”的航向；车体正向旋转会让该误差向负方向变化。
    // 因此车体角速度符号必须与(当前误差-目标误差)一致，不能套用map中的
    // “目标车体航向-当前车体航向”符号。
    const double error = heading - pickup_recenter_heading_rad_;
    if (std::abs(error) >= config_.pickup_heading_limit_rad) {
      return emit_pivot(
        std::copysign(config_.docking_pivot_yaw_rate_rad_s, error),
        "pivoting outside the pallet to create a lateral recenter heading");
    }
    pickup_phase_ = PickupApproachPhase::kRecenterCenterForTranslation;
    return emit_park(
      PrecisionMotionState::kAwaitingInputs, 0U,
      "lateral recenter heading reached; stopping before steering centering");
  }

  if (pickup_phase_ == PickupApproachPhase::kRecenterCenterForTranslation) {
    if (owner_feedback_->traction_speed_mps != 0.0) {
      return emit_park(
        PrecisionMotionState::kAwaitingInputs, 0U,
        "waiting for zero traction before lateral recenter translation");
    }
    if (std::abs(owner_feedback_->steering_angle_rad) >=
      config_.steering_center_tolerance_rad)
    {
      if (!safety_gate_->stationary_feedback_fresh || !safety_gate_->stationary) {
        return emit_park(
          PrecisionMotionState::kAwaitingInputs,
          precision_motion_issue_bit(PrecisionMotionIssue::kSafetyUnavailable),
          "stationary proof required before lateral recenter steering centering");
      }
      return emit_steering_preparation(
        0.0, "centering steering before lateral recenter translation");
    }
    pickup_phase_ = PickupApproachPhase::kRecenterTranslate;
  }

  if (pickup_phase_ == PickupApproachPhase::kRecenterTranslate) {
    if (std::abs(axis) <= config_.correction_recenter_target_lateral_error_m) {
      pickup_phase_ = PickupApproachPhase::kRecenterPivotHome;
      return emit_park(
        PrecisionMotionState::kAwaitingInputs, 0U,
        "lateral recenter target reached; stopping before final pivot");
    }
    if (axis * pickup_recenter_heading_rad_ <= 0.0 ||
      std::abs(heading - pickup_recenter_heading_rad_) >=
      config_.pickup_heading_limit_rad ||
      distance <= config_.correction_recenter_min_distance_m)
    {
      return retry_alignment(
        "lateral recenter left its reviewed envelope; returning to the outside approach");
    }
    return emit_motion(
      -config_.pickup_speed_max_mps, 0.0,
      "straight reverse translation is reducing pickup axis error");
  }

  if (pickup_phase_ == PickupApproachPhase::kRecenterPivotHome) {
    if (owner_feedback_->traction_speed_mps != 0.0 && !continuing_recenter_pivot) {
      return emit_park(
        PrecisionMotionState::kAwaitingInputs, 0U,
        "waiting for zero traction before returning to the pickup axis");
    }
    if (std::abs(heading) >= config_.pickup_heading_limit_rad) {
      return emit_pivot(
        std::copysign(config_.docking_pivot_yaw_rate_rad_s, heading),
        "pivoting back to the D435i pickup axis");
    }
    pickup_phase_ = PickupApproachPhase::kRecenterCenterForCurve;
    return emit_park(
      PrecisionMotionState::kAwaitingInputs, 0U,
      "pickup axis restored; stopping before final steering centering");
  }

  if (pickup_phase_ == PickupApproachPhase::kRecenterCenterForCurve) {
    if (owner_feedback_->traction_speed_mps != 0.0) {
      return emit_park(
        PrecisionMotionState::kAwaitingInputs, 0U,
        "waiting for zero traction after pickup-axis pivot");
    }
    if (std::abs(owner_feedback_->steering_angle_rad) >=
      config_.steering_center_tolerance_rad)
    {
      if (!safety_gate_->stationary_feedback_fresh || !safety_gate_->stationary) {
        return emit_park(
          PrecisionMotionState::kAwaitingInputs,
          precision_motion_issue_bit(PrecisionMotionIssue::kSafetyUnavailable),
          "stationary proof required before final recenter steering centering");
      }
      return emit_steering_preparation(
        0.0, "centering steering after pickup lateral recenter");
    }
    pickup_phase_ = PickupApproachPhase::kCurve;
    pickup_recenter_heading_rad_ = 0.0;
  }

  if (pickup_phase_ == PickupApproachPhase::kRecoverOutward) {
    if (distance + config_.longitudinal_tolerance_m < pickup_recovery_distance_m_) {
      return emit_outward_curve();
    }
    // 前进退让与倒行精靠之间必须先有一个可观测的零速点；不直接反转牵引方向。
    if (owner_feedback_->traction_speed_mps != 0.0) {
      return emit_park(
        PrecisionMotionState::kAwaitingInputs, 0U,
        "outward correction complete; waiting for zero traction before return");
    }
    pickup_phase_ = PickupApproachPhase::kCurve;
  }

  if (pickup_phase_ == PickupApproachPhase::kCenterForStraightTail) {
    if (owner_feedback_->traction_speed_mps != 0.0) {
      return emit_park(
        PrecisionMotionState::kAwaitingInputs, 0U,
        "pickup curve complete; waiting for zero traction before steering centering");
    }
    if (std::abs(owner_feedback_->steering_angle_rad) >=
      config_.steering_center_tolerance_rad)
    {
      if (!safety_gate_->stationary_feedback_fresh || !safety_gate_->stationary) {
        return emit_park(
          PrecisionMotionState::kAwaitingInputs,
          precision_motion_issue_bit(PrecisionMotionIssue::kSafetyUnavailable),
          "stationary proof required before pickup straight-tail steering centering");
      }
      return emit_steering_preparation(
        0.0, "centering steering before pickup straight tail");
    }
    pickup_phase_ = PickupApproachPhase::kStraightTail;
    straight_tail_alignment_violation_count_ = 0U;
  }

  if (std::abs(longitudinal) <= config_.longitudinal_tolerance_m) {
    if (!terminal_aligned) {
      if (pallet_still_outside_fork_tip && !pickup_recovery_used_) {
        begin_pickup_outward_recovery(axis, heading);
        return emit_outward_curve();
      }
      return retry_alignment(
        "pickup target remained misaligned after bounded correction; returning to the outside approach");
    }
    if (owner_feedback_->traction_speed_mps != 0.0) {
      return emit_park(
        PrecisionMotionState::kAwaitingInputs, 0U,
        "pickup target reached; waiting for zero traction before steering centering");
    }
    if (std::abs(owner_feedback_->steering_angle_rad) >=
      config_.steering_center_tolerance_rad)
    {
      if (!safety_gate_->stationary_feedback_fresh || !safety_gate_->stationary) {
        return emit_park(
          PrecisionMotionState::kAwaitingInputs,
          precision_motion_issue_bit(PrecisionMotionIssue::kSafetyUnavailable),
          "pickup target reached; stationary proof required before steering centering");
      }
      return emit_steering_preparation(
        0.0, "pickup target reached; centering steering before insertion");
    }
    snapshot_ = emit_park(
      PrecisionMotionState::kAtTarget, 0U,
      "pickup longitudinal, lateral, heading and steering tolerances are satisfied");
    snapshot_.completion_candidate = true;
    return snapshot_;
  }

  if (pickup_phase_ == PickupApproachPhase::kStraightTail) {
    if (!terminal_aligned) {
      // 最终1°/3 cm标准不变；这里只对“是否退出直线尾段”去抖。
      // 当前几何已通过上方托盘外纠偏包络；等待不同相机帧确认期间仍受
      // 几何租约和近目标减速约束，避免1°附近的单帧抖动造成运动/PARK交替。
      if (new_observation) {++straight_tail_alignment_violation_count_;}
      if (straight_tail_alignment_violation_count_ <
        config_.stable_observations_required)
      {
        return emit_motion(
          speed_toward_target(), 0.0,
          "holding straight pickup tail while confirming alignment drift");
      }
      straight_tail_alignment_violation_count_ = 0U;
      if (distance > config_.correction_straight_tail_distance_m) {
        pickup_phase_ = PickupApproachPhase::kCurve;
        return emit_park(
          PrecisionMotionState::kAwaitingInputs, 0U,
          "straight-tail alignment drifted while still outside; reacquiring the pickup curve");
      }
      if (!pickup_recovery_used_) {
        begin_pickup_outward_recovery(axis, heading);
        return emit_outward_curve();
      }
      return retry_alignment(
        "straight-tail alignment did not converge after bounded correction; returning to the outside approach");
    }
    straight_tail_alignment_violation_count_ = 0U;
    return emit_motion(
      speed_toward_target(), 0.0, "straight pickup tail admitted after steering centering");
  }

  // 远处相机短暂对齐时，仍有舵角就继续有界曲线，避免提前停车回中后
  // 又重新转弯纠偏。只有进入既有直线尾段，或实测舵轮已回中，才切直行。
  // 两种切换均须连续新观测确认，最终3 cm/1°到位条件仍在上方独立核验。
  if (terminal_aligned && straight_tail_alignment_confirmation_count_ >=
    config_.stable_observations_required &&
    (distance <= config_.correction_straight_tail_distance_m ||
    std::abs(owner_feedback_->steering_angle_rad) < config_.steering_center_tolerance_rad))
  {
    if (std::abs(owner_feedback_->steering_angle_rad) >=
      config_.steering_center_tolerance_rad)
    {
      pickup_phase_ = PickupApproachPhase::kCenterForStraightTail;
      return emit_park(
        PrecisionMotionState::kAwaitingInputs, 0U,
        "pickup axis acquired; stopping before straight-tail steering centering");
    }
    pickup_phase_ = PickupApproachPhase::kStraightTail;
    straight_tail_alignment_violation_count_ = 0U;
    return emit_motion(
      speed_toward_target(), 0.0, "pickup axis acquired; straight approach admitted");
  }

  const double lateral_distance = config_.correction_curve_target_offset_m +
    std::sqrt(6.0 * std::abs(axis) / curvature_bound);
  const double heading_distance = config_.correction_curve_target_offset_m +
    4.0 * std::abs(std::tan(heading)) / curvature_bound;
  // Feasibility uses the distance this measured correction actually needs.
  // The recovery target's minimum is applied only by begin_pickup_outward_recovery.
  // Applying it here made a feasible small heading correction retreat again.
  const double required_distance = std::max(lateral_distance, heading_distance);
  const double recovery_distance = std::clamp(
    required_distance, config_.correction_recovery_min_distance_m,
    config_.correction_recovery_max_distance_m);

  // 大轴偏尚在相机连续确认期间，继续当前包络内的有界曲线。
  // 此时提前提交外退会绕过上方确认，把单帧噪声变成不可撤回的阶段切换。
  // 车辆已在外退目标之外时没有外退行程，不能耗掉近处仍需使用的一次纠偏。
  if (!terminal_aligned && !pickup_recovery_used_ && !recenter_confirmation_pending &&
    distance + config_.longitudinal_tolerance_m < recovery_distance &&
    (distance < required_distance ||
    distance <= config_.correction_straight_tail_distance_m))
  {
    begin_pickup_outward_recovery(axis, heading);
    return emit_outward_curve();
  }
  if (distance <= config_.correction_straight_tail_distance_m) {
    if (terminal_aligned) {
      return emit_park(
        PrecisionMotionState::kAwaitingInputs, 0U,
        "confirming stable pickup alignment before straight-tail admission");
    }
    return retry_alignment(
      "pickup correction did not converge in the available distance; returning to the outside approach");
  }

  // 每周期依据最新D435i几何重算三次Hermite曲率；路径在目标前保留26 cm，
  // 使舵轮能在进入30 cm直线尾段前停车回中，避免带舵角直线插叉。
  const double remaining = distance - config_.correction_curve_target_offset_m;
  const double slope = -std::tan(heading);
  const double curvature = std::clamp(
    (4.0 * slope / remaining + 6.0 * axis / (remaining * remaining)) /
    std::pow(1.0 + slope * slope, 1.5),
    -curvature_bound, curvature_bound);
  const double speed = speed_toward_target();
  return emit_motion(
    speed, speed * curvature, "bounded Hermite pickup correction admitted");
}

void PrecisionDockMotionController::begin_pickup_outward_recovery(
  double axis_error_m, double heading_error_rad) noexcept
{
  const double curvature_bound =
    std::tan(config_.correction_steering_limit_rad) / config_.effective_wheelbase_m;
  const double lateral_distance = config_.correction_curve_target_offset_m +
    std::sqrt(6.0 * std::abs(axis_error_m) / curvature_bound);
  const double heading_distance = config_.correction_curve_target_offset_m +
    4.0 * std::abs(std::tan(heading_error_rad)) / curvature_bound;
  pickup_recovery_distance_m_ = std::clamp(
    std::max(lateral_distance, heading_distance),
    config_.correction_recovery_min_distance_m,
    config_.correction_recovery_max_distance_m);
  pickup_recovery_used_ = true;
  pickup_phase_ = PickupApproachPhase::kRecoverOutward;
}

PrecisionMotionDecision PrecisionDockMotionController::snapshot() const
{
  return snapshot_;
}

bool PrecisionDockMotionController::accept_time(TimePoint now) noexcept
{
  if (last_time_.has_value() && now < *last_time_) {
    enter_fault(
      "steady clock regressed",
      precision_motion_issue_bit(PrecisionMotionIssue::kClockRegressed));
    return false;
  }
  last_time_ = now;
  return true;
}

bool PrecisionDockMotionController::identity_matches(
  std::uint64_t epoch, std::uint64_t token) const noexcept
{
  return binding_.has_value() && epoch == binding_->mission_epoch &&
         token == binding_->action_token;
}

bool PrecisionDockMotionController::owner_healthy(const Feedback & feedback) const noexcept
{
  return feedback.authority_ack_valid && binding_.has_value() &&
         feedback.accepted_authority == Feedback::AUTHORITY_DOCKING &&
         feedback.accepted_authority_epoch == binding_->owner_authority_epoch &&
         feedback.traction_valid && std::isfinite(feedback.traction_speed_mps) &&
         feedback.steering_valid && std::isfinite(feedback.steering_angle_rad) &&
         feedback.fork_height_valid && std::isfinite(feedback.fork_height_m) &&
         feedback.controller_fault_valid && feedback.controller_fault_code == 0U &&
         feedback.drive_lift_link_state == Feedback::LINK_ERROR_ACTIVE &&
         feedback.steering_link_state == Feedback::LINK_ERROR_ACTIVE &&
         feedback.persistent_health_reasons == 0U &&
         feedback.transient_health_reasons == 0U &&
         feedback.transient_stale_feedback_mask == 0U &&
         feedback.persistent_stale_feedback_mask == 0U;
}

bool PrecisionDockMotionController::physical_known_and_allowed() noexcept
{
  if (!goal_.has_value() || !physical_.has_value()) {
    return false;
  }
  const auto & value = *physical_;
  if (!value.lift_moving_known || !value.feedback_consistent ||
    (value.fork_inserted_known && value.fork_inserted &&
    (!value.fork_contact_known || !value.fork_contact)))
  {
    return false;
  }
  if (goal_->maneuver == Action::Goal::MANEUVER_INSERT) {
    // 三源完成前两个known位必须同时保持unknown；unknown绝不是false证据。
    return value.fork_contact_known == value.fork_inserted_known &&
           !value.lift_moving;
  }
  if (goal_->maneuver == Action::Goal::MANEUVER_APPROACH) {
    if (goal_->station_id == "station_1") {
      // 此段仍在托盘外且INSERT尚未授权。unknown不能改写成false，
      // 但在没有known-positive且升降明确静止时可以到达100 mm安全位。
      return (!value.fork_contact_known || !value.fork_contact) &&
             (!value.fork_inserted_known || !value.fork_inserted) &&
             !value.lift_moving;
    }
    return value.fork_contact_known && value.fork_contact &&
           value.fork_inserted_known && value.fork_inserted &&
           !value.lift_moving;
  }
  if (!value.fork_contact_known || !value.fork_inserted_known) {
    return false;
  }
  return value.target_height_reached_known && value.target_height_reached &&
         !value.lift_moving;
}

bool PrecisionDockMotionController::irreversible_motion() const noexcept
{
  if (!goal_.has_value()) {
    return false;
  }
  return goal_->maneuver != Action::Goal::MANEUVER_APPROACH && motion_started_;
}

void PrecisionDockMotionController::enter_manual_review(
  const char * detail, std::uint32_t issue) noexcept
{
  manual_review_latched_ = true;
  snapshot_.state = PrecisionMotionState::kManualReviewHold;
  snapshot_.issue_mask |= issue;
  snapshot_.detail = detail == nullptr ? "manual review required" : detail;
  snapshot_.task_preserved = goal_.has_value();
  snapshot_.process_should_exit = false;
  snapshot_.completion_candidate = false;
  snapshot_.alignment_retry_required = false;
}

void PrecisionDockMotionController::enter_fault(
  const char * detail, std::uint32_t issue) noexcept
{
  fault_latched_ = true;
  snapshot_.state = PrecisionMotionState::kPersistentFaultHold;
  snapshot_.issue_mask |= issue;
  snapshot_.detail = detail == nullptr ? "persistent precision runtime fault" : detail;
  snapshot_.task_preserved = goal_.has_value();
  snapshot_.process_should_exit = false;
  snapshot_.completion_candidate = false;
  snapshot_.alignment_retry_required = false;
}

PrecisionMotionDecision PrecisionDockMotionController::emit_park(
  PrecisionMotionState state, std::uint32_t issue, const char * detail) noexcept
{
  last_transfer_command_at_.reset();
  last_transfer_speed_mps_ = 0.0;
  if (!binding_.has_value() || !next_sequence()) {
    return no_output(state, issue | snapshot_.issue_mask, detail);
  }
  PrecisionMotionDecision output;
  output.state = state;
  output.publish_intent = true;
  output.intent.source = Intent::SOURCE_DOCKING;
  output.intent.authority_epoch = binding_->owner_authority_epoch;
  output.intent.sequence = sequence_;
  output.intent.kind = Intent::KIND_PARK;
  output.task_preserved = goal_.has_value();
  output.issue_mask = issue | (fault_latched_ || manual_review_latched_ ?
    snapshot_.issue_mask : 0U);
  output.detail = detail == nullptr ? "parking hold" : detail;
  snapshot_ = output;
  return snapshot_;
}

PrecisionMotionDecision PrecisionDockMotionController::emit_motion(
  double linear_x_mps, double angular_z_rad_s, const char * detail) noexcept
{
  if (!binding_.has_value() || !std::isfinite(linear_x_mps) ||
    !std::isfinite(angular_z_rad_s) || linear_x_mps == 0.0 ||
    !next_sequence())
  {
    enter_fault(
      "invalid precision motion intent",
      precision_motion_issue_bit(PrecisionMotionIssue::kHardwareFault));
    return no_output(snapshot_.state, snapshot_.issue_mask, snapshot_.detail.c_str());
  }
  PrecisionMotionDecision output;
  output.state = PrecisionMotionState::kMoving;
  output.publish_intent = true;
  output.intent.source = Intent::SOURCE_DOCKING;
  output.intent.authority_epoch = binding_->owner_authority_epoch;
  output.intent.sequence = sequence_;
  output.intent.kind = Intent::KIND_BASE_MOTION;
  output.intent.linear_x_mps = linear_x_mps;
  output.intent.angular_z_rad_s = angular_z_rad_s;
  output.task_preserved = true;
  output.detail = detail == nullptr ? "straight precision motion" : detail;
  snapshot_ = output;
  motion_started_ = true;
  return snapshot_;
}

PrecisionMotionDecision PrecisionDockMotionController::emit_steering_preparation(
  double target_angle_rad, const char * detail) noexcept
{
  if (!binding_.has_value() || !std::isfinite(target_angle_rad) ||
    std::abs(target_angle_rad) > config_.correction_steering_limit_rad ||
    !next_sequence())
  {
    enter_fault(
      "invalid precision steering preparation intent",
      precision_motion_issue_bit(PrecisionMotionIssue::kHardwareFault));
    return no_output(snapshot_.state, snapshot_.issue_mask, snapshot_.detail.c_str());
  }
  PrecisionMotionDecision output;
  output.state = PrecisionMotionState::kMoving;
  output.publish_intent = true;
  output.intent.source = Intent::SOURCE_DOCKING;
  output.intent.authority_epoch = binding_->owner_authority_epoch;
  output.intent.sequence = sequence_;
  output.intent.kind = Intent::KIND_STEERING_PREPARATION;
  output.intent.steering_target_rad = target_angle_rad;
  output.task_preserved = true;
  output.detail = detail == nullptr ? "precision steering preparation" : detail;
  snapshot_ = output;
  return snapshot_;
}

PrecisionMotionDecision PrecisionDockMotionController::emit_pivot(
  double angular_z_rad_s, const char * detail) noexcept
{
  if (!binding_.has_value() || !std::isfinite(angular_z_rad_s) ||
    angular_z_rad_s == 0.0 || !next_sequence())
  {
    enter_fault(
      "invalid precision pivot intent",
      precision_motion_issue_bit(PrecisionMotionIssue::kHardwareFault));
    return no_output(snapshot_.state, snapshot_.issue_mask, snapshot_.detail.c_str());
  }
  PrecisionMotionDecision output;
  output.state = PrecisionMotionState::kMoving;
  output.publish_intent = true;
  output.intent.source = Intent::SOURCE_DOCKING;
  output.intent.authority_epoch = binding_->owner_authority_epoch;
  output.intent.sequence = sequence_;
  output.intent.kind = Intent::KIND_DOCKING_PIVOT;
  output.intent.angular_z_rad_s = angular_z_rad_s;
  output.intent.steering_target_rad = std::copysign(
    config_.docking_pivot_steering_rad, angular_z_rad_s);
  output.task_preserved = true;
  output.detail = detail == nullptr ? "precision lateral recenter pivot" : detail;
  snapshot_ = output;
  motion_started_ = true;
  return snapshot_;
}

PrecisionMotionDecision PrecisionDockMotionController::no_output(
  PrecisionMotionState state, std::uint32_t issue, const char * detail) noexcept
{
  last_transfer_command_at_.reset();
  last_transfer_speed_mps_ = 0.0;
  PrecisionMotionDecision output;
  output.state = state;
  output.issue_mask = issue;
  output.detail = detail == nullptr ? "no admitted owner epoch" : detail;
  output.task_preserved = goal_.has_value();
  snapshot_ = output;
  return snapshot_;
}

bool PrecisionDockMotionController::next_sequence() noexcept
{
  if (sequence_ == std::numeric_limits<std::uint64_t>::max()) {
    enter_fault(
      "precision intent sequence exhausted",
      precision_motion_issue_bit(PrecisionMotionIssue::kSequenceExhausted));
    return false;
  }
  ++sequence_;
  return true;
}

const char * precision_motion_state_name(PrecisionMotionState state) noexcept
{
  switch (state) {
    case PrecisionMotionState::kInactive: return "inactive";
    case PrecisionMotionState::kAwaitingAuthority: return "awaiting_authority";
    case PrecisionMotionState::kAwaitingInputs: return "awaiting_inputs";
    case PrecisionMotionState::kOperationalHold: return "operational_hold";
    case PrecisionMotionState::kMoving: return "moving";
    case PrecisionMotionState::kAtTarget: return "at_target";
    case PrecisionMotionState::kAlignmentRetryRequired: return "alignment_retry_required";
    case PrecisionMotionState::kManualReviewHold: return "manual_review_hold";
    case PrecisionMotionState::kPersistentFaultHold: return "persistent_fault_hold";
    default: return "unknown";
  }
}

}  // namespace tjy_forklift_docking
