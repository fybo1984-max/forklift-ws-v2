#include "tjy_forklift_bringup/simple_task_executor.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace tjy_forklift_bringup
{

SimpleTaskExecutor::SimpleTaskExecutor(
  tjy_forklift_config::RuntimeConfiguration runtime,
  const tjy_forklift_mission::MissionSnapshot & saved,
  const std::optional<ReviewedPickupRetreat> & reviewed,
  const std::optional<ReviewedCarriedPallet> & carried_seed,
  const std::optional<ReviewedWithdrawal> & withdrawal_review)
: runtime_(std::move(runtime)), mission_(saved.plan),
  carried_pallet_geometry_(saved.carried_pallet_geometry),
  dropoff_alignment_retry_(saved.dropoff_alignment_retry)
{
  if (!mission_.restore(saved)) {
    throw std::runtime_error("简单执行模块无法恢复任务快照");
  }
  if (carried_seed.has_value()) {
    const auto & seed = *carried_seed;
    if (reviewed.has_value() || saved.carried_pallet_geometry.has_value() ||
      seed.snapshot_epoch != saved.task_epoch || seed.snapshot_revision != saved.revision ||
      !seed.physical_state_confirmed || seed.evidence_record.empty() ||
      saved.load_state != tjy_forklift_mission::MissionLoadState::kLoaded ||
      saved.recovery_boundary != tjy_forklift_mission::RecoveryBoundary::kReversible ||
      saved.state != tjy_forklift_mission::MissionState::kAwaitingCompletion ||
      saved.action_progress > 1U || saved.current_step >= saved.plan.size() ||
      saved.plan[saved.current_step].operation != tjy_forklift_mission::MissionOperation::kDropoff)
    {
      throw std::runtime_error("载货几何复核与当前运输起点不一致");
    }
    carried_pallet_geometry_ = tjy_forklift_mission::CarriedPalletGeometry{
      seed.insertion_action_token, seed.carried_face.x, seed.carried_face.y, seed.carried_face.theta};
  }
  if (carried_pallet_geometry_.has_value()) {
    const auto token = carried_pallet_geometry_->insertion_action_token;
    if (token == 0U || token > std::numeric_limits<std::uint64_t>::max() - 3U ||
      saved.load_state != tjy_forklift_mission::MissionLoadState::kLoaded ||
      !std::isfinite(carried_pallet_geometry_->face_x_m) ||
      !std::isfinite(carried_pallet_geometry_->face_y_m) ||
      !std::isfinite(carried_pallet_geometry_->face_yaw_rad))
    {
      throw std::runtime_error("持久托盘几何的插入动作身份无效");
    }
    action_token_ = token + 3U;
  }
  if (reviewed.has_value()) {
    const auto & review = *reviewed;
    if (review.snapshot_epoch != saved.task_epoch || review.snapshot_revision != saved.revision ||
      review.path.insertion.mission_epoch != saved.task_epoch ||
      review.path.insertion.action_token == 0U ||
      review.path.insertion.action_token > std::numeric_limits<std::uint64_t>::max() - 2U ||
      review.frame_id != runtime_.mission.frame_id || !review.physical_state_confirmed ||
      review.evidence_record.empty() ||
      !std::isfinite(review.observed_fork_height_m) ||
      review.observed_fork_height_m <= runtime_.vehicle.fork.pickup_and_dropoff_height_m +
      runtime_.vehicle.fork.pickup_dropoff_tolerance_m ||
      review.observed_fork_height_m > runtime_.vehicle.fork.transport_height_m +
      runtime_.vehicle.fork.transport_tolerance_m ||
      (saved.action_progress == 6U &&
      review.observed_fork_height_m < runtime_.vehicle.fork.transport_height_m -
      runtime_.vehicle.fork.transport_tolerance_m) ||
      !mission_.confirm_loaded_pickup_retreat(true, true))
    {
      throw std::runtime_error("取货退离复核与当前快照、载荷或高度不一致");
    }
    action_token_ = review.path.insertion.action_token + 1U;
    carried_pallet_geometry_ = tjy_forklift_mission::CarriedPalletGeometry{
      review.path.insertion.action_token,
      review.carried_face.x, review.carried_face.y, review.carried_face.theta};
  }
  if (saved.load_state == tjy_forklift_mission::MissionLoadState::kLoaded &&
    saved.state == tjy_forklift_mission::MissionState::kAwaitingCompletion &&
    saved.recovery_boundary == tjy_forklift_mission::RecoveryBoundary::kReversible &&
    (saved.action_progress >= 1U && saved.action_progress <= 3U) &&
    saved.current_step < saved.plan.size() &&
    saved.plan[saved.current_step].operation == tjy_forklift_mission::MissionOperation::kDropoff)
  {
    // A parked supported pallet can settle. Reuse the original absolute-height
    // controller before the remaining pre-lowering action, without rewinding
    // navigation/Pivot or inventing an automatic recovery after load transfer.
    transport_height_recheck_pending_ = true;
  }
  if (withdrawal_review.has_value()) {
    const auto & review = *withdrawal_review;
    const double travel_target = review.travel_target_m.value_or(
      runtime_.vehicle.geometry.nominal_insertion_depth_m);
    if (reviewed.has_value() || carried_seed.has_value() ||
      !carried_pallet_geometry_.has_value() ||
      review.snapshot_epoch != saved.task_epoch || review.snapshot_revision != saved.revision ||
      review.evidence_record.empty() || !std::isfinite(review.completed_m) ||
      !std::isfinite(travel_target) ||
      travel_target < runtime_.vehicle.geometry.nominal_insertion_depth_m ||
      travel_target > runtime_.mission.acceptance.pickup_correction_max_distance_m ||
      review.completed_m <= 0.0 ||
      review.completed_m > travel_target ||
      ((saved.action_progress == 6U) !=
      (review.completed_m == travel_target)) ||
      (saved.action_progress == 6U && review.current_face.x >=
      runtime_.vehicle.geometry.fork_tip_x_m -
      runtime_.mission.docking_runtime.insertion_evidence.reverse_tolerance_m) ||
      !std::isfinite(review.observed_fork_height_m) ||
      std::abs(review.observed_fork_height_m - runtime_.vehicle.fork.pickup_and_dropoff_height_m) >
      runtime_.vehicle.fork.pickup_dropoff_tolerance_m ||
      !mission_.confirm_lowered_withdrawal_resume(review.pallet_grounded))
    {
      throw std::runtime_error("抽叉复核与当前任务、行程或落地高度不一致");
    }
  }
  if (saved.dropoff_alignment_retry) {
    if (saved.current_step >= saved.plan.size() ||
      saved.plan[saved.current_step].operation != tjy_forklift_mission::MissionOperation::kDropoff ||
      saved.load_state != tjy_forklift_mission::MissionLoadState::kLoaded ||
      saved.recovery_boundary != tjy_forklift_mission::RecoveryBoundary::kReversible ||
      saved.action_progress < 1U || saved.action_progress > 3U)
    {
      throw std::runtime_error("放货重新对齐航向与接触前检查点矛盾");
    }
  }
  derive_actions_for_current_step();
  if (reviewed.has_value()) {
    const auto command = current_command();
    const auto goal = tjy_forklift_docking::make_retreat_clear_goal(
      *plan_.docking,
      {tjy_forklift_docking::DockingPhase::kRetreatClear,
        tjy_forklift_docking::DockingAction::kRetreatClear,
        command.task_epoch, snapshot().revision, command.action_token + 1U, true, false},
      runtime_.vehicle, runtime_.mission);
    auto observed = reviewed->path;
    observed.insertion.mission_epoch = command.task_epoch;
    tjy_forklift_docking::ConstrainedRetreatExecutor geometry(runtime_.vehicle, runtime_.mission);
    const auto start = tjy_forklift_docking::ConstrainedRetreatExecutor::TimePoint{};
    if (!geometry.activate(start) || !geometry.start(*plan_.docking, goal, 1U, start, observed)) {
      throw std::runtime_error("已复核取货路径超出核准几何或不能形成直线退离");
    }
  }
}

SimpleTaskCommand SimpleTaskExecutor::current_command() const noexcept
{
  const auto state = mission_.decision();
  if (state.state == tjy_forklift_mission::MissionState::kOperationalHold ||
    state.state == tjy_forklift_mission::MissionState::kManualReviewHold)
  {
    return {SimpleTaskAction::kHold, state.station_id, state.task_epoch, action_token_};
  }
  if (actions_.empty() || action_index_ >= actions_.size()) {
    return {SimpleTaskAction::kHold, state.station_id, state.task_epoch, action_token_};
  }
  return {transport_height_recheck_pending_ ? SimpleTaskAction::kPrepareTransportHeight :
    actions_[action_index_], state.station_id, state.task_epoch, action_token_};
}

const SimpleTaskPlan & SimpleTaskExecutor::current_plan() const noexcept
{
  return plan_;
}

tjy_forklift_mission::MissionSnapshot SimpleTaskExecutor::snapshot() const
{
  auto output = mission_.snapshot();
  output.carried_pallet_geometry = carried_pallet_geometry_;
  output.dropoff_alignment_retry = dropoff_alignment_retry_ &&
    output.current_step < output.plan.size() &&
    output.plan[output.current_step].operation == tjy_forklift_mission::MissionOperation::kDropoff &&
    output.recovery_boundary == tjy_forklift_mission::RecoveryBoundary::kReversible &&
    output.action_progress >= 1U && output.action_progress <= 3U;
  return output;
}

tjy_forklift_mission::MissionDecision SimpleTaskExecutor::decision() const noexcept
{
  return mission_.decision();
}

bool SimpleTaskExecutor::report_action_succeeded(
  SimpleTaskAction action, std::uint64_t action_token)
{
  const auto expected = current_command();
  if (expected.action == SimpleTaskAction::kHold ||
    expected.action == SimpleTaskAction::kFinalPark ||
    expected.action != action || expected.action_token != action_token)
  {
    return false;
  }

  const bool closes_step = action == SimpleTaskAction::kRetreatClear ||
    action == SimpleTaskAction::kFinalHeadingPivot;
  if (closes_step) {
    if (!complete_current_mission_step()) {
      return false;
    }
    if (mission_.decision().load_state == tjy_forklift_mission::MissionLoadState::kEmpty) {
      carried_pallet_geometry_.reset();
    }
  } else {
    if (action == SimpleTaskAction::kPrepareTransportHeight &&
      !mission_.confirm_transport_height_ready())
    {
      return false;
    }
    if (transport_height_recheck_pending_) {
      transport_height_recheck_pending_ = false;
      return advance_action_token();
    }
    auto completed_actions = static_cast<std::uint32_t>(action_index_ + 1U);
    if (!mission_.report_action_progress(completed_actions)) {
      return false;
    }
    if (action == SimpleTaskAction::kStationPivot && completed_actions < actions_.size() &&
      actions_[completed_actions] == SimpleTaskAction::kPickupOutsideApproach)
    {
      // Start visual correction while the pallet is still far away. Keep the
      // legacy outside-approach index available for old snapshots and recovery.
      // Both progress updates reach disk together through the caller's snapshot.
      ++completed_actions;
      if (!mission_.report_action_progress(completed_actions)) {return false;}
    }
    action_index_ = completed_actions;
    if (action == SimpleTaskAction::kDropoffIngress) {dropoff_alignment_retry_ = false;}
    // Road travel and Pivot can consume the lift's settling margin. Reuse the
    // absolute-height action at the parked ingress handoff, preserving the
    // durable action index and the original map goal for both dropoff stations.
    transport_height_recheck_pending_ = action == SimpleTaskAction::kStationPivot &&
      mission_.decision().load_state == tjy_forklift_mission::MissionLoadState::kLoaded;
  }
  return advance_action_token();
}

bool SimpleTaskExecutor::report_realign_required(
  SimpleTaskAction action, std::uint64_t action_token) noexcept
{
  const auto expected = current_command();
  const auto state = mission_.decision();
  const bool reversible_action = action == SimpleTaskAction::kStationPivot ||
    action == SimpleTaskAction::kFinalReversePivot ||
    action == SimpleTaskAction::kPrecisionApproach ||
    action == SimpleTaskAction::kDropoffIngress;
  if (!reversible_action || expected.action != action ||
    expected.action_token != action_token ||
    state.state != tjy_forklift_mission::MissionState::kAwaitingCompletion ||
    state.recovery_boundary != tjy_forklift_mission::RecoveryBoundary::kReversible ||
    actions_.empty())
  {
    return false;
  }
  std::uint32_t resume_progress = 0U;
  if (action == SimpleTaskAction::kPrecisionApproach) {
    const auto outside = std::find(
      actions_.begin(), actions_.end(), SimpleTaskAction::kPickupOutsideApproach);
    if (outside == actions_.end()) {
      return false;
    }
    resume_progress = static_cast<std::uint32_t>(
      std::distance(actions_.begin(), outside));
  }
  if (action == SimpleTaskAction::kDropoffIngress) {
    if (!plan_.docking.has_value()) {return false;}
    // Height is already verified. Let mature Nav2 correct Pivot position drift
    // at the final approach heading, avoiding another full quarter-turn.
    resume_progress = 1U;
  }
  if (!mission_.rewind_action_progress(resume_progress)) {
    return false;
  }
  action_index_ = resume_progress;
  if (action == SimpleTaskAction::kDropoffIngress) {
    dropoff_alignment_retry_ = true;
    plan_.navigation_pose = plan_.docking->reviewed_alignment_pose;
  }
  return advance_action_token();
}

bool SimpleTaskExecutor::set_operational_hold(bool active) noexcept
{
  if (!mission_.set_operational_hold(active)) {
    return false;
  }
  if (!active && actions_.empty() &&
    mission_.decision().state == tjy_forklift_mission::MissionState::kAwaitingCompletion)
  {
    try {
      derive_actions_for_current_step();
    } catch (...) {
      static_cast<void>(mission_.require_manual_review(
          tjy_forklift_mission::RecoveryBoundary::kInternalFault));
      actions_.clear();
      return false;
    }
  }
  return true;
}

bool SimpleTaskExecutor::observe_physical_state(
  const tjy_forklift_mission::PhysicalState & state) noexcept
{
  return mission_.observe_physical_state(state);
}

bool SimpleTaskExecutor::require_manual_review(
  tjy_forklift_mission::RecoveryBoundary boundary) noexcept
{
  return mission_.require_manual_review(boundary);
}

bool SimpleTaskExecutor::record_carried_pallet_geometry(
  const tjy_forklift_mission::CarriedPalletGeometry & geometry) noexcept
{
  const auto command = current_command();
  if (command.action != SimpleTaskAction::kInsertForks ||
    command.action_token != geometry.insertion_action_token ||
    mission_.decision().load_state != tjy_forklift_mission::MissionLoadState::kLoaded ||
    !std::isfinite(geometry.face_x_m) || !std::isfinite(geometry.face_y_m) ||
    !std::isfinite(geometry.face_yaw_rad))
  {
    return false;
  }
  // The caller commits this measured payload atomically with insertion success.
  carried_pallet_geometry_ = geometry;
  return true;
}

void SimpleTaskExecutor::derive_actions_for_current_step()
{
  const auto mission_state = mission_.decision().state;
  if (mission_state == tjy_forklift_mission::MissionState::kOperationalHold ||
    mission_state == tjy_forklift_mission::MissionState::kManualReviewHold)
  {
    // 恢复保持态时不派生运动计划。current_command()只返回Hold，Owner进程继续
    // 运行并发送PARK；不能因为make_simple_task_plan只接受可逆快照而退出进程。
    plan_ = SimpleTaskPlan{};
    action_index_ = 0U;
    actions_.clear();
    return;
  }
  if (mission_state == tjy_forklift_mission::MissionState::kComplete) {
    // 完整循环结束后的重启仍必须恢复为4号持续PARK，不能再从1号重放任务。
    // 这里保留4号位姿仅供状态展示；FinalPark不再产生任何运动动作。
    plan_ = SimpleTaskPlan{};
    plan_.navigation_pose = runtime_.mission.station_4.navigation_pose;
    action_index_ = 0U;
    actions_ = {SimpleTaskAction::kFinalPark};
    return;
  }
  plan_ = make_simple_task_plan(runtime_, mission_.snapshot());
  if (dropoff_alignment_retry_ && plan_.docking.has_value()) {
    plan_.navigation_pose = plan_.docking->reviewed_alignment_pose;
  }
  const auto step = mission_.decision();
  action_index_ = 0U;
  if (step.operation == tjy_forklift_mission::MissionOperation::kPickup) {
    actions_ = {
      SimpleTaskAction::kNavigate,
      SimpleTaskAction::kStationPivot,
      SimpleTaskAction::kPickupOutsideApproach,
      SimpleTaskAction::kPrecisionApproach,
      SimpleTaskAction::kPrepareForkHeight,
      SimpleTaskAction::kInsertForks,
      SimpleTaskAction::kSetForkHeight,
      SimpleTaskAction::kRetreatClear};
  } else if (step.operation == tjy_forklift_mission::MissionOperation::kDropoff) {
    actions_ = {
      SimpleTaskAction::kPrepareTransportHeight,
      SimpleTaskAction::kNavigate,
      SimpleTaskAction::kStationPivot,
      SimpleTaskAction::kDropoffIngress,
      SimpleTaskAction::kSetForkHeight,
      SimpleTaskAction::kWithdrawForks,
      SimpleTaskAction::kRetreatClear};
  } else if (step.operation == tjy_forklift_mission::MissionOperation::kNavigate &&
    step.station_id == 4U)
  {
    actions_ = {
      SimpleTaskAction::kNavigate,
      SimpleTaskAction::kFinalReversePivot,
      SimpleTaskAction::kFinalReverse,
      SimpleTaskAction::kFinalHeadingPivot};
  } else {
    throw std::runtime_error("简单执行模块收到固定循环之外的任务步骤");
  }
  const auto saved_progress = mission_.snapshot().action_progress;
  if (saved_progress >= actions_.size()) {
    throw std::runtime_error("任务动作检查点超出当前步骤动作表");
  }
  action_index_ = saved_progress;
  if (actions_[action_index_] == SimpleTaskAction::kInsertForks) {
    // 此函数用于重建动作表；正常同进程推进在report_action_succeeded中完成。
    // 快照没有未完成插叉的累计距离。重建时必须沿用既有人工复核状态，
    // 不能把“尚未确认接触”解释为“没有动过”，从新零点重复整段插叉。
    static_cast<void>(mission_.require_manual_review(
        tjy_forklift_mission::RecoveryBoundary::kInternalFault));
    actions_.clear();
  }
}

bool SimpleTaskExecutor::complete_current_mission_step()
{
  const auto before = mission_.decision();
  const auto source = before.operation == tjy_forklift_mission::MissionOperation::kNavigate ?
    tjy_forklift_mission::CompletionSource::kNavigation :
    tjy_forklift_mission::CompletionSource::kLoadTransfer;
  if (!mission_.report_completion({before.station_id, source, before.task_epoch})) {
    return false;
  }
  if (mission_.decision().state == tjy_forklift_mission::MissionState::kComplete) {
    action_index_ = 0U;
    actions_ = {SimpleTaskAction::kFinalPark};
    return true;
  }
  derive_actions_for_current_step();
  return true;
}

bool SimpleTaskExecutor::advance_action_token() noexcept
{
  if (action_token_ == std::numeric_limits<std::uint64_t>::max()) {
    static_cast<void>(mission_.require_manual_review(
        tjy_forklift_mission::RecoveryBoundary::kInternalFault));
    return false;
  }
  ++action_token_;
  return true;
}

const char * simple_task_action_name(SimpleTaskAction action) noexcept
{
  switch (action) {
    case SimpleTaskAction::kNavigate: return "navigate";
    case SimpleTaskAction::kStationPivot: return "station_pivot";
    case SimpleTaskAction::kPickupOutsideApproach: return "pickup_outside_approach";
    case SimpleTaskAction::kPrecisionApproach: return "precision_approach";
    case SimpleTaskAction::kDropoffIngress: return "dropoff_ingress";
    case SimpleTaskAction::kPrepareForkHeight: return "prepare_fork_height";
    case SimpleTaskAction::kPrepareTransportHeight: return "prepare_transport_height";
    case SimpleTaskAction::kInsertForks: return "insert_forks";
    case SimpleTaskAction::kWithdrawForks: return "withdraw_forks";
    case SimpleTaskAction::kSetForkHeight: return "set_fork_height";
    case SimpleTaskAction::kRetreatClear: return "retreat_clear";
    case SimpleTaskAction::kFinalReversePivot: return "final_reverse_pivot";
    case SimpleTaskAction::kFinalReverse: return "final_reverse";
    case SimpleTaskAction::kFinalHeadingPivot: return "final_heading_pivot";
    case SimpleTaskAction::kFinalPark: return "final_park";
    case SimpleTaskAction::kHold: return "hold";
  }
  return "unknown";
}

}  // namespace tjy_forklift_bringup
