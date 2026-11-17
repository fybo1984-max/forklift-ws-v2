#include "tjy_forklift_mission/mission_cycle.hpp"

#include <algorithm>
#include <limits>
#include <stdexcept>
#include <utility>

namespace tjy_forklift_mission
{
namespace
{

bool valid_completion_source(CompletionSource source) noexcept
{
  switch (source) {
    case CompletionSource::kNavigation:
    case CompletionSource::kPrecisionDocking:
    case CompletionSource::kLoadTransfer:
      return true;
    default:
      return false;
  }
}

bool valid_operation(MissionOperation operation) noexcept
{
  switch (operation) {
    case MissionOperation::kNavigate:
    case MissionOperation::kPrecisionDock:
    case MissionOperation::kPickup:
    case MissionOperation::kDropoff:
      return true;
    default:
      return false;
  }
}

bool valid_load_state(MissionLoadState state) noexcept
{
  return state == MissionLoadState::kEmpty || state == MissionLoadState::kLoaded;
}

bool valid_mission_state(MissionState state) noexcept
{
  switch (state) {
    case MissionState::kAwaitingCompletion:
    case MissionState::kOperationalHold:
    case MissionState::kManualReviewHold:
    case MissionState::kComplete:
      return true;
    default:
      return false;
  }
}

bool valid_recovery_boundary(RecoveryBoundary boundary) noexcept
{
  switch (boundary) {
    case RecoveryBoundary::kReversible:
    case RecoveryBoundary::kInsertionInProgress:
    case RecoveryBoundary::kForkContact:
    case RecoveryBoundary::kForkInserted:
    case RecoveryBoundary::kLiftInProgress:
    case RecoveryBoundary::kFeedbackContradiction:
    case RecoveryBoundary::kInternalFault:
      return true;
    default:
      return false;
  }
}

int boundary_rank(RecoveryBoundary boundary) noexcept
{
  switch (boundary) {
    case RecoveryBoundary::kReversible:
      return 0;
    case RecoveryBoundary::kInsertionInProgress:
      return 1;
    case RecoveryBoundary::kForkContact:
      return 2;
    case RecoveryBoundary::kForkInserted:
      return 3;
    case RecoveryBoundary::kLiftInProgress:
      return 4;
    case RecoveryBoundary::kFeedbackContradiction:
      return 5;
    case RecoveryBoundary::kInternalFault:
      return 6;
    default:
      return 5;
  }
}

RecoveryBoundary observed_boundary(const PhysicalState & state) noexcept
{
  if (!state.feedback_consistent || (state.fork_inserted && !state.fork_contact)) {
    return RecoveryBoundary::kFeedbackContradiction;
  }
  if (state.lift_moving) {
    return RecoveryBoundary::kLiftInProgress;
  }
  if (state.fork_inserted) {
    return RecoveryBoundary::kForkInserted;
  }
  if (state.fork_contact) {
    return RecoveryBoundary::kForkContact;
  }
  if (state.insertion_irreversible) {
    return RecoveryBoundary::kInsertionInProgress;
  }
  return RecoveryBoundary::kReversible;
}

bool load_sequence_is_valid(const std::vector<MissionStep> & plan) noexcept
{
  auto load = MissionLoadState::kEmpty;
  for (const auto & step : plan) {
    if (step.operation == MissionOperation::kPickup) {
      if (load != MissionLoadState::kEmpty) {
        return false;
      }
      load = MissionLoadState::kLoaded;
    } else if (step.operation == MissionOperation::kDropoff) {
      if (load != MissionLoadState::kLoaded) {
        return false;
      }
      load = MissionLoadState::kEmpty;
    }
  }
  return true;
}

MissionLoadState load_before_step(
  const std::vector<MissionStep> & plan, std::size_t step) noexcept
{
  auto load = MissionLoadState::kEmpty;
  const auto end = std::min(step, plan.size());
  for (std::size_t index = 0U; index < end; ++index) {
    if (plan[index].operation == MissionOperation::kPickup) {
      load = MissionLoadState::kLoaded;
    } else if (plan[index].operation == MissionOperation::kDropoff) {
      load = MissionLoadState::kEmpty;
    }
  }
  return load;
}

bool completed_dropoff_at(
  const std::vector<MissionStep> & plan, std::size_t current_step,
  std::uint32_t station_id) noexcept
{
  const auto end = std::min(current_step, plan.size());
  for (std::size_t index = 0U; index < end; ++index) {
    if (plan[index].station_id == station_id &&
      plan[index].operation == MissionOperation::kDropoff)
    {
      return true;
    }
  }
  return false;
}

CompletionSource completion_source_for_operation(
  MissionOperation operation) noexcept
{
  switch (operation) {
    case MissionOperation::kNavigate:
      return CompletionSource::kNavigation;
    case MissionOperation::kPrecisionDock:
      return CompletionSource::kPrecisionDocking;
    case MissionOperation::kPickup:
    case MissionOperation::kDropoff:
      return CompletionSource::kLoadTransfer;
    default:
      return static_cast<CompletionSource>(255U);
  }
}

}  // namespace

bool operator==(const MissionStep & lhs, const MissionStep & rhs) noexcept
{
  return lhs.station_id == rhs.station_id &&
         lhs.operation == rhs.operation;
}

MissionCycle::MissionCycle(std::vector<MissionStep> plan)
: plan_(std::move(plan))
{
  if (plan_.empty()) {
    throw std::invalid_argument("mission plan must contain at least one step");
  }
  for (const auto & step : plan_) {
    if (step.station_id == 0U || !valid_operation(step.operation) ||
      !valid_completion_source(completion_source_for_operation(step.operation)))
    {
      throw std::invalid_argument("mission plan contains an invalid step");
    }
  }
  if (!load_sequence_is_valid(plan_)) {
    throw std::invalid_argument("mission plan contains an impossible load sequence");
  }
}

void MissionCycle::increment_revision() noexcept
{
  if (revision_ == std::numeric_limits<std::uint64_t>::max()) {
    state_ = MissionState::kManualReviewHold;
    recovery_boundary_ = RecoveryBoundary::kInternalFault;
    return;
  }
  ++revision_;
}

bool MissionCycle::increment_epoch() noexcept
{
  if (task_epoch_ == std::numeric_limits<std::uint64_t>::max()) {
    enter_manual_review(RecoveryBoundary::kInternalFault);
    return false;
  }
  ++task_epoch_;
  return true;
}

void MissionCycle::enter_manual_review(RecoveryBoundary boundary) noexcept
{
  const bool changed = state_ != MissionState::kManualReviewHold ||
    recovery_boundary_ != boundary;
  state_ = MissionState::kManualReviewHold;
  recovery_boundary_ = boundary;
  if (changed) {
    increment_revision();
  }
}

bool MissionCycle::report_completion(const CompletionEvent & event) noexcept
{
  if (state_ != MissionState::kAwaitingCompletion || current_step_ >= plan_.size()) {
    return false;
  }
  const auto & expected = plan_[current_step_];
  if (event.station_id != expected.station_id ||
    event.source != completion_source_for_operation(expected.operation) ||
    event.task_epoch == 0U || event.task_epoch != task_epoch_)
  {
    return false;
  }

  // Only the transfer owner may close an operation after contact, insertion,
  // or lift motion. Accepting any other completion would silently cross a
  // physical recovery boundary that the mission layer cannot verify.
  if (recovery_boundary_ != RecoveryBoundary::kReversible &&
    event.source != CompletionSource::kLoadTransfer)
  {
    enter_manual_review(recovery_boundary_);
    return false;
  }

  ++current_step_;
  action_progress_ = 0U;
  if (expected.operation == MissionOperation::kPickup) {
    load_state_ = MissionLoadState::kLoaded;
  } else if (expected.operation == MissionOperation::kDropoff) {
    load_state_ = MissionLoadState::kEmpty;
  }
  if (event.source == CompletionSource::kLoadTransfer) {
    recovery_boundary_ = RecoveryBoundary::kReversible;
  }
  if (current_step_ == plan_.size()) {
    state_ = MissionState::kComplete;
  } else {
    static_cast<void>(increment_epoch());
  }
  increment_revision();
  return true;
}

bool MissionCycle::report_action_progress(std::uint32_t completed_actions) noexcept
{
  // 这里确认的是当前活任务已成功完成的下一动作，不是重启后重放。
  // 插叉/升降边界保留在快照中；restore和rewind仍禁止跨该边界自动重试。
  if (state_ != MissionState::kAwaitingCompletion ||
    current_step_ >= plan_.size() ||
    action_progress_ == std::numeric_limits<std::uint32_t>::max() ||
    completed_actions != action_progress_ + 1U)
  {
    return false;
  }
  action_progress_ = completed_actions;
  increment_revision();
  return state_ != MissionState::kManualReviewHold;
}

bool MissionCycle::rewind_action_progress(std::uint32_t completed_actions) noexcept
{
  if (state_ != MissionState::kAwaitingCompletion ||
    recovery_boundary_ != RecoveryBoundary::kReversible ||
    current_step_ >= plan_.size() || completed_actions >= action_progress_)
  {
    return false;
  }
  action_progress_ = completed_actions;
  increment_revision();
  return state_ != MissionState::kManualReviewHold;
}

bool MissionCycle::set_operational_hold(bool active) noexcept
{
  if (state_ == MissionState::kManualReviewHold || state_ == MissionState::kComplete) {
    return false;
  }
  const auto desired = active ?
    MissionState::kOperationalHold : MissionState::kAwaitingCompletion;
  if (state_ != desired) {
    state_ = desired;
    increment_revision();
  }
  return true;
}

bool MissionCycle::observe_physical_state(const PhysicalState & state) noexcept
{
  const auto observed = observed_boundary(state);
  const auto active_operation = current_step_ < plan_.size() ?
    plan_[current_step_].operation : MissionOperation::kNavigate;

  // Once pickup can physically enclose a pallet, the larger footprint is the
  // only safe context even before the transfer result is complete. Dropoff
  // remains loaded until verified completion.
  if (active_operation == MissionOperation::kPickup &&
    (state.insertion_irreversible || state.fork_contact ||
    state.fork_inserted || state.lift_moving ||
    !state.feedback_consistent))
  {
    load_state_ = MissionLoadState::kLoaded;
  }
  if (observed == RecoveryBoundary::kFeedbackContradiction) {
    enter_manual_review(observed);
    return false;
  }
  if (state_ == MissionState::kManualReviewHold) {
    return false;
  }

  if (observed != RecoveryBoundary::kReversible &&
    active_operation != MissionOperation::kPickup &&
    active_operation != MissionOperation::kDropoff)
  {
    enter_manual_review(observed);
    return false;
  }

  // Once an irreversible condition has been seen, later benign feedback does
  // not erase it. Only a verified transfer completion closes that boundary.
  if (boundary_rank(observed) > boundary_rank(recovery_boundary_)) {
    recovery_boundary_ = observed;
    increment_revision();
  }
  return true;
}

bool MissionCycle::require_manual_review(RecoveryBoundary boundary) noexcept
{
  if (state_ == MissionState::kComplete) {
    return false;
  }
  if (!valid_recovery_boundary(boundary) || boundary == RecoveryBoundary::kReversible) {
    boundary = RecoveryBoundary::kInternalFault;
  }
  enter_manual_review(boundary);
  return true;
}

bool MissionCycle::confirm_before_contact_recovery(
  std::uint32_t completed_actions, bool supported_transport_load_reviewed) noexcept
{
  const bool software_hold = state_ == MissionState::kManualReviewHold &&
    recovery_boundary_ == RecoveryBoundary::kInternalFault;
  const bool reversible = recovery_boundary_ == RecoveryBoundary::kReversible &&
    (state_ == MissionState::kAwaitingCompletion || state_ == MissionState::kOperationalHold);
  const bool reviewed_transport_lift = supported_transport_load_reviewed &&
    state_ == MissionState::kManualReviewHold &&
    recovery_boundary_ == RecoveryBoundary::kLiftInProgress;
  // 接触前中断插叉没有持久化的累计行程；现场确认后仅退回当前取货步骤的
  // 对齐起点，不从新的零点继续插叉，也不清除已完成放货站的禁行事实。
  const bool restart_alignment = completed_actions == 0U && action_progress_ > 0U &&
    (software_hold || reversible);
  const bool confirmed_checkpoint = software_hold && completed_actions >= action_progress_;
  if (current_step_ >= plan_.size()) {return false;}
  const bool pickup_checkpoint = plan_[current_step_].operation == MissionOperation::kPickup &&
    load_state_ == MissionLoadState::kEmpty && (restart_alignment || confirmed_checkpoint);
  // Restored loaded travel rechecks the same absolute height before navigation,
  // Pivot or ingress. A supported-load review retains that exact pre-lowering
  // checkpoint, without skipping actions or replaying load transfer.
  const bool dropoff_checkpoint = (software_hold || reviewed_transport_lift) &&
    plan_[current_step_].operation == MissionOperation::kDropoff &&
    load_state_ == MissionLoadState::kLoaded &&
    action_progress_ >= 1U && action_progress_ <= 3U &&
    completed_actions == action_progress_;
  // Empty transport has no contact geometry to replay. Its reverse positioning
  // also uses an absolute endpoint from fresh localization, not a reset travel
  // counter. A software review retains that exact action, without skipping the
  // remaining reverse or final heading Pivot. Contact boundaries stay blocked.
  const bool navigation_checkpoint = software_hold &&
    plan_[current_step_].operation == MissionOperation::kNavigate &&
    load_state_ == MissionLoadState::kEmpty && action_progress_ <= 2U &&
    completed_actions == action_progress_;
  if ((!pickup_checkpoint && !dropoff_checkpoint && !navigation_checkpoint) ||
    revision_ == std::numeric_limits<std::uint64_t>::max())
  {
    return false;
  }
  action_progress_ = completed_actions;
  state_ = MissionState::kAwaitingCompletion;
  recovery_boundary_ = RecoveryBoundary::kReversible;
  ++revision_;
  return true;
}

bool MissionCycle::confirm_manual_pickup_reset(
  bool forks_clear, bool vehicle_empty, bool pallet_grounded_at_pickup) noexcept
{
  if (!forks_clear || !vehicle_empty || !pallet_grounded_at_pickup ||
    current_step_ >= plan_.size() || load_state_ != MissionLoadState::kLoaded ||
    task_epoch_ == std::numeric_limits<std::uint64_t>::max() ||
    revision_ == std::numeric_limits<std::uint64_t>::max())
  {
    return false;
  }
  const bool interrupted_pickup = state_ == MissionState::kManualReviewHold &&
    plan_[current_step_].operation == MissionOperation::kPickup && action_progress_ > 0U &&
    (recovery_boundary_ == RecoveryBoundary::kInsertionInProgress ||
    recovery_boundary_ == RecoveryBoundary::kForkContact ||
    recovery_boundary_ == RecoveryBoundary::kForkInserted ||
    recovery_boundary_ == RecoveryBoundary::kLiftInProgress);
  // The operator may return a just-picked pallet to its source before the
  // loaded navigation begins. Undo only that adjacent pickup after all three
  // physical facts are confirmed, retaining every earlier completed dropoff.
  const bool returned_pickup = state_ == MissionState::kAwaitingCompletion &&
    recovery_boundary_ == RecoveryBoundary::kReversible && action_progress_ <= 1U &&
    plan_[current_step_].operation == MissionOperation::kDropoff && current_step_ > 0U &&
    plan_[current_step_ - 1U].operation == MissionOperation::kPickup;
  if (!interrupted_pickup && !returned_pickup) {
    return false;
  }
  if (returned_pickup) {
    --current_step_;
  }
  action_progress_ = 0U;
  load_state_ = MissionLoadState::kEmpty;
  recovery_boundary_ = RecoveryBoundary::kReversible;
  state_ = MissionState::kAwaitingCompletion;
  ++task_epoch_;
  ++revision_;
  return true;
}

bool MissionCycle::confirm_loaded_pickup_retreat(
  bool supported_pallet, bool reviewed_height_valid) noexcept
{
  if (!supported_pallet || !reviewed_height_valid ||
    state_ != MissionState::kManualReviewHold || current_step_ >= plan_.size() ||
    plan_[current_step_].operation != MissionOperation::kPickup ||
    (action_progress_ != 6U && action_progress_ != 7U) ||
    load_state_ != MissionLoadState::kLoaded ||
    recovery_boundary_ != RecoveryBoundary::kLiftInProgress ||
    task_epoch_ == std::numeric_limits<std::uint64_t>::max() ||
    revision_ == std::numeric_limits<std::uint64_t>::max())
  {
    return false;
  }
  // A supported load can slowly settle while the program is off. Revalidate the
  // absolute transport-height target through the existing lift action before
  // retreat. Insertion stays complete and the irreversible boundary is retained.
  action_progress_ = 6U;
  state_ = MissionState::kAwaitingCompletion;
  ++task_epoch_;
  ++revision_;
  return true;
}

bool MissionCycle::confirm_lowered_withdrawal_resume(bool pallet_grounded) noexcept
{
  if (!pallet_grounded || state_ != MissionState::kManualReviewHold ||
    current_step_ >= plan_.size() ||
    plan_[current_step_].operation != MissionOperation::kDropoff ||
    (action_progress_ != 5U && action_progress_ != 6U) ||
    load_state_ != MissionLoadState::kLoaded ||
    recovery_boundary_ != RecoveryBoundary::kLiftInProgress ||
    task_epoch_ == std::numeric_limits<std::uint64_t>::max() ||
    revision_ == std::numeric_limits<std::uint64_t>::max())
  {
    return false;
  }
  // Lowering is complete, but fork clearance remains unproven. Preserve the
  // irreversible boundary and action index until the remaining travel closes.
  state_ = MissionState::kAwaitingCompletion;
  ++task_epoch_;
  ++revision_;
  return true;
}

bool MissionCycle::confirm_transport_height_ready() noexcept
{
  if (state_ != MissionState::kAwaitingCompletion || current_step_ >= plan_.size() ||
    plan_[current_step_].operation != MissionOperation::kDropoff || action_progress_ > 3U ||
    load_state_ != MissionLoadState::kLoaded ||
    (recovery_boundary_ != RecoveryBoundary::kReversible &&
    recovery_boundary_ != RecoveryBoundary::kLiftInProgress))
  {
    return false;
  }
  recovery_boundary_ = RecoveryBoundary::kReversible;
  increment_revision();
  return state_ == MissionState::kAwaitingCompletion;
}

bool MissionCycle::start_new_empty_field_mission() noexcept
{
  if (state_ != MissionState::kComplete || current_step_ != plan_.size() ||
    recovery_boundary_ != RecoveryBoundary::kReversible ||
    load_state_ != MissionLoadState::kEmpty)
  {
    return false;
  }
  if (task_epoch_ == std::numeric_limits<std::uint64_t>::max() ||
    revision_ == std::numeric_limits<std::uint64_t>::max())
  {
    enter_manual_review(RecoveryBoundary::kInternalFault);
    return false;
  }
  ++task_epoch_;
  ++revision_;
  current_step_ = 0U;
  action_progress_ = 0U;
  state_ = MissionState::kAwaitingCompletion;
  recovery_boundary_ = RecoveryBoundary::kReversible;
  load_state_ = MissionLoadState::kEmpty;
  return true;
}

MissionSnapshot MissionCycle::snapshot() const
{
  return {
    plan_, current_step_, action_progress_, task_epoch_, revision_, state_, recovery_boundary_,
    load_state_, std::nullopt};
}

bool MissionCycle::pristine_for_restore() const noexcept
{
  return !restore_attempted_ && current_step_ == 0U && task_epoch_ == 1U &&
         action_progress_ == 0U &&
         revision_ == 0U && state_ == MissionState::kAwaitingCompletion &&
         recovery_boundary_ == RecoveryBoundary::kReversible &&
         load_state_ == MissionLoadState::kEmpty;
}

bool MissionCycle::restore(const MissionSnapshot & saved) noexcept
{
  if (!pristine_for_restore()) {
    restore_attempted_ = true;
    enter_manual_review(RecoveryBoundary::kInternalFault);
    return false;
  }
  restore_attempted_ = true;

  const bool complete_shape = saved.state == MissionState::kComplete &&
    saved.current_step == plan_.size() && saved.action_progress == 0U;
  const bool active_shape = saved.state != MissionState::kComplete &&
    saved.current_step < plan_.size();
  const auto baseline_load = load_before_step(plan_, saved.current_step);
  const bool active_pickup_with_contact = saved.current_step < plan_.size() &&
    plan_[saved.current_step].operation == MissionOperation::kPickup &&
    saved.recovery_boundary != RecoveryBoundary::kReversible &&
    saved.load_state == MissionLoadState::kLoaded;
  if (saved.plan != plan_ || saved.task_epoch == 0U ||
    !valid_mission_state(saved.state) ||
    !valid_recovery_boundary(saved.recovery_boundary) ||
    !valid_load_state(saved.load_state) ||
    (saved.load_state != baseline_load && !active_pickup_with_contact) ||
    (!complete_shape && !active_shape))
  {
    enter_manual_review(RecoveryBoundary::kInternalFault);
    return false;
  }

  current_step_ = saved.current_step;
  action_progress_ = saved.action_progress;
  task_epoch_ = saved.task_epoch;
  revision_ = saved.revision;
  state_ = saved.state;
  recovery_boundary_ = saved.recovery_boundary;
  load_state_ = saved.load_state;

  if (state_ != MissionState::kComplete) {
    static_cast<void>(increment_epoch());
  }
  if (recovery_boundary_ != RecoveryBoundary::kReversible ||
    state_ == MissionState::kManualReviewHold)
  {
    enter_manual_review(recovery_boundary_);
  } else {
    increment_revision();
  }
  return true;
}

MissionDecision MissionCycle::decision() const noexcept
{
  const bool has_active_step = current_step_ < plan_.size();
  const bool replay_allowed = state_ == MissionState::kAwaitingCompletion &&
    recovery_boundary_ == RecoveryBoundary::kReversible;
  MissionDecision output{
    state_, current_step_, plan_.size(),
    has_active_step ? plan_[current_step_].station_id : 0U,
    has_active_step ? plan_[current_step_].operation : MissionOperation::kNavigate,
    has_active_step ? completion_source_for_operation(plan_[current_step_].operation) :
    CompletionSource::kNavigation,
    task_epoch_, revision_, recovery_boundary_, load_state_, has_active_step,
    replay_allowed, false};
  output.station_2_keepout_active = completed_dropoff_at(plan_, current_step_, 2U);
  output.station_3_keepout_active = completed_dropoff_at(plan_, current_step_, 3U);
  return output;
}

}  // namespace tjy_forklift_mission
