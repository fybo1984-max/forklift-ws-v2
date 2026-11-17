#include "tjy_forklift_hardware/fork_height_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace tjy_forklift_hardware
{
namespace
{

bool finite_positive(double value)
{
  return std::isfinite(value) && value > 0.0;
}

bool same_configured_value(double left, double right)
{
  const double scale = std::max({1.0, std::abs(left), std::abs(right)});
  return std::abs(left - right) <=
         8.0 * std::numeric_limits<double>::epsilon() * scale;
}

bool is_motion_action(DriveLiftAction action)
{
  return action == DriveLiftAction::kLiftUp || action == DriveLiftAction::kLiftDown;
}

}  // namespace

ForkHeightController::ForkHeightController(ForkHeightControllerConfig config)
: config_(config)
{
  if (!std::isfinite(config_.feedback_valid_min_m) ||
    !std::isfinite(config_.feedback_valid_max_m) ||
    !std::isfinite(config_.pickup_dropoff_target_m) ||
    !std::isfinite(config_.transport_target_m) ||
    config_.feedback_valid_min_m < 0.0 ||
    config_.feedback_valid_min_m >= config_.pickup_dropoff_target_m ||
    config_.pickup_dropoff_target_m >= config_.transport_target_m ||
    config_.transport_target_m >= config_.feedback_valid_max_m ||
    !finite_positive(config_.pickup_dropoff_tolerance_m) ||
    !finite_positive(config_.transport_tolerance_m) ||
    !finite_positive(config_.settle_lower_tolerance_m) ||
    !finite_positive(config_.settle_upper_tolerance_m) ||
    config_.pickup_dropoff_tolerance_m > config_.settle_lower_tolerance_m ||
    config_.transport_tolerance_m > config_.settle_lower_tolerance_m ||
    config_.settle_lower_tolerance_m > config_.settle_upper_tolerance_m ||
    !finite_positive(config_.settle_stability_delta_m) ||
    config_.settle_stability_delta_m > config_.pickup_dropoff_tolerance_m ||
    config_.pickup_dropoff_target_m - config_.settle_lower_tolerance_m <
    config_.feedback_valid_min_m ||
    config_.transport_target_m + config_.settle_upper_tolerance_m >
    config_.feedback_valid_max_m ||
    config_.lift_up_demand == 0U ||
    config_.lift_up_demand > std::numeric_limits<std::uint8_t>::max() ||
    config_.lift_down_demand == 0U ||
    config_.lift_down_demand > std::numeric_limits<std::uint8_t>::max() ||
    config_.intent_timeout <= std::chrono::nanoseconds::zero() ||
    config_.feedback_timeout <= std::chrono::nanoseconds::zero() ||
    config_.settle_duration <= std::chrono::nanoseconds::zero() ||
    config_.motion_timeout <= config_.settle_duration)
  {
    throw std::invalid_argument("fork-height controller configuration is unsafe");
  }
}

bool ForkHeightController::accept_time(MonotonicTime now) noexcept
{
  if (last_event_at_.has_value() && now < *last_event_at_) {
    latch(ForkHeightFault::kTimeRegression);
    return false;
  }
  last_event_at_ = now;
  return true;
}

bool ForkHeightController::observe_height(
  double height_m, std::uint64_t feedback_revision,
  MonotonicTime received_at) noexcept
{
  if (!accept_time(received_at)) {
    return false;
  }
  if (!std::isfinite(height_m) || height_m < config_.feedback_valid_min_m ||
    height_m > config_.feedback_valid_max_m)
  {
    latch(ForkHeightFault::kFeedbackOutOfRange);
    return false;
  }
  if (feedback_revision == 0U ||
    (latest_feedback_revision_ != 0U && feedback_revision <= latest_feedback_revision_))
  {
    latch(ForkHeightFault::kFeedbackRevisionRegression);
    return false;
  }

  const bool feedback_gap = latest_feedback_at_.has_value() &&
    (state_ == ForkHeightState::kMovingUp ||
    state_ == ForkHeightState::kMovingDown ||
    state_ == ForkHeightState::kOperationalHold ||
    state_ == ForkHeightState::kSettling) &&
    received_at - *latest_feedback_at_ >= config_.feedback_timeout;
  const double previous_height_m = latest_height_m_.value_or(height_m);
  latest_height_m_ = height_m;
  latest_feedback_at_ = received_at;
  latest_feedback_revision_ = feedback_revision;
  if (feedback_gap) {
    // A late valid frame cannot erase an earlier period in which lift position
    // was unknowable while an operation was active.
    latch(ForkHeightFault::kFeedbackStale);
    return false;
  }
  evaluate_active_feedback(previous_height_m, received_at);
  return state_ != ForkHeightState::kManualReviewHold;
}

ForkHeightRequestResult ForkHeightController::request(
  const ForkHeightRequest & request,
  const ForkHeightAdmission & admission,
  MonotonicTime now) noexcept
{
  if (!accept_time(now)) {
    return ForkHeightRequestResult::kRejectedReviewRequired;
  }
  if (state_ == ForkHeightState::kManualReviewHold) {
    return ForkHeightRequestResult::kRejectedReviewRequired;
  }

  const bool operation_active = state_ == ForkHeightState::kMovingUp ||
    state_ == ForkHeightState::kMovingDown ||
    state_ == ForkHeightState::kOperationalHold ||
    state_ == ForkHeightState::kSettling;
  if (operation_active && !feedback_is_fresh(now)) {
    latch(ForkHeightFault::kFeedbackStale);
    return ForkHeightRequestResult::kRejectedReviewRequired;
  }
  if (operation_active && active_motion_elapsed(now) >= config_.motion_timeout) {
    latch(ForkHeightFault::kMotionTimeout);
    return ForkHeightRequestResult::kRejectedReviewRequired;
  }
  if (operation_active && admission.irreversible_fault) {
    latch(ForkHeightFault::kHardwareFault);
    return ForkHeightRequestResult::kRejectedReviewRequired;
  }
  if (operation_active && admission.reversible_hold_reason.has_value()) {
    enter_operational_hold(*admission.reversible_hold_reason, now);
  } else if (operation_active && !admission_ready(admission)) {
    latch(ForkHeightFault::kHardwareFault);
    return ForkHeightRequestResult::kRejectedReviewRequired;
  }
  double maximum_tolerance_m = 0.0;
  if (request.authority_epoch == 0U || request.sequence == 0U ||
    !is_supported_target(request.target_height_m, &maximum_tolerance_m) ||
    !finite_positive(request.control_tolerance_m) ||
    request.control_tolerance_m > maximum_tolerance_m)
  {
    if (operation_active) {
      latch(ForkHeightFault::kRequestConflict);
      return ForkHeightRequestResult::kRejectedReviewRequired;
    }
    return ForkHeightRequestResult::kRejectedInvalidRequest;
  }

  const bool operation_exists = active_epoch_ != 0U &&
    (state_ == ForkHeightState::kMovingUp ||
    state_ == ForkHeightState::kMovingDown ||
    state_ == ForkHeightState::kOperationalHold ||
    state_ == ForkHeightState::kSettling ||
    state_ == ForkHeightState::kSucceeded ||
    state_ == ForkHeightState::kCancelled);
  if (operation_exists && request.authority_epoch == active_epoch_) {
    if (!same_configured_value(request.target_height_m, target_height_m_) ||
      !same_configured_value(request.control_tolerance_m, control_tolerance_m_))
    {
      latch(ForkHeightFault::kRequestConflict);
      return ForkHeightRequestResult::kRejectedReviewRequired;
    }
    if (request.sequence < active_sequence_) {
      if (operation_active) {
        latch(ForkHeightFault::kRequestConflict);
        return ForkHeightRequestResult::kRejectedReviewRequired;
      }
      return ForkHeightRequestResult::kRejectedReplay;
    }
    if (request.sequence == active_sequence_) {
      return ForkHeightRequestResult::kIdempotent;
    }
    active_sequence_ = request.sequence;
    last_intent_at_ = now;
    if (state_ == ForkHeightState::kOperationalHold && admission_ready(admission) &&
      feedback_is_fresh(now) && !resume_from_operational_hold(now))
    {
      return ForkHeightRequestResult::kRejectedReviewRequired;
    }
    return ForkHeightRequestResult::kLeaseRefreshed;
  }

  if (state_ == ForkHeightState::kMovingUp ||
    state_ == ForkHeightState::kMovingDown ||
    state_ == ForkHeightState::kOperationalHold ||
    state_ == ForkHeightState::kSettling)
  {
    latch(ForkHeightFault::kRequestConflict);
    return ForkHeightRequestResult::kRejectedReviewRequired;
  }
  if (request.authority_epoch <= highest_epoch_) {
    return ForkHeightRequestResult::kRejectedEpoch;
  }
  if (!admission_ready(admission)) {
    return ForkHeightRequestResult::kRejectedAdmission;
  }
  if (!latest_height_m_.has_value() || !latest_feedback_at_.has_value()) {
    return ForkHeightRequestResult::kRejectedFeedbackUnavailable;
  }
  if (!feedback_is_fresh(now)) {
    return ForkHeightRequestResult::kRejectedFeedbackStale;
  }
  if (expected_group_.has_value()) {
    latch(ForkHeightFault::kHardwareFault);
    return ForkHeightRequestResult::kRejectedReviewRequired;
  }

  highest_epoch_ = request.authority_epoch;
  active_epoch_ = request.authority_epoch;
  active_sequence_ = request.sequence;
  last_intent_at_ = now;
  target_height_m_ = request.target_height_m;
  control_tolerance_m_ = request.control_tolerance_m;
  settle_started_at_.reset();
  settle_reference_height_m_.reset();
  motion_started_at_.reset();
  accumulated_motion_time_ = std::chrono::nanoseconds::zero();
  ever_commanded_motion_ = false;
  fault_ = ForkHeightFault::kNone;
  held_state_ = ForkHeightState::kIdle;
  operational_hold_reason_.reset();

  const double error_m = target_height_m_ - *latest_height_m_;
  // The raised pallet can settle slowly during transport. Aim an upward
  // transport request at its nominal YAML height so the full downward
  // acceptance margin remains available after the pump stops.
  const bool below_transport_target =
    same_configured_value(target_height_m_, config_.transport_target_m) && error_m > 0.0;
  if (error_m > control_tolerance_m_ || below_transport_target) {
    locked_direction_ = ForkHeightDirection::kUp;
    state_ = ForkHeightState::kMovingUp;
    return ForkHeightRequestResult::kAccepted;
  }
  if (error_m < -control_tolerance_m_) {
    locked_direction_ = ForkHeightDirection::kDown;
    state_ = ForkHeightState::kMovingDown;
    return ForkHeightRequestResult::kAccepted;
  }

  locked_direction_ = ForkHeightDirection::kNone;
  state_ = ForkHeightState::kSettling;
  settle_started_at_ = now;
  settle_reference_height_m_ = latest_height_m_;
  return ForkHeightRequestResult::kAlreadyAtTarget;
}

ForkHeightCommand ForkHeightController::step(
  const ForkHeightAdmission & admission, MonotonicTime now) noexcept
{
  if (!accept_time(now)) {
    return command();
  }
  const bool operation_active = state_ == ForkHeightState::kMovingUp ||
    state_ == ForkHeightState::kMovingDown ||
    state_ == ForkHeightState::kOperationalHold ||
    state_ == ForkHeightState::kSettling;
  if (operation_active && !feedback_is_fresh(now)) {
    latch(ForkHeightFault::kFeedbackStale);
    return command();
  }
  if (operation_active && active_motion_elapsed(now) >= config_.motion_timeout) {
    latch(ForkHeightFault::kMotionTimeout);
    return command();
  }
  if (operation_active && admission.irreversible_fault) {
    latch(ForkHeightFault::kHardwareFault);
    return command();
  }
  if (operation_active && admission.reversible_hold_reason.has_value()) {
    enter_operational_hold(*admission.reversible_hold_reason, now);
    return command();
  }
  if (operation_active && !admission_ready(admission)) {
    // A dropped gate without an explicit reversible cause is contradictory;
    // resuming it automatically would make the failure mode unknowable.
    latch(ForkHeightFault::kHardwareFault);
    return command();
  }
  if (operation_active &&
    (!last_intent_at_.has_value() || now - *last_intent_at_ >= config_.intent_timeout))
  {
    enter_operational_hold(ForkHeightOperationalHoldReason::kIntentLease, now);
    return command();
  }
  if (state_ == ForkHeightState::kSettling && settle_started_at_.has_value() &&
    now - *settle_started_at_ >= config_.settle_duration)
  {
    state_ = ForkHeightState::kSucceeded;
  }
  return command();
}

bool ForkHeightController::enter_operational_hold(
  ForkHeightOperationalHoldReason reason, MonotonicTime now) noexcept
{
  if (!accept_time(now)) {
    return false;
  }
  if (state_ == ForkHeightState::kOperationalHold) {
    operational_hold_reason_ = reason;
    return true;
  }
  if (state_ != ForkHeightState::kMovingUp &&
    state_ != ForkHeightState::kMovingDown && state_ != ForkHeightState::kSettling)
  {
    return false;
  }
  held_state_ = state_;
  pause_motion_timer(now);
  settle_started_at_.reset();
  state_ = ForkHeightState::kOperationalHold;
  operational_hold_reason_ = reason;
  return true;
}

bool ForkHeightController::bind_expected_group(
  const DriveLiftGroupBinding & binding, MonotonicTime now) noexcept
{
  if (!accept_time(now)) {
    return false;
  }
  const DriveLiftAction expected = locked_direction_ == ForkHeightDirection::kUp ?
    DriveLiftAction::kLiftUp : DriveLiftAction::kLiftDown;
  const std::uint16_t expected_demand = expected == DriveLiftAction::kLiftUp ?
    config_.lift_up_demand : config_.lift_down_demand;
  if (binding.group_token == 0U || !is_motion_action(binding.identity.action) ||
    (state_ != ForkHeightState::kMovingUp && state_ != ForkHeightState::kMovingDown) ||
    binding.identity.authority_epoch != active_epoch_ ||
    binding.identity.sequence != active_sequence_ ||
    binding.identity.action != expected || binding.identity.demand != expected_demand)
  {
    latch(ForkHeightFault::kHardwareFault);
    return false;
  }
  if (expected_group_.has_value()) {
    if (*expected_group_ == binding) {
      return true;
    }
    latch(ForkHeightFault::kHardwareFault);
    return false;
  }
  expected_group_ = binding;
  return true;
}

bool ForkHeightController::accept_group_completion(
  const DriveLiftGroupCompletion & completion) noexcept
{
  if (!accept_time(completion.completed_at)) {
    return false;
  }
  if (!expected_group_.has_value() || completion.group_token == 0U ||
    completion.group_token != expected_group_->group_token ||
    !(completion.identity == expected_group_->identity))
  {
    latch(ForkHeightFault::kHardwareFault);
    return false;
  }

  expected_group_.reset();
  const std::uint8_t action_index = completion.identity.action ==
    DriveLiftAction::kLiftUp ? 1U : 2U;
  const bool success_shape = completion.outcome == DriveLiftGroupOutcome::kSucceeded &&
    completion.successful_frame_count == 3U && completion.action_may_have_applied;
  const bool before_action_shape =
    completion.outcome == DriveLiftGroupOutcome::kAbortedBeforeAction &&
    completion.successful_frame_count <= action_index &&
    !completion.action_may_have_applied;
  const bool after_action_shape =
    completion.outcome == DriveLiftGroupOutcome::kAbortedAfterAction &&
    completion.successful_frame_count >= action_index &&
    completion.action_may_have_applied;
  const bool send_failure_shape =
    completion.outcome == DriveLiftGroupOutcome::kSendFailed &&
    completion.successful_frame_count < 3U &&
    completion.action_may_have_applied ==
    (completion.successful_frame_count >= action_index);
  if (completion.successful_frame_count > 3U ||
    (completion.outcome == DriveLiftGroupOutcome::kSucceeded && !success_shape) ||
    (completion.outcome == DriveLiftGroupOutcome::kAbortedBeforeAction &&
    !before_action_shape) ||
    (completion.outcome == DriveLiftGroupOutcome::kAbortedAfterAction &&
    !after_action_shape) ||
    (completion.outcome == DriveLiftGroupOutcome::kSendFailed &&
    !send_failure_shape))
  {
    latch(ForkHeightFault::kHardwareFault);
    return false;
  }

  switch (completion.outcome) {
    case DriveLiftGroupOutcome::kSucceeded:
      // Height feedback may enter settling between the pump frame and the
      // same group's final zero-traction STOP. An exact successful receipt
      // closes that group; it must neither restart the pump timer nor turn a
      // verified normal stop into a hardware fault. Other hold states reject it.
      if (state_ == ForkHeightState::kSettling &&
        completion.identity.action == DriveLiftAction::kLiftUp &&
        feedback_is_fresh(completion.completed_at) && latest_height_m_.has_value() &&
        in_settle_band(*latest_height_m_))
      {
        ever_commanded_motion_ = true;
        return true;
      }
      if (state_ != ForkHeightState::kMovingUp && state_ != ForkHeightState::kMovingDown) {
        latch(ForkHeightFault::kHardwareFault);
        return false;
      }
      ever_commanded_motion_ = true;
      if (!motion_started_at_.has_value()) {
        motion_started_at_ = completion.completed_at;
      }
      return true;
    case DriveLiftGroupOutcome::kAbortedBeforeAction:
      if (state_ == ForkHeightState::kMovingUp || state_ == ForkHeightState::kMovingDown) {
        latch(ForkHeightFault::kHardwareFault);
        return false;
      }
      return true;
    case DriveLiftGroupOutcome::kSendFailed:
      latch(ForkHeightFault::kSendFailure);
      return false;
    case DriveLiftGroupOutcome::kAbortedAfterAction:
    case DriveLiftGroupOutcome::kInternalFault:
      latch(ForkHeightFault::kHardwareFault);
      return false;
  }
  latch(ForkHeightFault::kHardwareFault);
  return false;
}

bool ForkHeightController::report_hardware_fault(MonotonicTime now) noexcept
{
  if (!accept_time(now)) {
    return false;
  }
  latch(ForkHeightFault::kHardwareFault);
  return false;
}

bool ForkHeightController::cancel(
  std::uint64_t authority_epoch, MonotonicTime now) noexcept
{
  if (!accept_time(now) || active_epoch_ == 0U || authority_epoch != active_epoch_ ||
    (state_ != ForkHeightState::kMovingUp &&
    state_ != ForkHeightState::kMovingDown &&
    state_ != ForkHeightState::kOperationalHold &&
    state_ != ForkHeightState::kSettling))
  {
    return false;
  }
  pause_motion_timer(now);
  if (ever_commanded_motion_) {
    latch(ForkHeightFault::kCancelledAfterMotion);
    return false;
  }
  state_ = ForkHeightState::kCancelled;
  settle_started_at_.reset();
  operational_hold_reason_.reset();
  return true;
}

ForkHeightState ForkHeightController::state() const noexcept
{
  return state_;
}

ForkHeightFault ForkHeightController::fault() const noexcept
{
  return fault_;
}

std::optional<DriveLiftGroupBinding> ForkHeightController::expected_group() const noexcept
{
  return expected_group_;
}

bool ForkHeightController::admission_ready(
  const ForkHeightAdmission & admission) const noexcept
{
  return admission.dual_owner_ready && admission.safety_permit_fresh &&
         admission.stationary_feedback_fresh && admission.stationary &&
         admission.controller_fault_clear && admission.hardware_health_ready &&
         !admission.reversible_hold_reason.has_value() && !admission.irreversible_fault;
}

bool ForkHeightController::feedback_is_fresh(MonotonicTime now) const noexcept
{
  return latest_feedback_at_.has_value() && now >= *latest_feedback_at_ &&
         now - *latest_feedback_at_ < config_.feedback_timeout;
}

bool ForkHeightController::in_control_band(double height_m) const noexcept
{
  const bool raising_transport = locked_direction_ == ForkHeightDirection::kUp &&
    same_configured_value(target_height_m_, config_.transport_target_m);
  return std::abs(height_m - target_height_m_) <= control_tolerance_m_ &&
         (!raising_transport || height_m >= target_height_m_);
}

bool ForkHeightController::in_settle_band(double height_m) const noexcept
{
  return height_m >= target_height_m_ - config_.settle_lower_tolerance_m &&
         height_m <= target_height_m_ + config_.settle_upper_tolerance_m;
}

bool ForkHeightController::is_supported_target(
  double target_m, double * maximum_tolerance_m) const noexcept
{
  if (!std::isfinite(target_m) || maximum_tolerance_m == nullptr) {
    return false;
  }
  if (same_configured_value(target_m, config_.pickup_dropoff_target_m)) {
    *maximum_tolerance_m = config_.pickup_dropoff_tolerance_m;
    return true;
  }
  if (same_configured_value(target_m, config_.transport_target_m)) {
    *maximum_tolerance_m = config_.transport_tolerance_m;
    return true;
  }
  return false;
}

void ForkHeightController::evaluate_active_feedback(
  double previous_height_m, MonotonicTime received_at) noexcept
{
  if (state_ != ForkHeightState::kMovingUp &&
    state_ != ForkHeightState::kMovingDown &&
    state_ != ForkHeightState::kOperationalHold &&
    state_ != ForkHeightState::kSettling)
  {
    return;
  }
  const double height_m = *latest_height_m_;
  const bool held = state_ == ForkHeightState::kOperationalHold;
  const ForkHeightState evaluated_state = held ? held_state_ : state_;
  const bool moving = evaluated_state == ForkHeightState::kMovingUp ||
    evaluated_state == ForkHeightState::kMovingDown;
  if (moving && ((locked_direction_ == ForkHeightDirection::kUp &&
    height_m > target_height_m_ + control_tolerance_m_) ||
    (locked_direction_ == ForkHeightDirection::kDown &&
    height_m < target_height_m_ - control_tolerance_m_)))
  {
    latch(ForkHeightFault::kOvershoot);
    return;
  }

  if (evaluated_state == ForkHeightState::kSettling) {
    if (!in_settle_band(height_m)) {
      latch(ForkHeightFault::kOvershoot);
      return;
    }
    // Keep the window's reference fixed: many individually small changes can
    // still be continuous load descent. Comparing adjacent PDOs would report
    // success while the forks are moving. Reset timing and reference together.
    const double reference_m = settle_reference_height_m_.value_or(previous_height_m);
    if (std::abs(height_m - reference_m) > config_.settle_stability_delta_m) {
      if (!held) {
        settle_started_at_ = received_at;
      }
      settle_reference_height_m_ = height_m;
    }
    return;
  }

  if (in_control_band(height_m)) {
    pause_motion_timer(received_at);
    if (held) {
      held_state_ = ForkHeightState::kSettling;
    } else {
      state_ = ForkHeightState::kSettling;
      settle_started_at_ = received_at;
    }
    settle_reference_height_m_ = height_m;
  }
}

bool ForkHeightController::resume_from_operational_hold(MonotonicTime now) noexcept
{
  if (state_ != ForkHeightState::kOperationalHold || !latest_height_m_.has_value()) {
    latch(ForkHeightFault::kHardwareFault);
    return false;
  }

  const double height_m = *latest_height_m_;
  if (held_state_ == ForkHeightState::kSettling) {
    if (!in_settle_band(height_m)) {
      latch(ForkHeightFault::kOvershoot);
      return false;
    }
    state_ = ForkHeightState::kSettling;
    settle_started_at_ = now;
    settle_reference_height_m_ = height_m;
  } else if (held_state_ == ForkHeightState::kMovingUp) {
    if (height_m > target_height_m_ + control_tolerance_m_) {
      latch(ForkHeightFault::kOvershoot);
      return false;
    }
    if (in_control_band(height_m)) {
      held_state_ = ForkHeightState::kSettling;
      state_ = ForkHeightState::kSettling;
      settle_started_at_ = now;
      settle_reference_height_m_ = height_m;
    } else {
      state_ = ForkHeightState::kMovingUp;
    }
  } else if (held_state_ == ForkHeightState::kMovingDown) {
    if (height_m < target_height_m_ - control_tolerance_m_) {
      latch(ForkHeightFault::kOvershoot);
      return false;
    }
    if (in_control_band(height_m)) {
      held_state_ = ForkHeightState::kSettling;
      state_ = ForkHeightState::kSettling;
      settle_started_at_ = now;
      settle_reference_height_m_ = height_m;
    } else {
      state_ = ForkHeightState::kMovingDown;
    }
  } else {
    latch(ForkHeightFault::kHardwareFault);
    return false;
  }
  operational_hold_reason_.reset();
  return true;
}

void ForkHeightController::pause_motion_timer(MonotonicTime now) noexcept
{
  if (motion_started_at_.has_value() && now >= *motion_started_at_) {
    accumulated_motion_time_ += now - *motion_started_at_;
  }
  motion_started_at_.reset();
}

std::chrono::nanoseconds ForkHeightController::active_motion_elapsed(
  MonotonicTime now) const noexcept
{
  if (!motion_started_at_.has_value() || now < *motion_started_at_) {
    return accumulated_motion_time_;
  }
  return accumulated_motion_time_ + (now - *motion_started_at_);
}

void ForkHeightController::latch(ForkHeightFault fault) noexcept
{
  if (state_ != ForkHeightState::kManualReviewHold) {
    if (last_event_at_.has_value()) {
      pause_motion_timer(*last_event_at_);
    }
    state_ = ForkHeightState::kManualReviewHold;
    fault_ = fault;
    settle_started_at_.reset();
    operational_hold_reason_.reset();
  }
}

ForkHeightCommand ForkHeightController::command() const noexcept
{
  ForkHeightCommand result;
  result.state = state_;
  result.fault = fault_;
  result.measured_height_m = latest_height_m_;
  result.authority_epoch = active_epoch_;
  result.sequence = active_sequence_;
  result.succeeded = state_ == ForkHeightState::kSucceeded;
  result.ever_commanded_motion = ever_commanded_motion_;
  result.locked_direction = locked_direction_;
  result.operational_hold_reason = operational_hold_reason_;
  result.physical_review_required = state_ == ForkHeightState::kManualReviewHold;
  if (active_epoch_ != 0U) {
    result.target_height_m = target_height_m_;
    if (latest_height_m_.has_value()) {
      result.height_error_m = target_height_m_ - *latest_height_m_;
    }
  }
  if (state_ == ForkHeightState::kMovingUp) {
    result.action = DriveLiftAction::kLiftUp;
    result.demand = config_.lift_up_demand;
  } else if (state_ == ForkHeightState::kMovingDown) {
    result.action = DriveLiftAction::kLiftDown;
    result.demand = config_.lift_down_demand;
  }
  return result;
}

}  // namespace tjy_forklift_hardware
