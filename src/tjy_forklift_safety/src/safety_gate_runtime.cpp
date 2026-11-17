#include "tjy_forklift_safety/safety_gate_runtime.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace tjy_forklift_safety
{
namespace
{

using SafetyContext = tjy_forklift_interfaces::msg::SafetyContext;
constexpr std::uint32_t kNearFieldMask =
  kFrontLeftStaleHold | kFrontRightStaleHold | kForkStaleHold |
  kFrontObstacleHold | kRearObstacleHold | kLeftObstacleHold |
  kRightObstacleHold;

bool same_context(
  const SafetyContextDecision & left,
  const SafetyContextDecision & right) noexcept
{
  return left.direction == right.direction &&
         left.load_state == right.load_state &&
         left.fresh == right.fresh &&
         left.fault_latched == right.fault_latched;
}

bool same_stationary(
  const StationaryFeedbackDecision & left,
  const StationaryFeedbackDecision & right) noexcept
{
  return left.fresh == right.fresh &&
         left.stationary == right.stationary &&
         left.fault_latched == right.fault_latched;
}

std::optional<TravelDirection> decode_direction(std::uint8_t value) noexcept
{
  switch (value) {
    case SafetyContext::DIRECTION_UNKNOWN:
    case SafetyContext::DIRECTION_STATIONARY:
      return TravelDirection::kStationary;
    case SafetyContext::DIRECTION_FORWARD:
      return TravelDirection::kForward;
    case SafetyContext::DIRECTION_REVERSE:
      return TravelDirection::kReverse;
    default:
      return std::nullopt;
  }
}

std::optional<LoadState> decode_load(std::uint8_t value) noexcept
{
  switch (value) {
    case SafetyContext::LOAD_UNKNOWN:
    case SafetyContext::LOAD_LOADED:
      return LoadState::kLoaded;
    case SafetyContext::LOAD_EMPTY:
      return LoadState::kEmpty;
    default:
      return std::nullopt;
  }
}

}  // namespace

SafetyContextInbox::SafetyContextInbox(
  std::string expected_frame_id, std::chrono::nanoseconds timeout)
: expected_frame_id_(std::move(expected_frame_id)), timeout_(timeout)
{
  if (expected_frame_id_.empty() || timeout_ <= std::chrono::nanoseconds::zero()) {
    throw std::invalid_argument("safety context inbox requires frame and positive timeout");
  }
}

void SafetyContextInbox::increment_revision() noexcept
{
  if (revision_ == std::numeric_limits<std::uint64_t>::max()) {
    fault_latched_ = true;
  } else {
    ++revision_;
  }
}

void SafetyContextInbox::latch_fault() noexcept
{
  if (!fault_latched_) {
    fault_latched_ = true;
    increment_revision();
  }
}

bool SafetyContextInbox::observe(
  const SafetyContext & message, TimePoint received_at) noexcept
{
  const auto direction = decode_direction(message.direction);
  const auto load = decode_load(message.load_state);
  const bool time_regressed = last_time_.has_value() && received_at < *last_time_;
  const bool revision_regressed = latest_.has_value() &&
    message.context_revision < latest_->context_revision;
  const bool conflicting_duplicate = latest_.has_value() &&
    message.context_revision == latest_->context_revision &&
    (message.direction != latest_->direction ||
    message.load_state != latest_->load_state ||
    message.source_valid != latest_->source_valid ||
    message.source_fault_mask != latest_->source_fault_mask);
  const bool invalid_source_contract = !message.source_valid ||
    message.source_fault_mask != SafetyContext::SOURCE_FAULT_NONE;
  if (message.header.frame_id != expected_frame_id_ ||
    !direction.has_value() || !load.has_value() ||
    message.context_revision == 0U || time_regressed || revision_regressed ||
    conflicting_duplicate || invalid_source_contract)
  {
    latch_fault();
    return false;
  }
  last_time_ = received_at;
  latest_ = message;
  received_at_ = received_at;
  return !fault_latched_;
}

SafetyContextDecision SafetyContextInbox::evaluate(TimePoint now) noexcept
{
  if (last_time_.has_value() && now < *last_time_) {
    latch_fault();
  } else {
    last_time_ = now;
  }
  SafetyContextDecision output;
  const bool fresh = !fault_latched_ && latest_.has_value() &&
    received_at_.has_value() && now >= *received_at_ &&
    now - *received_at_ < timeout_;
  output.fresh = fresh;
  output.fault_latched = fault_latched_;
  if (fresh) {
    output.direction = *decode_direction(latest_->direction);
    output.load_state = *decode_load(latest_->load_state);
  }
  if (!previous_decision_.has_value() ||
    !same_context(*previous_decision_, output))
  {
    increment_revision();
  }
  output.revision = revision_;
  previous_decision_ = output;
  return output;
}

HardwareStationaryInbox::HardwareStationaryInbox(
  std::string expected_frame_id, std::chrono::nanoseconds timeout,
  std::chrono::nanoseconds confirmation_duration)
: expected_frame_id_(std::move(expected_frame_id)), timeout_(timeout),
  confirmation_duration_(confirmation_duration)
{
  if (expected_frame_id_.empty() || timeout_ <= std::chrono::nanoseconds::zero() ||
    confirmation_duration_ < std::chrono::nanoseconds::zero())
  {
    throw std::invalid_argument("stationary inbox requires frame, positive timeout and nonnegative confirmation");
  }
}

void HardwareStationaryInbox::increment_revision() noexcept
{
  if (revision_ == std::numeric_limits<std::uint64_t>::max()) {
    fault_latched_ = true;
  } else {
    ++revision_;
  }
}

void HardwareStationaryInbox::latch_fault() noexcept
{
  if (!fault_latched_) {
    fault_latched_ = true;
    increment_revision();
  }
}

bool HardwareStationaryInbox::observe(
  const tjy_forklift_interfaces::msg::HardwareFeedback & message,
  TimePoint received_at) noexcept
{
  const bool time_regressed = last_time_.has_value() && received_at < *last_time_;
  const bool revision_regressed = latest_.has_value() &&
    message.feedback_revision < latest_->feedback_revision;
  const bool conflicting_duplicate = latest_.has_value() &&
    message.feedback_revision == latest_->feedback_revision &&
    (message.traction_valid != latest_->traction_valid ||
    message.traction_speed_mps != latest_->traction_speed_mps);
  if (message.header.frame_id != expected_frame_id_ || time_regressed ||
    revision_regressed || conflicting_duplicate ||
    (message.traction_valid && !std::isfinite(message.traction_speed_mps)))
  {
    latch_fault();
    return false;
  }
  last_time_ = received_at;
  if (latest_.has_value() && message.feedback_revision == latest_->feedback_revision) {
    // Replaying one decoded sample is not additional stationary evidence.
    return !fault_latched_;
  }
  const bool source_gap = !received_at_.has_value() || received_at - *received_at_ >= timeout_;
  if (source_gap || !message.traction_valid || message.traction_speed_mps != 0.0) {
    zero_since_.reset();
  }
  if (message.traction_valid && message.traction_speed_mps == 0.0 && !zero_since_.has_value()) {
    zero_since_ = received_at;
  }
  latest_ = message;
  received_at_ = received_at;
  return !fault_latched_;
}

StationaryFeedbackDecision HardwareStationaryInbox::evaluate(
  TimePoint now) noexcept
{
  if (last_time_.has_value() && now < *last_time_) {
    latch_fault();
  } else {
    last_time_ = now;
  }
  StationaryFeedbackDecision output;
  output.fresh = !fault_latched_ && latest_.has_value() &&
    latest_->traction_valid && received_at_.has_value() &&
    now >= *received_at_ && now - *received_at_ < timeout_;
  if (!output.fresh) {zero_since_.reset();}
  // Assert only after a continuous fresh-zero interval. A single nonzero
  // sample revokes immediately; this does not debounce obstacle stopping.
  output.stationary = output.fresh && zero_since_.has_value() &&
    now - *zero_since_ >= confirmation_duration_;
  output.fault_latched = fault_latched_;
  if (!previous_decision_.has_value() ||
    !same_stationary(*previous_decision_, output))
  {
    increment_revision();
  }
  output.revision = revision_;
  previous_decision_ = output;
  return output;
}

SafetyGateComposer::SafetyGateComposer(std::string frame_id)
: frame_id_(std::move(frame_id))
{
  if (frame_id_.empty()) {
    throw std::invalid_argument("SafetyGate composer frame_id must not be empty");
  }
}

void SafetyGateComposer::advance_revision(std::uint64_t amount) noexcept
{
  if (amount == 0U) {
    return;
  }
  if (amount > std::numeric_limits<std::uint64_t>::max() - revision_) {
    revision_ = std::numeric_limits<std::uint64_t>::max();
    fault_latched_ = true;
  } else {
    revision_ += amount;
  }
}

tjy_forklift_interfaces::msg::SafetyGate SafetyGateComposer::compose(
  const NearFieldSafetyGateContribution & near_field,
  const SafetyContextDecision & context,
  const StationaryFeedbackDecision & stationary,
  bool sensor_health_ready,
  bool lifecycle_active,
  bool collision_enabled) noexcept
{
  auto revision_delta = std::uint64_t{0U};
  const auto observe_revision = [this, &revision_delta](
      std::optional<std::uint64_t> & previous, std::uint64_t current) {
      if (previous.has_value()) {
        if (current < *previous) {
          fault_latched_ = true;
        } else if (current - *previous >
          std::numeric_limits<std::uint64_t>::max() - revision_delta)
        {
          fault_latched_ = true;
          revision_delta = std::numeric_limits<std::uint64_t>::max();
        } else {
          revision_delta += current - *previous;
        }
      }
      previous = current;
  };
  if (collision_enabled) {
    observe_revision(near_field_revision_, near_field.gate_revision);
  }

  if (collision_enabled &&
    ((near_field.hard_hold_mask & ~kNearFieldMask) != 0U ||
    near_field.motion_permitted != (near_field.hard_hold_mask == 0U)))
  {
    fault_latched_ = true;
  }

  EffectiveState state;
  state.stationary_feedback_fresh = stationary.fresh &&
    !stationary.fault_latched;
  state.stationary = state.stationary_feedback_fresh && stationary.stationary;
  // Never republish a malformed producer bit as though it were a reviewed
  // reason. The contradiction above latches the dedicated runtime-fault bit.
  state.hard_hold_mask = collision_enabled ?
    near_field.hard_hold_mask & kNearFieldMask : 0U;
  // 行驶方向和载荷上下文只用于选择OLEI扫掠包络。监视模式下三台OLEI
  // 不参与停车，因此这一路也不能反向成为核心循环的运动门禁；Owner反馈、
  // 生命周期和自身运行故障仍按原规则处理。
  if (collision_enabled && context.fault_latched) {
    state.hard_hold_mask |= kSafetyContextFaultHold;
  }
  if (stationary.fault_latched || fault_latched_) {
    state.hard_hold_mask |= kSafetyRuntimeFaultHold;
  }
  if (collision_enabled && !sensor_health_ready) {
    // LaserScan freshness alone cannot prove that the receive runtime still
    // has the reviewed source identity, healthy device status and live socket.
    state.hard_hold_mask |= kSafetySensorHealthHold;
  }
  if (!lifecycle_active) {
    state.hard_hold_mask |= kSafetyLifecycleInactiveHold;
  }
  state.motion_permitted = lifecycle_active &&
    (!collision_enabled || (sensor_health_ready && near_field.motion_permitted)) &&
    state.hard_hold_mask == 0U;

  const bool changed = !previous_state_.has_value() ||
    previous_state_->motion_permitted != state.motion_permitted ||
    previous_state_->hard_hold_mask != state.hard_hold_mask;
  if (revision_delta != 0U) {
    advance_revision(revision_delta);
  } else if (changed) {
    advance_revision(1U);
  }
  if (fault_latched_) {
    state.motion_permitted = false;
    state.hard_hold_mask |= kSafetyRuntimeFaultHold;
  }
  previous_state_ = state;

  tjy_forklift_interfaces::msg::SafetyGate output;
  output.header.frame_id = frame_id_;
  output.motion_permitted = state.motion_permitted;
  output.stationary_feedback_fresh = state.stationary_feedback_fresh;
  output.stationary = state.stationary;
  output.hard_hold_mask = state.hard_hold_mask;
  output.gate_revision = revision_;
  return output;
}

bool SafetyGateComposer::fault_latched() const noexcept
{
  return fault_latched_;
}

void SafetyGateComposer::latch_runtime_fault() noexcept
{
  fault_latched_ = true;
}

}  // namespace tjy_forklift_safety
