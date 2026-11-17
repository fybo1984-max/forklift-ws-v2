#include "tjy_forklift_hardware/ros_owner_adapter.hpp"

#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <utility>

namespace tjy_forklift_hardware
{
namespace
{

bool finite_intent_fields(
  const tjy_forklift_interfaces::msg::VehicleIntent & message) noexcept
{
  return std::isfinite(message.linear_x_mps) &&
         std::isfinite(message.angular_z_rad_s) &&
         std::isfinite(message.steering_target_rad) &&
         std::isfinite(message.fork_target_height_m) &&
         std::isfinite(message.fork_tolerance_m);
}

bool zero(double value) noexcept
{
  return value == 0.0;
}

std::optional<IntentSource> intent_source(std::uint8_t source) noexcept
{
  using Message = tjy_forklift_interfaces::msg::VehicleIntent;
  switch (source) {
    case Message::SOURCE_NAVIGATION:
      return IntentSource::kNavigation;
    case Message::SOURCE_DOCKING:
      return IntentSource::kDocking;
    case Message::SOURCE_FORK_HEIGHT:
      return IntentSource::kForkHeight;
    default:
      return std::nullopt;
  }
}

}  // namespace

bool OwnerLifecycleSafetyState::mark_configured() noexcept
{
  if (configured_ || terminal_hold_latched_) {
    return false;
  }
  configured_ = true;
  return true;
}

bool OwnerLifecycleSafetyState::activate() noexcept
{
  if (!configured_ || active_ || terminal_hold_latched_ || input_fault_latched_) {
    return false;
  }
  active_ = true;
  return true;
}

bool OwnerLifecycleSafetyState::latch_terminal_hold() noexcept
{
  const bool changed = !terminal_hold_latched_;
  terminal_hold_latched_ = true;
  active_ = false;
  return changed;
}

bool OwnerLifecycleSafetyState::latch_input_fault() noexcept
{
  const bool changed = !input_fault_latched_;
  input_fault_latched_ = true;
  active_ = false;
  return changed;
}

OwnerExternalGates OwnerLifecycleSafetyState::constrain(
  const OwnerExternalGates & input) const noexcept
{
  auto output = input;
  if (!active_ || terminal_hold_latched_) {
    output.safety_permit_fresh = false;
    output.hard_hold_mask |= kRosOwnerLifecycleInactiveHold;
  }
  if (input_fault_latched_) {
    output.safety_permit_fresh = false;
    output.hard_hold_mask |= kRosOwnerAdapterFaultHold;
  }
  return output;
}

bool OwnerLifecycleSafetyState::configured() const noexcept
{
  return configured_;
}

bool OwnerLifecycleSafetyState::active() const noexcept
{
  return active_;
}

bool OwnerLifecycleSafetyState::terminal_hold_latched() const noexcept
{
  return terminal_hold_latched_;
}

bool OwnerLifecycleSafetyState::input_fault_latched() const noexcept
{
  return input_fault_latched_;
}

ForkHeightAdmission make_ros_fork_admission(
  const OwnerExternalGates & gates,
  const OwnerLifecycleSafetyState & lifecycle) noexcept
{
  ForkHeightAdmission output;
  output.dual_owner_ready = gates.dual_owner_ready;
  output.safety_permit_fresh = gates.safety_permit_fresh &&
    gates.hard_hold_mask == 0U;
  output.stationary_feedback_fresh = gates.stationary_feedback_fresh;
  output.stationary = gates.stationary;
  // Controller fault and hardware-health truth are re-applied from the sole
  // owner's decoded state by effective_fork_admission(). These true values
  // mean the ROS boundary does not invent a second hardware-health decision.
  output.controller_fault_clear = true;
  output.hardware_health_ready = true;
  if (!output.safety_permit_fresh) {
    output.reversible_hold_reason = ForkHeightOperationalHoldReason::kSafetyGate;
  }
  // Malformed command input or lifecycle teardown during a lift makes action
  // progress uncertain. The lift controller therefore requires physical
  // review instead of resuming from a later nominal message.
  output.irreversible_fault = lifecycle.input_fault_latched() ||
    lifecycle.terminal_hold_latched();
  return output;
}

std::optional<std::pair<ControlAuthority, std::uint64_t>> decode_control_authority(
  const tjy_forklift_interfaces::msg::ControlAuthority & message) noexcept
{
  using Message = tjy_forklift_interfaces::msg::ControlAuthority;
  if (message.epoch == 0U) {
    return std::nullopt;
  }
  switch (message.authority) {
    case Message::AUTHORITY_NONE:
      return std::pair{ControlAuthority::kNone, message.epoch};
    case Message::AUTHORITY_NAVIGATION:
      return std::pair{ControlAuthority::kNavigation, message.epoch};
    case Message::AUTHORITY_DOCKING:
      return std::pair{ControlAuthority::kDocking, message.epoch};
    case Message::AUTHORITY_FORK_HEIGHT:
      return std::pair{ControlAuthority::kForkHeight, message.epoch};
    default:
      return std::nullopt;
  }
}

std::optional<IntentEnvelope> decode_vehicle_intent(
  const tjy_forklift_interfaces::msg::VehicleIntent & message) noexcept
{
  using Message = tjy_forklift_interfaces::msg::VehicleIntent;
  const auto source = intent_source(message.source);
  if (!source.has_value() || message.authority_epoch == 0U ||
    message.sequence == 0U || !finite_intent_fields(message))
  {
    return std::nullopt;
  }

  IntentEnvelope result;
  result.source = *source;
  result.authority_epoch = message.authority_epoch;
  result.sequence = message.sequence;
  switch (message.kind) {
    case Message::KIND_PARK:
      if (!zero(message.linear_x_mps) || !zero(message.angular_z_rad_s) ||
        !zero(message.steering_target_rad) || !zero(message.fork_target_height_m) ||
        !zero(message.fork_tolerance_m))
      {
        return std::nullopt;
      }
      result.payload = ParkIntent{};
      break;
    case Message::KIND_BASE_MOTION:
      if (!zero(message.steering_target_rad) || !zero(message.fork_target_height_m) ||
        !zero(message.fork_tolerance_m))
      {
        return std::nullopt;
      }
      result.payload = BaseMotionIntent{message.linear_x_mps, message.angular_z_rad_s};
      break;
    case Message::KIND_STEERING_PREPARATION:
      if (!zero(message.linear_x_mps) || !zero(message.angular_z_rad_s) ||
        !zero(message.fork_target_height_m) || !zero(message.fork_tolerance_m))
      {
        return std::nullopt;
      }
      result.payload = SteeringPreparationIntent{message.steering_target_rad};
      break;
    case Message::KIND_FORK_HEIGHT:
      if (!zero(message.linear_x_mps) || !zero(message.angular_z_rad_s) ||
        !zero(message.steering_target_rad) || message.fork_tolerance_m <= 0.0)
      {
        return std::nullopt;
      }
      result.payload = ForkHeightIntent{
        message.fork_target_height_m, message.fork_tolerance_m};
      break;
    case Message::KIND_DOCKING_PIVOT:
      if (!zero(message.linear_x_mps) || zero(message.angular_z_rad_s) ||
        zero(message.steering_target_rad) || !zero(message.fork_target_height_m) ||
        !zero(message.fork_tolerance_m))
      {
        return std::nullopt;
      }
      result.payload = DockingPivotIntent{
        message.steering_target_rad, message.angular_z_rad_s};
      break;
    default:
      return std::nullopt;
  }
  return result;
}

SafetyGateInbox::SafetyGateInbox(std::chrono::nanoseconds timeout)
: timeout_(timeout)
{
  if (timeout_ <= std::chrono::nanoseconds::zero()) {
    throw std::invalid_argument("safety gate timeout must be positive");
  }
}

void SafetyGateInbox::increment_revision() noexcept
{
  if (local_revision_ == std::numeric_limits<std::uint64_t>::max()) {
    fault_latched_ = true;
  } else {
    ++local_revision_;
  }
}

bool SafetyGateInbox::observe(
  const tjy_forklift_interfaces::msg::SafetyGate & message,
  MonotonicTime received_at) noexcept
{
  if ((last_time_.has_value() && received_at < *last_time_) ||
    (latest_.has_value() && message.gate_revision < latest_->gate_revision) ||
    (message.hard_hold_mask & kReservedGateHoldMask) != 0U)
  {
    fault_latched_ = true;
    increment_revision();
    return false;
  }
  last_time_ = received_at;
  const bool changed = !latest_.has_value() ||
    message.gate_revision != latest_->gate_revision ||
    message.motion_permitted != latest_->motion_permitted ||
    message.hard_hold_mask != latest_->hard_hold_mask;
  latest_ = message;
  received_at_ = received_at;
  if (stale_) {
    stale_ = false;
    increment_revision();
  } else if (changed) {
    increment_revision();
  }
  return !fault_latched_;
}

OwnerExternalGates SafetyGateInbox::evaluate(
  bool dual_owner_ready, MonotonicTime now) noexcept
{
  if (last_time_.has_value() && now < *last_time_) {
    fault_latched_ = true;
    increment_revision();
  } else {
    last_time_ = now;
  }
  const bool fresh = !fault_latched_ && latest_.has_value() &&
    received_at_.has_value() && now >= *received_at_ &&
    now - *received_at_ < timeout_;
  if (fresh == stale_) {
    stale_ = !fresh;
    increment_revision();
  }

  OwnerExternalGates output;
  output.dual_owner_ready = dual_owner_ready;
  output.safety_permit_fresh = fresh && latest_->motion_permitted;
  output.stationary_feedback_fresh =
    fresh && latest_->stationary_feedback_fresh;
  output.stationary = fresh && latest_->stationary;
  output.hard_hold_mask = latest_.has_value() ? latest_->hard_hold_mask : 0U;
  if (fault_latched_) {
    output.hard_hold_mask |= kRosOwnerAdapterFaultHold;
  }
  output.gate_revision = local_revision_;
  return output;
}

bool SafetyGateInbox::fault_latched() const noexcept
{
  return fault_latched_;
}

HardwareFeedbackAdapter::HardwareFeedbackAdapter(std::string frame_id)
: frame_id_(std::move(frame_id))
{
  if (frame_id_.empty()) {
    throw std::invalid_argument("hardware feedback frame_id must not be empty");
  }
}

bool HardwareFeedbackAdapter::observe_authority_ack(
  ControlAuthority authority, std::uint64_t epoch) noexcept
{
  const bool valid_authority = authority == ControlAuthority::kNone ||
    authority == ControlAuthority::kNavigation ||
    authority == ControlAuthority::kDocking ||
    authority == ControlAuthority::kForkHeight;
  if (!valid_authority || epoch == 0U ||
    epoch < accepted_authority_epoch_ ||
    (epoch == accepted_authority_epoch_ && accepted_authority_.has_value() &&
    authority != *accepted_authority_))
  {
    fault_latched_ = true;
    return false;
  }
  accepted_authority_ = authority;
  accepted_authority_epoch_ = epoch;
  return true;
}

std::optional<std::size_t> HardwareFeedbackAdapter::bus_index(
  CanBusRole bus) noexcept
{
  switch (bus) {
    case CanBusRole::kDriveLift:
      return 0U;
    case CanBusRole::kSteering:
      return 1U;
    default:
      return std::nullopt;
  }
}

std::uint8_t HardwareFeedbackAdapter::encode_link_state(
  CanLinkState state) noexcept
{
  using Message = tjy_forklift_interfaces::msg::HardwareFeedback;
  switch (state) {
    case CanLinkState::kErrorActive:
      return Message::LINK_ERROR_ACTIVE;
    case CanLinkState::kErrorWarning:
      return Message::LINK_ERROR_WARNING;
    case CanLinkState::kErrorPassive:
      return Message::LINK_ERROR_PASSIVE;
    case CanLinkState::kBusOff:
      return Message::LINK_BUS_OFF;
    case CanLinkState::kStopped:
      return Message::LINK_STOPPED;
    case CanLinkState::kUnknown:
    default:
      return Message::LINK_UNKNOWN;
  }
}

bool HardwareFeedbackAdapter::channel_fresh(
  FeedbackChannel channel, const HealthDecision & health,
  bool feedback_monitoring_armed) noexcept
{
  const auto bit = 1U << static_cast<std::uint8_t>(channel);
  return feedback_monitoring_armed &&
         (health.transient_stale_feedback_mask & bit) == 0U &&
         (health.persistent_stale_feedback_mask & bit) == 0U;
}

bool HardwareFeedbackAdapter::observe(
  const CanOwnerRuntimeCycle & cycle) noexcept
{
  if (cycle.link_monitor.kind == CanLinkMonitorReceiveKind::kSnapshots) {
    if (cycle.link_monitor.count == 0U ||
      cycle.link_monitor.count > cycle.link_monitor.snapshots.size())
    {
      fault_latched_ = true;
      return false;
    }
    for (std::size_t index = 0U; index < cycle.link_monitor.count; ++index) {
      const auto link_index = bus_index(cycle.link_monitor.snapshots[index].bus);
      if (!link_index.has_value()) {
        fault_latched_ = true;
        return false;
      }
      links_[*link_index] = cycle.link_monitor.snapshots[index];
    }
  } else if (
    cycle.link_monitor.kind == CanLinkMonitorReceiveKind::kKernelError ||
    cycle.link_monitor.kind == CanLinkMonitorReceiveKind::kMalformed ||
    cycle.link_monitor.kind == CanLinkMonitorReceiveKind::kIoFailure)
  {
    fault_latched_ = true;
  }

  if (cycle.owner.session.has_value()) {
    feedback_ = cycle.owner.session->feedback;
    health_ = cycle.owner.session->owner.health;
    health_observed_ = true;
    feedback_monitoring_armed_ = cycle.owner.feedback_monitoring_armed;
  }
  if (cycle.monitor_fault_latched) {
    fault_latched_ = true;
  }
  if (cycle.authority_epoch_fault_latched) {
    fault_latched_ = true;
  }
  return !fault_latched_;
}

tjy_forklift_interfaces::msg::HardwareFeedback
HardwareFeedbackAdapter::message() const
{
  using Message = tjy_forklift_interfaces::msg::HardwareFeedback;
  constexpr double kRadiansPerDegree =
    3.14159265358979323846 / 180.0;
  Message output;
  output.header.frame_id = frame_id_;

  output.authority_ack_valid = accepted_authority_.has_value();
  output.accepted_authority_epoch = accepted_authority_epoch_;
  if (accepted_authority_.has_value()) {
    switch (*accepted_authority_) {
      case ControlAuthority::kNavigation:
        output.accepted_authority = Message::AUTHORITY_NAVIGATION;
        break;
      case ControlAuthority::kDocking:
        output.accepted_authority = Message::AUTHORITY_DOCKING;
        break;
      case ControlAuthority::kForkHeight:
        output.accepted_authority = Message::AUTHORITY_FORK_HEIGHT;
        break;
      case ControlAuthority::kNone:
      default:
        output.accepted_authority = Message::AUTHORITY_NONE;
        break;
    }
  }

  if (health_observed_) {
    output.persistent_health_reasons = health_.persistent_reasons;
    output.transient_health_reasons = health_.transient_reasons;
    output.transient_stale_feedback_mask =
      health_.transient_stale_feedback_mask;
    output.persistent_stale_feedback_mask =
      health_.persistent_stale_feedback_mask;
    output.health_revision = health_.gate_revision;
  } else {
    output.transient_health_reasons = kFeedbackNotArmed | kLinkNotReady;
  }
  if (fault_latched_) {
    output.persistent_health_reasons |= kHealthInternalFault;
  }
  output.feedback_revision = feedback_.revision;

  output.traction_valid = feedback_.traction.has_value() && health_observed_ &&
    channel_fresh(
    FeedbackChannel::kTraction, health_, feedback_monitoring_armed_);
  if (feedback_.traction.has_value()) {
    output.traction_speed_mps = feedback_.traction->speed_mps;
  }
  output.steering_valid = feedback_.steering.has_value() && health_observed_ &&
    channel_fresh(
    FeedbackChannel::kSteering, health_, feedback_monitoring_armed_);
  if (feedback_.steering.has_value()) {
    output.steering_encoder_raw = feedback_.steering->encoder_raw;
    output.steering_angle_rad =
      feedback_.steering->angle_deg * kRadiansPerDegree;
  }
  output.fork_height_valid = feedback_.fork_height.has_value() &&
    health_observed_ && channel_fresh(
    FeedbackChannel::kForkHeight, health_, feedback_monitoring_armed_);
  if (feedback_.fork_height.has_value()) {
    output.fork_height_m = feedback_.fork_height->height_m;
  }
  output.controller_fault_valid = feedback_.controller_fault.has_value() &&
    health_observed_ && channel_fresh(
    FeedbackChannel::kControllerFault, health_, feedback_monitoring_armed_);
  if (feedback_.controller_fault.has_value()) {
    output.controller_fault_code = feedback_.controller_fault->code;
  }

  const auto encode_link = [this, &output](
      std::size_t index, bool steering) {
      if (!links_[index].has_value()) {
        return;
      }
      const auto & link = *links_[index];
      auto & state = steering ?
        output.steering_link_state : output.drive_lift_link_state;
      auto & counters = steering ?
        output.steering_counters : output.drive_lift_counters;
      state = encode_link_state(link.state);
      counters = {
        link.counters.bus_error, link.counters.bus_off,
        link.counters.restarts};
    };
  encode_link(0U, false);
  encode_link(1U, true);
  return output;
}

bool HardwareFeedbackAdapter::fault_latched() const noexcept
{
  return fault_latched_;
}

}  // namespace tjy_forklift_hardware
