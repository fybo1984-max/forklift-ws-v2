#include "tjy_forklift_docking/precision_observation_identity_binder.hpp"

#include <builtin_interfaces/msg/time.hpp>

#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace tjy_forklift_docking
{
namespace
{

using Duration = std::chrono::steady_clock::duration;

Duration seconds(double value)
{
  if (!std::isfinite(value) || value <= 0.0) {
    throw std::invalid_argument("precision observation binding timeout must be positive and finite");
  }
  return std::chrono::duration_cast<Duration>(std::chrono::duration<double>(value));
}

std::int64_t source_stamp_ns(const builtin_interfaces::msg::Time & stamp) noexcept
{
  if (stamp.sec < 0 || stamp.nanosec >= 1000000000U) {
    return 0;
  }
  constexpr std::int64_t kNanosPerSecond = 1000000000LL;
  return static_cast<std::int64_t>(stamp.sec) * kNanosPerSecond +
         static_cast<std::int64_t>(stamp.nanosec);
}

bool finite_geometry(
  const tjy_forklift_interfaces::msg::PrecisionGeometryObservation & observation) noexcept
{
  constexpr double kPi = 3.14159265358979323846;
  return std::isfinite(observation.longitudinal_error_m) &&
         std::isfinite(observation.lateral_error_m) &&
         std::isfinite(observation.heading_error_rad) &&
         std::abs(observation.heading_error_rad) <= kPi;
}

bool same_identity(
  DockingActionIdentity lhs, DockingActionIdentity rhs) noexcept
{
  return lhs.mission_epoch == rhs.mission_epoch && lhs.action_token == rhs.action_token;
}

}  // namespace

PrecisionObservationBindingConfig make_precision_observation_binding_config(
  const tjy_forklift_config::MissionConfiguration & mission,
  const tjy_forklift_sensors::SensorConfiguration & sensors)
{
  PrecisionObservationBindingConfig output;
  // Both existing admission gates must be open. This adds no fourth operator
  // parameter and cannot bypass either the docking or D435i review lock.
  output.enabled = mission.docking_runtime.enabled &&
    sensors.d435i.precision_docking_enabled;
  output.expected_frame_id =
    sensors.d435i.precision_observation.expected_frame_id;
  output.source_timeout = seconds(
    sensors.d435i.precision_observation.source_timeout_s);
  return output;
}

PrecisionObservationIdentityBinder::PrecisionObservationIdentityBinder(
  PrecisionObservationBindingConfig config)
: config_(std::move(config))
{
  if (config_.expected_frame_id.empty() || config_.expected_frame_id.front() == '/' ||
    config_.source_timeout <= Duration::zero())
  {
    throw std::invalid_argument("precision observation binding configuration is invalid");
  }
  snapshot_.state = config_.enabled ?
    PrecisionObservationBindingState::kInactive :
    PrecisionObservationBindingState::kDisabled;
  snapshot_.message.header.frame_id = config_.expected_frame_id;
  snapshot_.message.valid = false;
  snapshot_.message.status_detail = config_.enabled ?
    "lifecycle inactive" :
    "precision observation identity binding disabled by existing admission gates";
}

bool PrecisionObservationIdentityBinder::set_lifecycle_active(
  bool active, TimePoint now) noexcept
{
  if (!advance_clock(now) || snapshot_.state == PrecisionObservationBindingState::kFault) {
    return false;
  }
  lifecycle_active_ = active && config_.enabled;
  active_identity_.reset();
  last_fresh_received_at_.reset();
  source_revision_floor_ = last_source_revision_;
  if (!config_.enabled) {
    publish_invalid(
      PrecisionObservationBindingState::kDisabled,
      "precision observation identity binding disabled by existing admission gates", false);
    return false;
  }
  if (!active) {
    publish_invalid(
      PrecisionObservationBindingState::kInactive, "lifecycle inactive", false);
    return true;
  }
  publish_invalid(
    PrecisionObservationBindingState::kAwaitingGoal,
    "awaiting an active token-bound PrecisionDock geometry goal", false);
  return true;
}

bool PrecisionObservationIdentityBinder::bind_active_goal(
  const DockingDecision & decision,
  const tjy_forklift_interfaces::action::PrecisionDock::Goal & goal,
  TimePoint now) noexcept
{
  using Goal = tjy_forklift_interfaces::action::PrecisionDock::Goal;
  const bool supported_pair =
    (decision.action == DockingAction::kPrecisionApproach &&
    goal.maneuver == Goal::MANEUVER_APPROACH) ||
    (decision.action == DockingAction::kInsertForks &&
    goal.maneuver == Goal::MANEUVER_INSERT) ||
    (decision.action == DockingAction::kWithdrawForks &&
    goal.maneuver == Goal::MANEUVER_WITHDRAW);
  if (!advance_clock(now) || !lifecycle_active_ ||
    snapshot_.state == PrecisionObservationBindingState::kFault ||
    active_identity_.has_value() ||
    !supported_pair ||
    !precision_goal_matches(decision, goal))
  {
    return false;
  }
  active_identity_ = action_identity(goal);
  source_revision_floor_ = last_source_revision_;
  last_fresh_received_at_.reset();
  publish_invalid(
    PrecisionObservationBindingState::kAwaitingObservation,
    "active PrecisionDock identity bound; awaiting a newer geometry sample", true);
  return true;
}

bool PrecisionObservationIdentityBinder::release_active_goal(
  DockingActionIdentity identity, TimePoint now) noexcept
{
  if (!advance_clock(now) || !lifecycle_active_ ||
    snapshot_.state == PrecisionObservationBindingState::kFault ||
    !active_identity_.has_value() || !same_identity(*active_identity_, identity))
  {
    return false;
  }
  active_identity_.reset();
  last_fresh_received_at_.reset();
  source_revision_floor_ = last_source_revision_;
  publish_invalid(
    PrecisionObservationBindingState::kAwaitingGoal,
    "active PrecisionDock identity released", false);
  return true;
}

bool PrecisionObservationIdentityBinder::observe(
  const tjy_forklift_interfaces::msg::PrecisionGeometryObservation & observation,
  TimePoint received_at) noexcept
{
  if (!advance_clock(received_at) || !lifecycle_active_ ||
    snapshot_.state == PrecisionObservationBindingState::kFault)
  {
    return false;
  }
  if (observation.header.frame_id != config_.expected_frame_id) {
    lifecycle_active_ = false;
    publish_invalid(
      PrecisionObservationBindingState::kFault,
      "precision geometry frame does not match the admitted base frame", true);
    return false;
  }
  if (observation.observation_revision == 0U ||
    observation.observation_revision <= last_source_revision_)
  {
    lifecycle_active_ = false;
    publish_invalid(
      PrecisionObservationBindingState::kFault,
      "precision geometry source revision replayed or regressed", true);
    return false;
  }

  last_source_revision_ = observation.observation_revision;
  if (!observation.valid) {
    last_fresh_received_at_.reset();
    publish_invalid(
      PrecisionObservationBindingState::kSourceUnavailable,
      "precision geometry source is invalid; no bound geometry is available",
      active_identity_.has_value());
    snapshot_.message.source_observation_revision = last_source_revision_;
    return false;
  }
  const auto stamp_ns = source_stamp_ns(observation.header.stamp);
  if (stamp_ns <= 0 || stamp_ns <= last_valid_source_stamp_ns_ ||
    !finite_geometry(observation))
  {
    lifecycle_active_ = false;
    publish_invalid(
      PrecisionObservationBindingState::kFault,
      "valid precision geometry carries a replayed/invalid stamp or value", true);
    snapshot_.message.source_observation_revision = last_source_revision_;
    return false;
  }
  last_valid_source_stamp_ns_ = stamp_ns;
  if (!active_identity_.has_value()) {
    source_revision_floor_ = last_source_revision_;
    publish_invalid(
      PrecisionObservationBindingState::kAwaitingGoal,
      "geometry observed without an active PrecisionDock identity", false);
    snapshot_.message.source_observation_revision = last_source_revision_;
    return false;
  }
  if (observation.observation_revision <= source_revision_floor_) {
    publish_invalid(
      PrecisionObservationBindingState::kAwaitingObservation,
      "active goal requires a geometry sample newer than its binding point", true);
    snapshot_.message.source_observation_revision = last_source_revision_;
    return false;
  }

  last_fresh_received_at_ = received_at;
  snapshot_.state = PrecisionObservationBindingState::kFresh;
  snapshot_.message.header = observation.header;
  snapshot_.message.mission_epoch = active_identity_->mission_epoch;
  snapshot_.message.action_token = active_identity_->action_token;
  snapshot_.message.source_observation_revision = observation.observation_revision;
  snapshot_.message.longitudinal_error_m = observation.longitudinal_error_m;
  snapshot_.message.lateral_error_m = observation.lateral_error_m;
  snapshot_.message.heading_error_rad = observation.heading_error_rad;
  snapshot_.message.valid = true;
  snapshot_.message.status_detail =
    "fresh identity-bound geometry; physical transfer state is not attached";
  advance_binding_revision();
  return snapshot_.state == PrecisionObservationBindingState::kFresh;
}

PrecisionObservationBindingSnapshot PrecisionObservationIdentityBinder::tick(
  TimePoint now) noexcept
{
  if (!advance_clock(now)) {
    return snapshot_;
  }
  if (lifecycle_active_ && active_identity_.has_value() &&
    snapshot_.state == PrecisionObservationBindingState::kFresh &&
    last_fresh_received_at_.has_value() &&
    now - *last_fresh_received_at_ >= config_.source_timeout)
  {
    last_fresh_received_at_.reset();
    publish_invalid(
      PrecisionObservationBindingState::kStale,
      "identity-bound geometry steady-clock lease expired", true);
    snapshot_.message.source_observation_revision = last_source_revision_;
  }
  return snapshot_;
}

PrecisionObservationBindingSnapshot PrecisionObservationIdentityBinder::snapshot() const
{
  return snapshot_;
}

bool PrecisionObservationIdentityBinder::advance_clock(TimePoint now) noexcept
{
  if (clock_observed_ && now < last_clock_observation_) {
    lifecycle_active_ = false;
    last_fresh_received_at_.reset();
    publish_invalid(
      PrecisionObservationBindingState::kFault, "steady clock regressed",
      active_identity_.has_value());
    return false;
  }
  last_clock_observation_ = now;
  clock_observed_ = true;
  return true;
}

void PrecisionObservationIdentityBinder::publish_invalid(
  PrecisionObservationBindingState state, const char * detail,
  bool preserve_identity) noexcept
{
  snapshot_.state = state;
  snapshot_.message.header.stamp = builtin_interfaces::msg::Time{};
  snapshot_.message.header.frame_id = config_.expected_frame_id;
  if (preserve_identity && active_identity_.has_value()) {
    snapshot_.message.mission_epoch = active_identity_->mission_epoch;
    snapshot_.message.action_token = active_identity_->action_token;
  } else {
    snapshot_.message.mission_epoch = 0U;
    snapshot_.message.action_token = 0U;
  }
  snapshot_.message.source_observation_revision = last_source_revision_;
  snapshot_.message.longitudinal_error_m = 0.0;
  snapshot_.message.lateral_error_m = 0.0;
  snapshot_.message.heading_error_rad = 0.0;
  snapshot_.message.valid = false;
  snapshot_.message.status_detail = detail;
  advance_binding_revision();
}

void PrecisionObservationIdentityBinder::advance_binding_revision() noexcept
{
  if (snapshot_.message.binding_revision == std::numeric_limits<std::uint64_t>::max()) {
    lifecycle_active_ = false;
    last_fresh_received_at_.reset();
    snapshot_.state = PrecisionObservationBindingState::kFault;
    snapshot_.message.valid = false;
    snapshot_.message.status_detail = "precision observation binding revision exhausted";
    return;
  }
  ++snapshot_.message.binding_revision;
}

const char * precision_observation_binding_state_name(
  PrecisionObservationBindingState state) noexcept
{
  switch (state) {
    case PrecisionObservationBindingState::kDisabled: return "disabled";
    case PrecisionObservationBindingState::kInactive: return "inactive";
    case PrecisionObservationBindingState::kAwaitingGoal: return "awaiting_goal";
    case PrecisionObservationBindingState::kAwaitingObservation: return "awaiting_observation";
    case PrecisionObservationBindingState::kFresh: return "fresh";
    case PrecisionObservationBindingState::kSourceUnavailable: return "source_unavailable";
    case PrecisionObservationBindingState::kStale: return "stale";
    case PrecisionObservationBindingState::kFault: return "fault";
  }
  return "unknown";
}

}  // namespace tjy_forklift_docking
