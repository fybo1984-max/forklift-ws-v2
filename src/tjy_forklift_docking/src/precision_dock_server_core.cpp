#include "tjy_forklift_docking/precision_dock_server_core.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include "tjy_forklift_docking/docking_task_profile.hpp"

namespace tjy_forklift_docking
{
namespace
{

using Action = tjy_forklift_interfaces::action::PrecisionDock;
using Duration = std::chrono::steady_clock::duration;

Duration seconds(double value)
{
  if (!std::isfinite(value) || value <= 0.0) {
    throw std::invalid_argument("precision docking freshness lease must be positive and finite");
  }
  return std::chrono::duration_cast<Duration>(std::chrono::duration<double>(value));
}

bool positive_finite(double value) noexcept
{
  return std::isfinite(value) && value > 0.0;
}

bool finite_geometry(
  const tjy_forklift_interfaces::msg::BoundPrecisionGeometry & geometry) noexcept
{
  constexpr double kPi = 3.14159265358979323846;
  return std::isfinite(geometry.longitudinal_error_m) &&
         std::isfinite(geometry.lateral_error_m) &&
         std::isfinite(geometry.heading_error_rad) &&
         std::abs(geometry.heading_error_rad) <= kPi;
}

bool same_pose(
  const geometry_msgs::msg::PoseStamped & left,
  const geometry_msgs::msg::PoseStamped & right) noexcept
{
  return left.header.frame_id == right.header.frame_id &&
         left.header.stamp.sec == right.header.stamp.sec &&
         left.header.stamp.nanosec == right.header.stamp.nanosec &&
         left.pose.position.x == right.pose.position.x &&
         left.pose.position.y == right.pose.position.y &&
         left.pose.position.z == right.pose.position.z &&
         left.pose.orientation.x == right.pose.orientation.x &&
         left.pose.orientation.y == right.pose.orientation.y &&
         left.pose.orientation.z == right.pose.orientation.z &&
         left.pose.orientation.w == right.pose.orientation.w;
}

DockingAction action_for_maneuver(std::uint8_t maneuver)
{
  if (maneuver == Action::Goal::MANEUVER_APPROACH) {
    return DockingAction::kPrecisionApproach;
  }
  if (maneuver == Action::Goal::MANEUVER_INSERT) {
    return DockingAction::kInsertForks;
  }
  if (maneuver == Action::Goal::MANEUVER_WITHDRAW) {
    return DockingAction::kWithdrawForks;
  }
  throw std::invalid_argument("unknown precision docking maneuver");
}

std::uint32_t station_number(const std::string & station)
{
  if (station == "station_1") {
    return 1U;
  }
  if (station == "station_2") {
    return 2U;
  }
  if (station == "station_3") {
    return 3U;
  }
  throw std::invalid_argument("station is outside the reviewed docking mission");
}

}  // namespace

PrecisionDockServerConfig make_precision_dock_server_config(
  const tjy_forklift_config::VehicleConfiguration & vehicle,
  const tjy_forklift_config::MissionConfiguration & mission,
  const tjy_forklift_sensors::SensorConfiguration & sensors)
{
  PrecisionDockServerConfig output;
  // The server cannot be enabled by introducing a second switch. Both existing
  // perception and docking admission gates must be open.
  output.enabled = mission.docking_runtime.enabled &&
    sensors.d435i.precision_docking_enabled;
  output.expected_geometry_frame =
    sensors.d435i.precision_observation.expected_frame_id;
  output.geometry_timeout = seconds(
    sensors.d435i.precision_observation.source_timeout_s);
  output.physical_timeout = seconds(std::min(
      vehicle.can.feedback_timeout_s.at(2),
      vehicle.can.feedback_timeout_s.at(3)));
  output.stable_observations_required = mission.acceptance.stable_observations;
  output.longitudinal_tolerance_m =
    mission.docking_runtime.precision_longitudinal_tolerance_m;
  output.pickup_lateral_tolerance_m =
    mission.acceptance.pickup_lateral_tolerance_m;
  output.pickup_heading_limit_rad =
    mission.acceptance.pickup_heading_limit_rad;
  output.pickup_heading_limit_exclusive =
    mission.acceptance.pickup_heading_limit_exclusive;
  output.placement_center_tolerance_m =
    mission.acceptance.placement_center_tolerance_m;
  output.placement_yaw_tolerance_rad =
    mission.acceptance.placement_yaw_tolerance_rad;
  return output;
}

PrecisionDockActionServerCore::PrecisionDockActionServerCore(
  tjy_forklift_config::VehicleConfiguration vehicle,
  tjy_forklift_config::MissionConfiguration mission,
  tjy_forklift_sensors::SensorConfiguration sensors)
: vehicle_(std::move(vehicle)),
  mission_(std::move(mission)),
  config_(make_precision_dock_server_config(vehicle_, mission_, sensors))
{
  if (config_.expected_geometry_frame.empty() ||
    config_.expected_geometry_frame.front() == '/' ||
    config_.geometry_timeout <= Duration::zero() ||
    config_.physical_timeout <= Duration::zero() ||
    config_.stable_observations_required == 0U ||
    !positive_finite(config_.longitudinal_tolerance_m) ||
    !positive_finite(config_.pickup_lateral_tolerance_m) ||
    !positive_finite(config_.pickup_heading_limit_rad) ||
    !config_.pickup_heading_limit_exclusive ||
    !positive_finite(config_.placement_center_tolerance_m) ||
    !positive_finite(config_.placement_yaw_tolerance_rad))
  {
    throw std::invalid_argument("precision docking server configuration is invalid");
  }
  state_ = config_.enabled ? PrecisionDockServerState::kInactive :
    PrecisionDockServerState::kDisabled;
  detail_ = config_.enabled ? "lifecycle inactive" :
    "precision docking server disabled by existing admission gates";
}

bool PrecisionDockActionServerCore::set_lifecycle_active(
  bool active, TimePoint now) noexcept
{
  if (!advance_clock(now) || state_ == PrecisionDockServerState::kFault ||
    state_ == PrecisionDockServerState::kManualReviewHold)
  {
    return false;
  }
  if (!config_.enabled) {
    lifecycle_active_ = false;
    state_ = PrecisionDockServerState::kDisabled;
    detail_ = "precision docking server disabled by existing admission gates";
    return false;
  }
  if (!active) {
    lifecycle_active_ = false;
    if (active_goal_.has_value()) {
      if (maneuver_is_irreversible()) {
        enter_manual_review("lifecycle deactivated during an irreversible maneuver");
      } else {
        enter_operational_hold("lifecycle deactivated; active task preserved");
      }
    } else {
      state_ = PrecisionDockServerState::kInactive;
      detail_ = "lifecycle inactive";
    }
    return true;
  }
  lifecycle_active_ = true;
  if (!active_goal_.has_value()) {
    state_ = PrecisionDockServerState::kIdle;
    detail_ = "awaiting an exact reviewed PrecisionDock goal";
  }
  return true;
}

bool PrecisionDockActionServerCore::accept_goal(
  const Action::Goal & goal, TimePoint now) noexcept
{
  if (!advance_clock(now) || !lifecycle_active_ || active_goal_.has_value() ||
    state_ == PrecisionDockServerState::kFault ||
    state_ == PrecisionDockServerState::kManualReviewHold ||
    !identity_is_new(goal.mission_epoch, goal.action_token))
  {
    return false;
  }
  try {
    if (!goal_matches_reviewed_contract(goal)) {
      return false;
    }
  } catch (...) {
    return false;
  }

  active_goal_ = goal;
  last_accepted_epoch_ = goal.mission_epoch;
  last_accepted_token_ = goal.action_token;
  goal_accepted_at_ = now;
  reset_active_samples();
  state_ = PrecisionDockServerState::kAwaitingSources;
  detail_ = goal.maneuver == Action::Goal::MANEUVER_APPROACH ?
    "awaiting bound geometry and sole-owner physical feedback" :
    "awaiting sole-owner physical feedback";
  return true;
}

bool PrecisionDockActionServerCore::release_goal(
  DockingActionIdentity identity, TimePoint now) noexcept
{
  if (!advance_clock(now) || !lifecycle_active_ ||
    state_ != PrecisionDockServerState::kSucceeded ||
    !identity_matches(identity.mission_epoch, identity.action_token))
  {
    return false;
  }
  active_goal_.reset();
  goal_accepted_at_.reset();
  reset_active_samples();
  state_ = PrecisionDockServerState::kIdle;
  detail_ = "completed PrecisionDock identity released";
  return true;
}

bool PrecisionDockActionServerCore::cancel_goal(
  DockingActionIdentity identity, TimePoint now) noexcept
{
  if (!advance_clock(now) || !active_goal_.has_value() ||
    !identity_matches(identity.mission_epoch, identity.action_token) ||
    state_ == PrecisionDockServerState::kSucceeded ||
    state_ == PrecisionDockServerState::kFault ||
    state_ == PrecisionDockServerState::kManualReviewHold)
  {
    return false;
  }
  if (maneuver_is_irreversible()) {
    enter_manual_review("cancel requested during irreversible precision work");
    return false;
  }
  active_goal_.reset();
  goal_accepted_at_.reset();
  reset_active_samples();
  state_ = lifecycle_active_ ? PrecisionDockServerState::kIdle :
    PrecisionDockServerState::kInactive;
  detail_ = "pre-contact pickup approach canceled into parking hold";
  return true;
}

bool PrecisionDockActionServerCore::observe_bound_geometry(
  const tjy_forklift_interfaces::msg::BoundPrecisionGeometry & geometry,
  TimePoint received_at) noexcept
{
  if (!advance_clock(received_at) || !lifecycle_active_ || !active_goal_.has_value() ||
    state_ == PrecisionDockServerState::kFault ||
    state_ == PrecisionDockServerState::kManualReviewHold ||
    state_ == PrecisionDockServerState::kSucceeded)
  {
    return false;
  }
  // Visual data is irrelevant to insertion and withdrawal and is intentionally
  // not cached: it can never advance an irreversible maneuver.
  if (active_goal_->maneuver != Action::Goal::MANEUVER_APPROACH) {
    return false;
  }
  if (!identity_matches(geometry.mission_epoch, geometry.action_token)) {
    enter_manual_review("bound geometry identity does not match the active goal");
    return false;
  }
  if (!geometry.valid) {
    geometry_.reset();
    geometry_received_at_.reset();
    enter_operational_hold("bound precision geometry is unavailable");
    return false;
  }
  if (geometry.header.frame_id != config_.expected_geometry_frame ||
    geometry.binding_revision == 0U ||
    geometry.binding_revision <= last_binding_revision_ ||
    geometry.source_observation_revision == 0U ||
    geometry.source_observation_revision <= last_source_observation_revision_ ||
    !finite_geometry(geometry))
  {
    enter_manual_review("bound geometry frame, value or revision is invalid/replayed");
    return false;
  }
  last_binding_revision_ = geometry.binding_revision;
  last_source_observation_revision_ = geometry.source_observation_revision;
  geometry_ = geometry;
  geometry_received_at_ = received_at;
  maybe_publish_approach_feedback(received_at);
  return state_ != PrecisionDockServerState::kManualReviewHold &&
         state_ != PrecisionDockServerState::kFault;
}

bool PrecisionDockActionServerCore::observe_owner_physical(
  const tjy_forklift_interfaces::msg::DockingTransferStatus & physical,
  TimePoint received_at) noexcept
{
  if (!advance_clock(received_at) || !lifecycle_active_ || !active_goal_.has_value() ||
    state_ == PrecisionDockServerState::kFault ||
    state_ == PrecisionDockServerState::kManualReviewHold ||
    state_ == PrecisionDockServerState::kSucceeded)
  {
    return false;
  }
  if (!identity_matches(physical.mission_epoch, physical.action_token)) {
    enter_manual_review("sole-owner physical feedback identity mismatch");
    return false;
  }
  if (physical.feedback_revision == 0U ||
    physical.feedback_revision <= last_physical_revision_ ||
    !physical.feedback_consistent)
  {
    enter_manual_review("sole-owner physical feedback is inconsistent or replayed");
    return false;
  }
  last_physical_revision_ = physical.feedback_revision;
  const bool insertion_progress_shape =
    active_goal_->maneuver == Action::Goal::MANEUVER_INSERT &&
    physical.lift_moving_known &&
    physical.fork_contact_known == physical.fork_inserted_known;
  // PICK的APPROACH只到达插叉前100 mm安全位，尚未授权不可逆INSERT。
  // 双PCAN没有接触/插入位，因此unknown可以保留为unknown；任何known-positive
  // 仍会在physical_state_allowed()中拒绝。DROP则必须证明载货基线。
  const bool pickup_approach_shape =
    active_goal_->maneuver == Action::Goal::MANEUVER_APPROACH &&
    active_goal_->station_id == "station_1" && physical.lift_moving_known &&
    (!physical.fork_contact_known || !physical.fork_contact) &&
    (!physical.fork_inserted_known || !physical.fork_inserted);
  const bool common_facts_known = physical.fork_contact_known &&
    physical.fork_inserted_known && physical.lift_moving_known;
  const bool required_facts_known = insertion_progress_shape || pickup_approach_shape ||
    (common_facts_known &&
    (active_goal_->maneuver != Action::Goal::MANEUVER_WITHDRAW ||
    physical.target_height_reached_known));
  if (!required_facts_known) {
    physical_.reset();
    physical_received_at_.reset();
    enter_operational_hold("required sole-owner physical facts are unknown");
    return false;
  }
  if (physical.fork_inserted && !physical.fork_contact) {
    enter_manual_review("sole-owner physical feedback contradicts fork contact");
    return false;
  }
  physical_ = physical;
  physical_received_at_ = received_at;
  if (!physical_state_allowed(physical)) {
    return false;
  }

  if (active_goal_->maneuver == Action::Goal::MANEUVER_APPROACH) {
    maybe_publish_approach_feedback(received_at);
  } else {
    publish_transfer_feedback(physical);
    if (active_goal_->maneuver == Action::Goal::MANEUVER_INSERT &&
      physical.fork_contact_known && physical.fork_inserted_known &&
      physical.fork_contact && physical.fork_inserted && !physical.lift_moving)
    {
      succeed("sole-owner feedback verified fork insertion");
    } else if (active_goal_->maneuver == Action::Goal::MANEUVER_WITHDRAW &&
      !physical.fork_contact && !physical.fork_inserted &&
      !physical.lift_moving && physical.target_height_reached)
    {
      succeed("sole-owner feedback verified fork withdrawal");
    } else {
      state_ = PrecisionDockServerState::kExecuting;
      detail_ = "physical maneuver awaiting verified completion";
    }
  }
  return state_ != PrecisionDockServerState::kManualReviewHold &&
         state_ != PrecisionDockServerState::kFault;
}

PrecisionDockServerSnapshot PrecisionDockActionServerCore::tick(TimePoint now) noexcept
{
  if (!advance_clock(now) || !active_goal_.has_value() ||
    state_ == PrecisionDockServerState::kSucceeded ||
    state_ == PrecisionDockServerState::kManualReviewHold ||
    state_ == PrecisionDockServerState::kFault)
  {
    return snapshot();
  }
  const auto goal_age = goal_accepted_at_.has_value() ?
    now - *goal_accepted_at_ : Duration::max();
  const bool physical_stale = !physical_received_at_.has_value() ?
    goal_age >= config_.physical_timeout :
    now - *physical_received_at_ >= config_.physical_timeout;
  if (active_goal_->maneuver != Action::Goal::MANEUVER_APPROACH) {
    if (physical_stale) {
      if (active_goal_->maneuver == Action::Goal::MANEUVER_INSERT) {
        enter_operational_hold(
          "insertion evidence lease expired; PARK while fusion decides reversibility");
      } else {
        enter_manual_review("physical feedback lease expired during irreversible maneuver");
      }
    }
    return snapshot();
  }
  const bool geometry_stale = !geometry_received_at_.has_value() ?
    goal_age >= config_.geometry_timeout :
    now - *geometry_received_at_ >= config_.geometry_timeout;
  if (geometry_stale || physical_stale) {
    if (maneuver_is_irreversible()) {
      enter_manual_review("precision source lease expired with physical transfer already present");
    } else {
      enter_operational_hold("precision source lease expired before contact; task preserved");
    }
  }
  return snapshot();
}

PrecisionDockServerSnapshot PrecisionDockActionServerCore::snapshot() const
{
  PrecisionDockServerSnapshot output;
  output.state = state_;
  output.active_goal = active_goal_;
  output.feedback = feedback_;
  output.result = result_;
  output.task_preserved = active_goal_.has_value() &&
    state_ != PrecisionDockServerState::kSucceeded;
  output.process_should_exit = false;
  output.detail = detail_;
  return output;
}

bool PrecisionDockActionServerCore::advance_clock(TimePoint now) noexcept
{
  if (clock_observed_ && now < last_clock_observation_) {
    lifecycle_active_ = false;
    state_ = PrecisionDockServerState::kFault;
    detail_ = "steady clock regressed";
    feedback_.reset();
    result_.reset();
    return false;
  }
  last_clock_observation_ = now;
  clock_observed_ = true;
  return true;
}

bool PrecisionDockActionServerCore::goal_matches_reviewed_contract(
  const Action::Goal & goal) const
{
  if (goal.mission_epoch == 0U || goal.action_token == 0U) {
    return false;
  }
  const auto station = station_number(goal.station_id);
  const auto mode = station == 1U ? TransferMode::kPickup : TransferMode::kDropoff;
  if ((mode == TransferMode::kPickup &&
    goal.maneuver == Action::Goal::MANEUVER_WITHDRAW) ||
    (mode == TransferMode::kDropoff &&
    goal.maneuver == Action::Goal::MANEUVER_INSERT))
  {
    return false;
  }
  const auto action = action_for_maneuver(goal.maneuver);
  const auto phase = action == DockingAction::kPrecisionApproach ?
    DockingPhase::kPrecisionApproach : DockingPhase::kInsertOrWithdraw;
  const auto profile = make_docking_task_profile(vehicle_, mission_, mode, station);
  const auto expected = make_precision_goal(
    profile,
    {phase, action, goal.mission_epoch, 1U, goal.action_token, true, false},
    vehicle_, mission_);
  return expected.mission_epoch == goal.mission_epoch &&
         expected.action_token == goal.action_token &&
         expected.station_id == goal.station_id &&
         expected.maneuver == goal.maneuver &&
         same_pose(expected.target_pose, goal.target_pose);
}

bool PrecisionDockActionServerCore::identity_matches(
  std::uint64_t epoch, std::uint64_t token) const noexcept
{
  return active_goal_.has_value() && epoch != 0U && token != 0U &&
         epoch == active_goal_->mission_epoch && token == active_goal_->action_token;
}

bool PrecisionDockActionServerCore::identity_is_new(
  std::uint64_t epoch, std::uint64_t token) const noexcept
{
  if (epoch == 0U || token == 0U) {
    return false;
  }
  return last_accepted_epoch_ == 0U || epoch > last_accepted_epoch_ ||
         (epoch == last_accepted_epoch_ && token > last_accepted_token_);
}

bool PrecisionDockActionServerCore::maneuver_is_irreversible() const noexcept
{
  if (!active_goal_.has_value()) {
    return false;
  }
  // 已装载托盘的drop-off approach仍是可停车、可退回安全对齐点的运输阶段。
  // 只有插叉/拔叉或正在升降才跨过不可盲重放边界。
  return active_goal_->maneuver != Action::Goal::MANEUVER_APPROACH ||
         (physical_.has_value() && physical_->lift_moving);
}

bool PrecisionDockActionServerCore::physical_state_allowed(
  const tjy_forklift_interfaces::msg::DockingTransferStatus & physical) noexcept
{
  if (!active_goal_.has_value()) {
    return false;
  }
  if (active_goal_->maneuver == Action::Goal::MANEUVER_APPROACH) {
    const bool pickup = active_goal_->station_id == "station_1";
    const bool allowed = pickup ?
      ((!physical.fork_contact_known || !physical.fork_contact) &&
      (!physical.fork_inserted_known || !physical.fork_inserted) &&
      physical.lift_moving_known && !physical.lift_moving) :
      (physical.fork_contact_known && physical.fork_contact &&
      physical.fork_inserted_known && physical.fork_inserted &&
      physical.lift_moving_known && !physical.lift_moving);
    if (!allowed) {
      enter_manual_review(
        pickup ?
        "pickup approach received pre-existing contact/insertion/lift state" :
        "drop-off approach lacks owner-verified insertion/contact or is lifting");
    }
    return allowed;
  }
  if (active_goal_->maneuver == Action::Goal::MANEUVER_INSERT) {
    if (physical.fork_contact_known != physical.fork_inserted_known) {
      enter_manual_review("insertion evidence known bits disagree");
      return false;
    }
    if (physical.lift_moving) {
      enter_manual_review("lift motion is forbidden during fork insertion");
      return false;
    }
    return true;
  }
  if (active_goal_->maneuver == Action::Goal::MANEUVER_WITHDRAW) {
    if (physical.lift_moving || !physical.target_height_reached) {
      enter_manual_review("withdrawal requires stationary verified transfer height");
      return false;
    }
    return true;
  }
  enter_manual_review("active goal carries an unknown maneuver");
  return false;
}

void PrecisionDockActionServerCore::maybe_publish_approach_feedback(TimePoint now) noexcept
{
  if (!active_goal_.has_value() || !geometry_.has_value() || !physical_.has_value() ||
    !geometry_received_at_.has_value() || !physical_received_at_.has_value() ||
    now - *geometry_received_at_ >= config_.geometry_timeout ||
    now - *physical_received_at_ >= config_.physical_timeout)
  {
    state_ = PrecisionDockServerState::kAwaitingSources;
    detail_ = "awaiting fresh geometry and sole-owner physical feedback";
    return;
  }
  if (!physical_state_allowed(*physical_)) {
    return;
  }

  Action::Feedback output;
  output.mission_epoch = active_goal_->mission_epoch;
  output.action_token = active_goal_->action_token;
  output.phase = "approach";
  output.observation.header = geometry_->header;
  output.observation.mission_epoch = active_goal_->mission_epoch;
  output.observation.action_token = active_goal_->action_token;
  output.observation.observation_revision = geometry_->binding_revision;
  output.observation.longitudinal_error_m = geometry_->longitudinal_error_m;
  output.observation.lateral_or_center_error_m = geometry_->lateral_error_m;
  output.observation.heading_or_yaw_error_rad = geometry_->heading_error_rad;
  // These facts are copied only from the injected sole-owner path. There is no
  // conversion from a visual value, status string or geometry threshold.
  output.observation.fork_contact = physical_->fork_contact;
  output.observation.fork_inserted = physical_->fork_inserted;
  output.observation.feedback_consistent = physical_->feedback_consistent;
  output.transfer_status = *physical_;
  feedback_ = output;

  const bool pickup = active_goal_->station_id == "station_1";
  const auto lateral = std::abs(geometry_->lateral_error_m);
  const auto heading = std::abs(geometry_->heading_error_rad);
  const auto longitudinal = std::abs(geometry_->longitudinal_error_m);
  const bool longitudinal_ok = longitudinal <= config_.longitudinal_tolerance_m;
  const bool position_ok = lateral <= (pickup ?
      config_.pickup_lateral_tolerance_m : config_.placement_center_tolerance_m);
  const bool heading_ok = pickup ?
    heading < config_.pickup_heading_limit_rad :
    heading <= config_.placement_yaw_tolerance_rad;
  if (longitudinal_ok && position_ok && heading_ok) {
    ++stable_observations_;
  } else {
    stable_observations_ = 0U;
  }
  state_ = PrecisionDockServerState::kExecuting;
  detail_ = "fresh merged precision feedback available";
  if (stable_observations_ >= config_.stable_observations_required) {
    succeed("configured consecutive precision observations accepted");
  }
}

void PrecisionDockActionServerCore::publish_transfer_feedback(
  const tjy_forklift_interfaces::msg::DockingTransferStatus & physical) noexcept
{
  if (!active_goal_.has_value()) {
    return;
  }
  Action::Feedback output;
  output.mission_epoch = active_goal_->mission_epoch;
  output.action_token = active_goal_->action_token;
  output.phase = active_goal_->maneuver == Action::Goal::MANEUVER_INSERT ?
    "insert" : "withdraw";
  output.transfer_status = physical;
  feedback_ = output;
}

void PrecisionDockActionServerCore::succeed(const char * detail) noexcept
{
  if (!active_goal_.has_value()) {
    enter_manual_review("completion attempted without an active goal");
    return;
  }
  Action::Result output;
  output.mission_epoch = active_goal_->mission_epoch;
  output.action_token = active_goal_->action_token;
  output.success = true;
  output.message = detail;
  result_ = output;
  state_ = PrecisionDockServerState::kSucceeded;
  detail_ = detail;
}

void PrecisionDockActionServerCore::enter_operational_hold(const char * detail) noexcept
{
  if (state_ != PrecisionDockServerState::kManualReviewHold &&
    state_ != PrecisionDockServerState::kFault)
  {
    state_ = PrecisionDockServerState::kOperationalHold;
    detail_ = detail;
    result_.reset();
  }
}

void PrecisionDockActionServerCore::enter_manual_review(const char * detail) noexcept
{
  state_ = PrecisionDockServerState::kManualReviewHold;
  detail_ = detail;
  result_.reset();
  lifecycle_active_ = false;
}

void PrecisionDockActionServerCore::reset_active_samples() noexcept
{
  geometry_.reset();
  physical_.reset();
  feedback_.reset();
  result_.reset();
  geometry_received_at_.reset();
  physical_received_at_.reset();
  stable_observations_ = 0U;
}

const char * precision_dock_server_state_name(PrecisionDockServerState state) noexcept
{
  switch (state) {
    case PrecisionDockServerState::kDisabled: return "disabled";
    case PrecisionDockServerState::kInactive: return "inactive";
    case PrecisionDockServerState::kIdle: return "idle";
    case PrecisionDockServerState::kAwaitingSources: return "awaiting_sources";
    case PrecisionDockServerState::kExecuting: return "executing";
    case PrecisionDockServerState::kSucceeded: return "succeeded";
    case PrecisionDockServerState::kOperationalHold: return "operational_hold";
    case PrecisionDockServerState::kManualReviewHold: return "manual_review_hold";
    case PrecisionDockServerState::kFault: return "fault";
    default: return "unknown";
  }
}

}  // namespace tjy_forklift_docking
