#include "tjy_forklift_docking/docking_action_contract.hpp"

#include <cmath>
#include <string>

namespace tjy_forklift_docking
{
namespace
{

bool endpoint_accepts(
  DockingActionEndpoint endpoint, DockingAction action) noexcept
{
  switch (endpoint) {
    case DockingActionEndpoint::kPrecisionDock:
      return action == DockingAction::kPrecisionApproach ||
             action == DockingAction::kInsertForks ||
             action == DockingAction::kWithdrawForks;
    case DockingActionEndpoint::kStationPivot:
      return action == DockingAction::kStationPivot;
    case DockingActionEndpoint::kSetForkHeight:
      return action == DockingAction::kSetTransferHeight;
    case DockingActionEndpoint::kRetreatClear:
      return action == DockingAction::kRetreatClear;
    default:
      return false;
  }
}

DockingActionIdentity identity(
  std::uint64_t mission_epoch, std::uint64_t action_token) noexcept
{
  return {mission_epoch, action_token};
}

}  // namespace

bool action_identity_matches(
  const DockingDecision & decision,
  DockingActionEndpoint endpoint,
  DockingActionIdentity candidate) noexcept
{
  return candidate.mission_epoch != 0U && candidate.action_token != 0U &&
         candidate.mission_epoch == decision.mission_epoch &&
         candidate.action_token == decision.action_token &&
         endpoint_accepts(endpoint, decision.action);
}

bool precision_goal_matches(
  const DockingDecision & decision,
  const tjy_forklift_interfaces::action::PrecisionDock::Goal & goal) noexcept
{
  using Goal = tjy_forklift_interfaces::action::PrecisionDock::Goal;
  if (!action_identity_matches(
      decision, DockingActionEndpoint::kPrecisionDock, action_identity(goal)))
  {
    return false;
  }
  switch (decision.action) {
    case DockingAction::kPrecisionApproach:
      return goal.maneuver == Goal::MANEUVER_APPROACH;
    case DockingAction::kInsertForks:
      return goal.maneuver == Goal::MANEUVER_INSERT;
    case DockingAction::kWithdrawForks:
      return goal.maneuver == Goal::MANEUVER_WITHDRAW;
    default:
      return false;
  }
}

bool station_pivot_goal_matches(
  const DockingDecision & decision,
  const tjy_forklift_interfaces::action::StationPivot::Goal & goal) noexcept
{
  return action_identity_matches(
    decision, DockingActionEndpoint::kStationPivot, action_identity(goal));
}

bool fork_height_goal_matches(
  const DockingDecision & decision,
  TransferMode mode,
  const tjy_forklift_interfaces::action::SetForkHeight::Goal & goal,
  const tjy_forklift_config::VehicleConfiguration & vehicle) noexcept
{
  if (!action_identity_matches(
      decision, DockingActionEndpoint::kSetForkHeight, action_identity(goal)))
  {
    return false;
  }
  if (mode == TransferMode::kPickup) {
    return goal.target_height_m == vehicle.fork.transport_height_m &&
           goal.tolerance_m == vehicle.fork.transport_tolerance_m;
  }
  if (mode == TransferMode::kDropoff) {
    return goal.target_height_m == vehicle.fork.pickup_and_dropoff_height_m &&
           goal.tolerance_m == vehicle.fork.pickup_dropoff_tolerance_m;
  }
  return false;
}

DockingActionIdentity action_identity(
  const tjy_forklift_interfaces::action::PrecisionDock::Goal & goal) noexcept
{
  return identity(goal.mission_epoch, goal.action_token);
}

DockingActionIdentity action_identity(
  const tjy_forklift_interfaces::action::PrecisionDock::Feedback & feedback) noexcept
{
  return identity(feedback.mission_epoch, feedback.action_token);
}

DockingActionIdentity action_identity(
  const tjy_forklift_interfaces::action::PrecisionDock::Result & result) noexcept
{
  return identity(result.mission_epoch, result.action_token);
}

DockingActionIdentity action_identity(
  const tjy_forklift_interfaces::action::StationPivot::Goal & goal) noexcept
{
  return identity(goal.mission_epoch, goal.action_token);
}

DockingActionIdentity action_identity(
  const tjy_forklift_interfaces::action::StationPivot::Feedback & feedback) noexcept
{
  return identity(feedback.mission_epoch, feedback.action_token);
}

DockingActionIdentity action_identity(
  const tjy_forklift_interfaces::action::StationPivot::Result & result) noexcept
{
  return identity(result.mission_epoch, result.action_token);
}

DockingActionIdentity action_identity(
  const tjy_forklift_interfaces::action::SetForkHeight::Goal & goal) noexcept
{
  return identity(goal.mission_epoch, goal.action_token);
}

DockingActionIdentity action_identity(
  const tjy_forklift_interfaces::action::SetForkHeight::Feedback & feedback) noexcept
{
  return identity(feedback.mission_epoch, feedback.action_token);
}

DockingActionIdentity action_identity(
  const tjy_forklift_interfaces::action::SetForkHeight::Result & result) noexcept
{
  return identity(result.mission_epoch, result.action_token);
}

DockingActionIdentity action_identity(
  const tjy_forklift_interfaces::action::RetreatClear::Goal & goal) noexcept
{
  return identity(goal.mission_epoch, goal.action_token);
}

DockingActionIdentity action_identity(
  const tjy_forklift_interfaces::action::RetreatClear::Feedback & feedback) noexcept
{
  return identity(feedback.mission_epoch, feedback.action_token);
}

DockingActionIdentity action_identity(
  const tjy_forklift_interfaces::action::RetreatClear::Result & result) noexcept
{
  return identity(result.mission_epoch, result.action_token);
}

bool valid_transfer_goal(
  const tjy_forklift_interfaces::action::TransferLoad::Goal & goal,
  const tjy_forklift_config::VehicleConfiguration & vehicle) noexcept
{
  using Goal = tjy_forklift_interfaces::action::TransferLoad::Goal;
  if (goal.mission_epoch == 0U || goal.transfer_token == 0U ||
    goal.station_id.empty() ||
    goal.load_id != vehicle.geometry.load_profile_id ||
    !std::isfinite(goal.target_height_m))
  {
    return false;
  }
  if (goal.operation == Goal::PICK) {
    return (goal.mission_step == Goal::MISSION_STEP_FIRST_PICKUP ||
           goal.mission_step == Goal::MISSION_STEP_SECOND_PICKUP) &&
           goal.station_id == "station_1" &&
           goal.target_height_m == vehicle.fork.transport_height_m;
  }
  if (goal.operation == Goal::DROP) {
    const bool exact_step_station =
      (goal.mission_step == Goal::MISSION_STEP_STATION_2_DROPOFF &&
      goal.station_id == "station_2") ||
      (goal.mission_step == Goal::MISSION_STEP_STATION_3_DROPOFF &&
      goal.station_id == "station_3");
    return exact_step_station &&
           goal.target_height_m == vehicle.fork.pickup_and_dropoff_height_m;
  }
  return false;
}

bool transfer_goal_matches(
  const ActiveTransferTask & task,
  const tjy_forklift_interfaces::action::TransferLoad::Goal & goal,
  const tjy_forklift_config::VehicleConfiguration & vehicle) noexcept
{
  if (task.mission_epoch == 0U || task.transfer_token == 0U ||
    task.station_id == 0U ||
    goal.mission_epoch != task.mission_epoch ||
    goal.transfer_token != task.transfer_token ||
    goal.mission_step != task.mission_step ||
    goal.station_id != "station_" + std::to_string(task.station_id) ||
    !valid_transfer_goal(goal, vehicle))
  {
    return false;
  }
  using Goal = tjy_forklift_interfaces::action::TransferLoad::Goal;
  if (task.mode == TransferMode::kPickup) {
    return goal.operation == Goal::PICK;
  }
  if (task.mode == TransferMode::kDropoff) {
    return goal.operation == Goal::DROP;
  }
  return false;
}

bool transfer_identity_matches(
  const ActiveTransferTask & task,
  const tjy_forklift_interfaces::action::TransferLoad::Feedback & feedback) noexcept
{
  return task.mission_epoch != 0U && task.transfer_token != 0U &&
         feedback.mission_epoch == task.mission_epoch &&
         feedback.transfer_token == task.transfer_token;
}

bool transfer_identity_matches(
  const ActiveTransferTask & task,
  const tjy_forklift_interfaces::action::TransferLoad::Result & result) noexcept
{
  return task.mission_epoch != 0U && task.transfer_token != 0U &&
         result.mission_epoch == task.mission_epoch &&
         result.transfer_token == task.transfer_token;
}

}  // namespace tjy_forklift_docking
