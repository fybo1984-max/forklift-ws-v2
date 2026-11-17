#include <gtest/gtest.h>

#include <limits>

#include "tjy_forklift_docking/docking_action_contract.hpp"

namespace docking = tjy_forklift_docking;
namespace actions = tjy_forklift_interfaces::action;

namespace
{

docking::DockingDecision decision(docking::DockingAction action)
{
  docking::DockingDecision value;
  value.action = action;
  value.mission_epoch = 9U;
  value.action_token = 12U;
  return value;
}

tjy_forklift_config::VehicleConfiguration vehicle()
{
  tjy_forklift_config::VehicleConfiguration value;
  value.geometry.load_profile_id = "standard_plastic_1200x1000";
  value.fork.pickup_and_dropoff_height_m = 0.095721;
  value.fork.transport_height_m = 0.2;
  return value;
}

}  // namespace

TEST(DockingActionContract, ExactEpochTokenAndEndpointAreRequired)
{
  const auto precision = decision(docking::DockingAction::kInsertForks);
  EXPECT_TRUE(docking::action_identity_matches(
      precision, docking::DockingActionEndpoint::kPrecisionDock, {9U, 12U}));
  EXPECT_FALSE(docking::action_identity_matches(
      precision, docking::DockingActionEndpoint::kPrecisionDock, {8U, 12U}));
  EXPECT_FALSE(docking::action_identity_matches(
      precision, docking::DockingActionEndpoint::kPrecisionDock, {9U, 11U}));
  EXPECT_FALSE(docking::action_identity_matches(
      precision, docking::DockingActionEndpoint::kSetForkHeight, {9U, 12U}));

  const auto height = decision(docking::DockingAction::kSetTransferHeight);
  EXPECT_TRUE(docking::action_identity_matches(
      height, docking::DockingActionEndpoint::kSetForkHeight, {9U, 12U}));
  const auto retreat = decision(docking::DockingAction::kRetreatClear);
  EXPECT_TRUE(docking::action_identity_matches(
      retreat, docking::DockingActionEndpoint::kRetreatClear, {9U, 12U}));
  const auto pivot = decision(docking::DockingAction::kStationPivot);
  EXPECT_TRUE(docking::action_identity_matches(
      pivot, docking::DockingActionEndpoint::kStationPivot, {9U, 12U}));
  EXPECT_FALSE(docking::action_identity_matches(
      pivot, docking::DockingActionEndpoint::kPrecisionDock, {9U, 12U}));
}

TEST(DockingActionContract, GeneratedActionMessagesCarryIdentityAcrossCallbacks)
{
  actions::PrecisionDock::Goal goal;
  goal.mission_epoch = 4U;
  goal.action_token = 5U;
  EXPECT_EQ(docking::action_identity(goal).mission_epoch, 4U);
  EXPECT_EQ(docking::action_identity(goal).action_token, 5U);

  actions::PrecisionDock::Feedback feedback;
  feedback.mission_epoch = 4U;
  feedback.action_token = 5U;
  EXPECT_EQ(docking::action_identity(feedback).mission_epoch, 4U);
  EXPECT_EQ(docking::action_identity(feedback).action_token, 5U);

  actions::PrecisionDock::Result result;
  result.mission_epoch = 4U;
  result.action_token = 5U;
  EXPECT_EQ(docking::action_identity(result).mission_epoch, 4U);
  EXPECT_EQ(docking::action_identity(result).action_token, 5U);
}

TEST(DockingActionContract, PrecisionManeuverMustMatchTokenBoundDecision)
{
  actions::PrecisionDock::Goal goal;
  goal.mission_epoch = 9U;
  goal.action_token = 12U;

  goal.maneuver = actions::PrecisionDock::Goal::MANEUVER_INSERT;
  EXPECT_TRUE(docking::precision_goal_matches(
      decision(docking::DockingAction::kInsertForks), goal));
  EXPECT_FALSE(docking::precision_goal_matches(
      decision(docking::DockingAction::kWithdrawForks), goal));

  goal.maneuver = actions::PrecisionDock::Goal::MANEUVER_APPROACH;
  EXPECT_TRUE(docking::precision_goal_matches(
      decision(docking::DockingAction::kPrecisionApproach), goal));
  goal.action_token = 11U;
  EXPECT_FALSE(docking::precision_goal_matches(
      decision(docking::DockingAction::kPrecisionApproach), goal));
}

TEST(DockingActionContract, TransferGoalAndCallbackIdentityFailClosed)
{
  actions::TransferLoad::Goal goal;
  goal.mission_epoch = 44U;
  goal.transfer_token = 77U;
  goal.mission_step = actions::TransferLoad::Goal::MISSION_STEP_FIRST_PICKUP;
  goal.operation = actions::TransferLoad::Goal::PICK;
  goal.station_id = "station_1";
  goal.load_id = "standard_plastic_1200x1000";
  goal.target_height_m = 0.2;
  EXPECT_TRUE(docking::valid_transfer_goal(goal, vehicle()));
  goal.transfer_token = 0U;
  EXPECT_FALSE(docking::valid_transfer_goal(goal, vehicle()));
  goal.transfer_token = 77U;

  goal.operation = 99U;
  EXPECT_FALSE(docking::valid_transfer_goal(goal, vehicle()));
  goal.operation = actions::TransferLoad::Goal::PICK;
  goal.target_height_m = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(docking::valid_transfer_goal(goal, vehicle()));
  goal.target_height_m = 0.2;
  goal.load_id = "unreviewed_load";
  EXPECT_FALSE(docking::valid_transfer_goal(goal, vehicle()));

  goal.load_id = "standard_plastic_1200x1000";
  goal.operation = actions::TransferLoad::Goal::DROP;
  goal.mission_step = actions::TransferLoad::Goal::MISSION_STEP_STATION_2_DROPOFF;
  goal.station_id = "station_2";
  goal.target_height_m = 0.095721;
  EXPECT_TRUE(docking::valid_transfer_goal(goal, vehicle()));
  goal.station_id = "station_1";
  EXPECT_FALSE(docking::valid_transfer_goal(goal, vehicle()));
  goal.station_id = "station_2";
  goal.target_height_m = 0.2;
  EXPECT_FALSE(docking::valid_transfer_goal(goal, vehicle()));

  actions::TransferLoad::Feedback feedback;
  feedback.mission_epoch = 44U;
  feedback.transfer_token = 77U;
  const docking::ActiveTransferTask task{
    44U, 77U, docking::TransferMode::kPickup, 1U, 0U};
  EXPECT_TRUE(docking::transfer_identity_matches(task, feedback));
  feedback.transfer_token = 76U;
  EXPECT_FALSE(docking::transfer_identity_matches(task, feedback));

  actions::TransferLoad::Result result;
  result.mission_epoch = 44U;
  result.transfer_token = 77U;
  EXPECT_TRUE(docking::transfer_identity_matches(task, result));
  result.mission_epoch = 45U;
  EXPECT_FALSE(docking::transfer_identity_matches(task, result));
}

TEST(DockingActionContract, TransferGoalMustMatchActiveMissionTask)
{
  auto goal = actions::TransferLoad::Goal{};
  goal.mission_epoch = 44U;
  goal.transfer_token = 77U;
  goal.mission_step = actions::TransferLoad::Goal::MISSION_STEP_FIRST_PICKUP;
  goal.operation = actions::TransferLoad::Goal::PICK;
  goal.station_id = "station_1";
  goal.load_id = "standard_plastic_1200x1000";
  goal.target_height_m = 0.2;
  const docking::ActiveTransferTask task{
    44U, 77U, docking::TransferMode::kPickup, 1U, 0U};
  EXPECT_TRUE(docking::transfer_goal_matches(task, goal, vehicle()));

  goal.transfer_token = 0U;
  EXPECT_FALSE(docking::transfer_goal_matches(task, goal, vehicle()));
  goal.transfer_token = 76U;
  EXPECT_FALSE(docking::transfer_goal_matches(task, goal, vehicle()));
  goal.transfer_token = 77U;
  goal.mission_epoch = 43U;
  EXPECT_FALSE(docking::transfer_goal_matches(task, goal, vehicle()));
  goal.mission_epoch = 44U;
  goal.station_id = "station_2";
  EXPECT_FALSE(docking::transfer_goal_matches(task, goal, vehicle()));
  goal.station_id = "station_1";
  goal.operation = actions::TransferLoad::Goal::DROP;
  EXPECT_FALSE(docking::transfer_goal_matches(task, goal, vehicle()));
}

TEST(DockingActionContract, TransferStepMustMatchTheFixedFourActionPlan)
{
  auto goal = actions::TransferLoad::Goal{};
  goal.mission_epoch = 9U;
  goal.transfer_token = 12U;
  goal.load_id = "standard_plastic_1200x1000";

  goal.mission_step = actions::TransferLoad::Goal::MISSION_STEP_SECOND_PICKUP;
  goal.operation = actions::TransferLoad::Goal::PICK;
  goal.station_id = "station_1";
  goal.target_height_m = 0.2;
  EXPECT_TRUE(docking::valid_transfer_goal(goal, vehicle()));
  goal.station_id = "station_2";
  EXPECT_FALSE(docking::valid_transfer_goal(goal, vehicle()));

  goal.mission_step = actions::TransferLoad::Goal::MISSION_STEP_STATION_3_DROPOFF;
  goal.operation = actions::TransferLoad::Goal::DROP;
  goal.station_id = "station_2";
  goal.target_height_m = 0.095721;
  EXPECT_FALSE(docking::valid_transfer_goal(goal, vehicle()));
  goal.station_id = "station_3";
  EXPECT_TRUE(docking::valid_transfer_goal(goal, vehicle()));
}

TEST(DockingActionContract, ForkHeightGoalMustMatchDecisionModeAndVehiclePolicy)
{
  actions::SetForkHeight::Goal goal;
  goal.mission_epoch = 9U;
  goal.action_token = 12U;
  goal.target_height_m = 0.2;
  goal.tolerance_m = 0.005;
  auto vehicle_config = vehicle();
  vehicle_config.fork.transport_tolerance_m = 0.005;
  vehicle_config.fork.pickup_dropoff_tolerance_m = 0.003;

  const auto current = decision(docking::DockingAction::kSetTransferHeight);
  EXPECT_TRUE(docking::fork_height_goal_matches(
      current, docking::TransferMode::kPickup, goal, vehicle_config));
  EXPECT_FALSE(docking::fork_height_goal_matches(
      current, docking::TransferMode::kDropoff, goal, vehicle_config));
  goal.tolerance_m = 0.004;
  EXPECT_FALSE(docking::fork_height_goal_matches(
      current, docking::TransferMode::kPickup, goal, vehicle_config));
  goal.tolerance_m = 0.005;
  goal.action_token = 11U;
  EXPECT_FALSE(docking::fork_height_goal_matches(
      current, docking::TransferMode::kPickup, goal, vehicle_config));
}
