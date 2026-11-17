#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_docking/docking_action_contract.hpp"
#include "tjy_forklift_docking/docking_task_profile.hpp"

namespace config = tjy_forklift_config;
namespace docking = tjy_forklift_docking;

namespace
{

config::RuntimeConfiguration runtime_config()
{
  return config::load_runtime_configuration(
    TJY_VEHICLE_CONFIG_PATH, TJY_MISSION_CONFIG_PATH);
}

docking::DockingDecision action_decision(
  docking::DockingAction action, std::uint64_t epoch = 9U,
  std::uint64_t token = 12U)
{
  docking::DockingDecision value;
  value.action = action;
  value.mission_epoch = epoch;
  value.action_token = token;
  return value;
}

}  // namespace

TEST(DockingTaskProfile, PickupUsesOnlyReviewedStationAndVehicleValues)
{
  const auto config = runtime_config();
  const auto profile = docking::make_docking_task_profile(
    config.vehicle, config.mission, 0U, docking::TransferMode::kPickup, 1U);

  EXPECT_EQ(profile.station_name, "station_1");
  EXPECT_EQ(profile.frame_id, config.mission.frame_id);
  EXPECT_EQ(profile.load_id, config.vehicle.geometry.load_profile_id);
  EXPECT_DOUBLE_EQ(
    profile.reviewed_alignment_pose.x_m, config.mission.station_1.pre_dock_pose.x_m);
  const auto expected_axis = docking::make_station_1_pivot_axis_pose(config.mission, 0U);
  EXPECT_DOUBLE_EQ(expected_axis.x_m, config.mission.station_1.pivot_axis_pose.x_m);
  EXPECT_DOUBLE_EQ(expected_axis.y_m, config.mission.station_1.pivot_axis_pose.y_m);
  EXPECT_DOUBLE_EQ(profile.navigation_alignment_pose.x_m, expected_axis.x_m);
  EXPECT_DOUBLE_EQ(profile.navigation_alignment_pose.y_m, expected_axis.y_m);
  EXPECT_NEAR(
    std::remainder(
      profile.navigation_alignment_pose.yaw_rad -
      (config.mission.station_1.dock_pose.yaw_rad +
      config.mission.station_1.first_arrival_yaw_offset_rad),
      2.0 * std::acos(-1.0)),
    0.0, 1e-12);
  EXPECT_DOUBLE_EQ(
    profile.retreat_clear_pose.x_m, config.mission.station_1.pre_dock_pose.x_m);
  EXPECT_DOUBLE_EQ(
    profile.transfer_target_height_m, config.vehicle.fork.transport_height_m);
  EXPECT_DOUBLE_EQ(
    profile.transfer_tolerance_m, config.vehicle.fork.transport_tolerance_m);

  const auto transfer = docking::make_transfer_goal(
    profile, 9U, 21U, config.vehicle, config.mission);
  EXPECT_TRUE(docking::valid_transfer_goal(transfer, config.vehicle));
  EXPECT_EQ(transfer.transfer_token, 21U);
  EXPECT_EQ(transfer.mission_step, 0U);
  EXPECT_EQ(transfer.operation, decltype(transfer)::PICK);

  const auto fork = docking::make_fork_height_goal(
    profile, action_decision(docking::DockingAction::kSetTransferHeight),
    config.vehicle, config.mission);
  EXPECT_EQ(fork.mission_epoch, 9U);
  EXPECT_EQ(fork.action_token, 12U);
  EXPECT_DOUBLE_EQ(fork.target_height_m, config.vehicle.fork.transport_height_m);

  const auto precision = docking::make_precision_goal(
    profile, action_decision(docking::DockingAction::kPrecisionApproach),
    config.vehicle, config.mission);
  EXPECT_EQ(precision.maneuver, decltype(precision)::MANEUVER_APPROACH);
  EXPECT_EQ(precision.station_id, "station_1");
  EXPECT_DOUBLE_EQ(
    precision.target_pose.pose.position.x, profile.nominal_dock_pose.x_m);
}

TEST(DockingTaskProfile, StationOneReturnUsesOppositeArrivalYawAndSamePivotAxis)
{
  const auto config = runtime_config();
  const auto first = docking::make_docking_task_profile(
    config.vehicle, config.mission, 0U, docking::TransferMode::kPickup, 1U);
  const auto second = docking::make_docking_task_profile(
    config.vehicle, config.mission, 2U, docking::TransferMode::kPickup, 1U);

  EXPECT_DOUBLE_EQ(first.reviewed_alignment_pose.x_m, second.reviewed_alignment_pose.x_m);
  EXPECT_DOUBLE_EQ(first.reviewed_alignment_pose.y_m, second.reviewed_alignment_pose.y_m);
  EXPECT_NE(first.navigation_alignment_pose.yaw_rad, second.navigation_alignment_pose.yaw_rad);
  EXPECT_NEAR(
    std::remainder(
      second.navigation_alignment_pose.yaw_rad -
      (config.mission.station_1.dock_pose.yaw_rad +
      config.mission.station_1.return_arrival_yaw_offset_rad),
      2.0 * std::acos(-1.0)),
    0.0, 1e-12);

  const auto pivot = docking::make_station_pivot_goal(
    second, action_decision(docking::DockingAction::kStationPivot),
    config.vehicle, config.mission);
  EXPECT_DOUBLE_EQ(pivot.pivot_axis_pose.pose.position.x, second.navigation_alignment_pose.x_m);
  EXPECT_DOUBLE_EQ(pivot.pivot_axis_pose.pose.position.y, second.navigation_alignment_pose.y_m);
  EXPECT_DOUBLE_EQ(pivot.target_yaw_rad, second.nominal_dock_pose.yaw_rad);
}

TEST(DockingTaskProfile, DropoffUsesDedicatedClearPoseAndLowerHeight)
{
  const auto config = runtime_config();
  for (const std::uint32_t station : {2U, 3U}) {
    const auto profile = docking::make_docking_task_profile(
      config.vehicle, config.mission, station == 2U ? 1U : 3U,
      docking::TransferMode::kDropoff, station);
    const auto expected = station == 2U ? config.mission.station_2.retreat_clear_pose :
      config.mission.station_3.retreat_clear_pose;
    EXPECT_DOUBLE_EQ(profile.retreat_clear_pose.x_m, expected.x_m);
    EXPECT_DOUBLE_EQ(profile.retreat_clear_pose.y_m, expected.y_m);
    EXPECT_DOUBLE_EQ(
      profile.transfer_target_height_m,
      config.vehicle.fork.pickup_and_dropoff_height_m);

    const auto retreat = docking::make_retreat_clear_goal(
      profile, action_decision(docking::DockingAction::kRetreatClear),
      config.vehicle, config.mission);
    EXPECT_EQ(retreat.mission_epoch, 9U);
    EXPECT_EQ(retreat.action_token, 12U);
    EXPECT_EQ(retreat.clear_pose.header.frame_id, config.mission.frame_id);
    EXPECT_DOUBLE_EQ(retreat.clear_pose.pose.position.x, expected.x_m);
    EXPECT_NEAR(
      2.0 * std::atan2(
        retreat.clear_pose.pose.orientation.z,
        retreat.clear_pose.pose.orientation.w),
      expected.yaw_rad, 1e-12);
  }
}

TEST(DockingTaskProfile, DropoffUsesOnlyExplicitCenterlineArrivalHeading)
{
  auto config = runtime_config();
  config.mission.station_2.arrival_yaw_offset_rad = 1.5707963267948966;
  const auto profile = docking::make_docking_task_profile(
    config.vehicle, config.mission, 1U,
    docking::TransferMode::kDropoff, 2U);

  const auto expected = std::atan2(
    std::sin(config.mission.station_2.pre_dock_pose.yaw_rad +
      *config.mission.station_2.arrival_yaw_offset_rad),
    std::cos(config.mission.station_2.pre_dock_pose.yaw_rad +
      *config.mission.station_2.arrival_yaw_offset_rad));
  EXPECT_NEAR(profile.navigation_alignment_pose.yaw_rad, expected, 1e-12);
  EXPECT_NE(
    profile.navigation_alignment_pose.yaw_rad,
    profile.nominal_dock_pose.yaw_rad);
}

TEST(DockingTaskProfile, RejectsUnreviewedStationModeAndUnsafeGeometry)
{
  auto config = runtime_config();
  EXPECT_THROW(
    docking::make_docking_task_profile(
      config.vehicle, config.mission, 0U, docking::TransferMode::kPickup, 2U),
    std::invalid_argument);
  EXPECT_THROW(
    docking::make_docking_task_profile(
      config.vehicle, config.mission, 1U, docking::TransferMode::kDropoff, 1U),
    std::invalid_argument);

  config.vehicle.geometry.nominal_insertion_depth_m =
    config.vehicle.geometry.insertion_length_m + 0.01;
  EXPECT_THROW(
    docking::make_docking_task_profile(
      config.vehicle, config.mission, 0U, docking::TransferMode::kPickup, 1U),
    std::invalid_argument);
}

TEST(DockingTaskProfile, GoalFactoriesRejectWrongOrZeroDecisionIdentity)
{
  const auto config = runtime_config();
  const auto profile = docking::make_docking_task_profile(
    config.vehicle, config.mission, 0U, docking::TransferMode::kPickup, 1U);
  EXPECT_THROW(
    docking::make_transfer_goal(profile, 0U, 21U, config.vehicle, config.mission),
    std::invalid_argument);
  EXPECT_THROW(
    docking::make_transfer_goal(profile, 9U, 0U, config.vehicle, config.mission),
    std::invalid_argument);
  EXPECT_THROW(
    docking::make_fork_height_goal(
      profile, action_decision(docking::DockingAction::kInsertForks),
      config.vehicle, config.mission),
    std::invalid_argument);
  EXPECT_THROW(
    docking::make_precision_goal(
      profile, action_decision(docking::DockingAction::kRetreatClear),
      config.vehicle, config.mission),
    std::invalid_argument);
  EXPECT_THROW(
    docking::make_retreat_clear_goal(
      profile, action_decision(docking::DockingAction::kRetreatClear, 9U, 0U),
      config.vehicle, config.mission),
    std::invalid_argument);

  auto altered = profile;
  altered.transfer_target_height_m += 0.01;
  EXPECT_THROW(
    docking::make_transfer_goal(
      altered, 9U, 21U, config.vehicle, config.mission),
    std::invalid_argument);
}
