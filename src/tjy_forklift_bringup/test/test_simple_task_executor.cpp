#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <limits>
#include <vector>

#include "tjy_forklift_bringup/simple_task_executor.hpp"
#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_mission/mission_runtime_config.hpp"

namespace
{

namespace bringup = tjy_forklift_bringup;
namespace mission = tjy_forklift_mission;

tjy_forklift_config::RuntimeConfiguration runtime_config()
{
  return tjy_forklift_config::load_runtime_configuration(
    TJY_VEHICLE_CONFIG_PATH, TJY_MISSION_CONFIG_PATH);
}

mission::MissionSnapshot initial_snapshot(
  const tjy_forklift_config::RuntimeConfiguration & runtime)
{
  mission::MissionSnapshot output;
  output.plan = mission::make_mission_plan(runtime.mission);
  output.task_epoch = 1U;
  return output;
}

void complete_current_action(bringup::SimpleTaskExecutor & executor)
{
  const auto command = executor.current_command();
  ASSERT_NE(command.action, bringup::SimpleTaskAction::kHold);
  ASSERT_NE(command.action, bringup::SimpleTaskAction::kFinalPark);
  ASSERT_TRUE(executor.report_action_succeeded(command.action, command.action_token));
}

}  // namespace

TEST(SimpleTaskExecutor, ReviewedLoadedPickupRevalidatesHeightBeforeRetreatAndRejectsReusedEvidence)
{
  const auto runtime = runtime_config();
  auto saved = initial_snapshot(runtime);
  saved.task_epoch = 16U;
  saved.revision = 62U;
  saved.action_progress = 7U;
  saved.state = mission::MissionState::kManualReviewHold;
  saved.recovery_boundary = mission::RecoveryBoundary::kLiftInProgress;
  saved.load_state = mission::MissionLoadState::kLoaded;
  bringup::ReviewedPickupRetreat reviewed;
  reviewed.snapshot_epoch = saved.task_epoch;
  reviewed.snapshot_revision = saved.revision;
  reviewed.frame_id = runtime.mission.frame_id;
  reviewed.path.insertion = {16U, 15U};
  reviewed.path.inserted_pose = {2.700156, 8.425220, 3.097686};
  reviewed.path.entry_pose = reviewed.path.inserted_pose;
  reviewed.path.entry_pose.x_m += runtime.vehicle.geometry.nominal_insertion_depth_m *
    std::cos(reviewed.path.inserted_pose.yaw_rad);
  reviewed.path.entry_pose.y_m += runtime.vehicle.geometry.nominal_insertion_depth_m *
    std::sin(reviewed.path.inserted_pose.yaw_rad);
  reviewed.observed_fork_height_m = runtime.vehicle.fork.transport_height_m;
  reviewed.carried_face.x = 0.325;
  reviewed.physical_state_confirmed = true;
  reviewed.evidence_record = "reviewed immutable field log";
  for (int invalid_case = 0; invalid_case < 11; ++invalid_case) {
    SCOPED_TRACE(invalid_case);
    auto invalid = reviewed;
    auto invalid_saved = saved;
    if (invalid_case == 0) {invalid.physical_state_confirmed = false;}
    if (invalid_case == 1) {++invalid.snapshot_revision;}
    if (invalid_case == 2) {invalid.observed_fork_height_m = 0.096;}
    if (invalid_case == 3) {invalid_saved.action_progress = 5U;}
    if (invalid_case == 4) {invalid.path.entry_pose.y_m += 0.5;}
    if (invalid_case == 5) {invalid_saved.current_step = 1U;}
    if (invalid_case == 6) {
      invalid_saved.recovery_boundary = mission::RecoveryBoundary::kFeedbackContradiction;
    }
    if (invalid_case == 7) {invalid.path.insertion.mission_epoch = 9U;}
    if (invalid_case == 8) {
      invalid.observed_fork_height_m = runtime.vehicle.fork.transport_height_m +
        runtime.vehicle.fork.transport_tolerance_m + 0.001;
    }
    if (invalid_case == 9) {
      invalid.observed_fork_height_m = runtime.vehicle.fork.pickup_and_dropoff_height_m +
        runtime.vehicle.fork.pickup_dropoff_tolerance_m;
    }
    if (invalid_case == 10) {
      invalid.observed_fork_height_m = std::numeric_limits<double>::quiet_NaN();
    }
    EXPECT_THROW(bringup::SimpleTaskExecutor(runtime, invalid_saved, invalid), std::runtime_error);
  }
  auto lift_hold = saved;
  lift_hold.action_progress = 6U;
  bringup::SimpleTaskExecutor reviewed_lift(runtime, lift_hold, reviewed);
  EXPECT_EQ(reviewed_lift.current_command().action, bringup::SimpleTaskAction::kSetForkHeight);
  EXPECT_EQ(reviewed_lift.snapshot().action_progress, 6U);
  auto below_transport = reviewed;
  below_transport.observed_fork_height_m = runtime.vehicle.fork.transport_height_m -
    runtime.vehicle.fork.transport_tolerance_m - 0.001;
  EXPECT_THROW(
    bringup::SimpleTaskExecutor(runtime, lift_hold, below_transport), std::runtime_error);
  bringup::SimpleTaskExecutor executor(runtime, saved, reviewed);
  EXPECT_EQ(executor.current_command().action, bringup::SimpleTaskAction::kSetForkHeight);
  EXPECT_EQ(executor.current_command().action_token, 16U);
  EXPECT_EQ(executor.snapshot().action_progress, 6U);
  EXPECT_FALSE(executor.report_action_succeeded(bringup::SimpleTaskAction::kRetreatClear, 17U));
  EXPECT_EQ(executor.decision().load_state, mission::MissionLoadState::kLoaded);
  EXPECT_GT(executor.snapshot().task_epoch, saved.task_epoch);
  EXPECT_THROW(bringup::SimpleTaskExecutor(runtime, executor.snapshot(), reviewed), std::runtime_error);
  bringup::SimpleTaskExecutor unreviewed(runtime, saved);
  EXPECT_EQ(unreviewed.current_command().action, bringup::SimpleTaskAction::kHold);
  complete_current_action(executor);
  EXPECT_EQ(executor.current_command().action, bringup::SimpleTaskAction::kRetreatClear);
  EXPECT_EQ(executor.current_command().action_token, 17U);
  EXPECT_EQ(executor.snapshot().action_progress, 7U);
  complete_current_action(executor);
  EXPECT_EQ(executor.current_command().station_id, 2U);
  EXPECT_EQ(executor.current_command().action, bringup::SimpleTaskAction::kPrepareTransportHeight);
  EXPECT_EQ(executor.snapshot().action_progress, 0U);
  // The field feedback was 0.181 m after a long stopped interval. Restoring a
  // reviewed supported pallet must dispatch the existing absolute-height action.
  reviewed.observed_fork_height_m = 0.1810185954933275;
  saved.current_step = 2U;
  bringup::SimpleTaskExecutor second(runtime, saved, reviewed);
  EXPECT_TRUE(second.decision().station_2_keepout_active);
  EXPECT_EQ(second.current_command().action, bringup::SimpleTaskAction::kSetForkHeight);
  complete_current_action(second);
  EXPECT_EQ(second.current_command().action, bringup::SimpleTaskAction::kRetreatClear);
  complete_current_action(second);
  EXPECT_EQ(second.current_command().station_id, 3U);
  EXPECT_TRUE(second.decision().station_2_keepout_active);
}

TEST(SimpleTaskExecutor, LoadedTransportRestoreKeepsGeometryAndRechecksHeightWithoutRepeatingPickup)
{
  const auto runtime = runtime_config();
  auto saved = initial_snapshot(runtime);
  saved.current_step = 1U;
  saved.task_epoch = 21U;
  saved.revision = 68U;
  saved.load_state = mission::MissionLoadState::kLoaded;
  bringup::ReviewedCarriedPallet seed;
  seed.snapshot_epoch = saved.task_epoch;
  seed.snapshot_revision = saved.revision;
  seed.insertion_action_token = 10U;
  seed.carried_face.x = 0.325;
  seed.physical_state_confirmed = true;
  seed.evidence_record = "attended source insertion evidence";
  bringup::SimpleTaskExecutor executor(runtime, saved, std::nullopt, seed);
  ASSERT_TRUE(executor.snapshot().carried_pallet_geometry.has_value());
  EXPECT_EQ(executor.current_command().action, bringup::SimpleTaskAction::kPrepareTransportHeight);
  EXPECT_FALSE(executor.report_action_succeeded(bringup::SimpleTaskAction::kNavigate, 13U));
  ASSERT_TRUE(executor.observe_physical_state({true, true, true, true, true}));
  bringup::SimpleTaskExecutor interrupted(runtime, executor.snapshot());
  EXPECT_EQ(interrupted.current_command().action, bringup::SimpleTaskAction::kHold);
  complete_current_action(executor);
  EXPECT_EQ(executor.current_command().action, bringup::SimpleTaskAction::kNavigate);
  EXPECT_EQ(executor.decision().recovery_boundary, mission::RecoveryBoundary::kReversible);
  const auto road_stop = executor.snapshot();
  bringup::SimpleTaskExecutor restarted(runtime, road_stop);
  EXPECT_EQ(restarted.current_command().action, bringup::SimpleTaskAction::kPrepareTransportHeight);
  ASSERT_TRUE(restarted.snapshot().carried_pallet_geometry.has_value());
  EXPECT_DOUBLE_EQ(restarted.snapshot().carried_pallet_geometry->face_x_m, 0.325);
  EXPECT_THROW(bringup::SimpleTaskExecutor(runtime, road_stop, std::nullopt, seed), std::runtime_error);
  complete_current_action(restarted);
  for (int i = 0; i < 7; ++i) {complete_current_action(restarted);}
  EXPECT_EQ(restarted.current_command().station_id, 1U);
  EXPECT_FALSE(restarted.snapshot().carried_pallet_geometry.has_value());
  EXPECT_TRUE(restarted.decision().station_2_keepout_active);
}

TEST(SimpleTaskExecutor, DrivesWholeFixedCycleWithOneGenericSequence)
{
  const auto runtime = runtime_config();
  bringup::SimpleTaskExecutor executor(runtime, initial_snapshot(runtime));
  using Action = bringup::SimpleTaskAction;

  const std::array<std::vector<Action>, 5> expected{{
    {Action::kNavigate, Action::kStationPivot,
      Action::kPrecisionApproach,
      Action::kPrepareForkHeight, Action::kInsertForks,
      Action::kSetForkHeight, Action::kRetreatClear},
    {Action::kPrepareTransportHeight, Action::kNavigate, Action::kStationPivot,
      Action::kPrepareTransportHeight, Action::kDropoffIngress,
      Action::kSetForkHeight, Action::kWithdrawForks, Action::kRetreatClear},
    {Action::kNavigate, Action::kStationPivot,
      Action::kPrecisionApproach,
      Action::kPrepareForkHeight, Action::kInsertForks,
      Action::kSetForkHeight, Action::kRetreatClear},
    {Action::kPrepareTransportHeight, Action::kNavigate, Action::kStationPivot,
      Action::kPrepareTransportHeight, Action::kDropoffIngress,
      Action::kSetForkHeight, Action::kWithdrawForks, Action::kRetreatClear},
    {Action::kNavigate, Action::kFinalReversePivot, Action::kFinalReverse,
      Action::kFinalHeadingPivot}}};
  const std::array<std::uint32_t, 5> stations{{1U, 2U, 1U, 3U, 4U}};

  for (std::size_t step = 0U; step < expected.size(); ++step) {
    for (const auto action : expected[step]) {
      const auto command = executor.current_command();
      EXPECT_EQ(command.station_id, stations[step]);
      EXPECT_EQ(command.action, action);
      // 模拟真实物理边界，不能只用始终空载/可逆的假状态证明整循环通过。
      if (action == Action::kInsertForks || action == Action::kSetForkHeight ||
        action == Action::kPrepareTransportHeight) {
        mission::PhysicalState physical;
        physical.fork_contact = action == Action::kInsertForks;
        physical.fork_inserted = action == Action::kInsertForks;
        physical.lift_moving = action == Action::kSetForkHeight ||
          action == Action::kPrepareTransportHeight;
        ASSERT_TRUE(executor.observe_physical_state(physical));
        bringup::SimpleTaskExecutor restarted(runtime, executor.snapshot());
        EXPECT_EQ(restarted.current_command().action, Action::kHold);
      }
      if (action == Action::kInsertForks) {
        ASSERT_TRUE(executor.record_carried_pallet_geometry(
            {command.action_token, 0.325, -0.018, -0.003}));
      }
      complete_current_action(executor);
    }
    const auto state = executor.decision();
    if (step == 0U || step == 2U) {
      EXPECT_EQ(state.load_state, mission::MissionLoadState::kLoaded);
      EXPECT_TRUE(executor.snapshot().carried_pallet_geometry.has_value());
    } else {
      EXPECT_EQ(state.load_state, mission::MissionLoadState::kEmpty);
      EXPECT_FALSE(executor.snapshot().carried_pallet_geometry.has_value());
    }
  }

  EXPECT_EQ(executor.current_command().action, Action::kFinalPark);
  EXPECT_EQ(executor.decision().state, mission::MissionState::kComplete);
  EXPECT_TRUE(executor.decision().station_2_keepout_active);
  EXPECT_TRUE(executor.decision().station_3_keepout_active);
}

TEST(SimpleTaskExecutor, FinalParkingMayRestartOnlyBeforeReverseTravel)
{
  const auto runtime = runtime_config();
  auto saved = initial_snapshot(runtime);
  saved.current_step = 4U;
  saved.revision = 4U;
  bringup::SimpleTaskExecutor executor(runtime, saved);
  using Action = bringup::SimpleTaskAction;

  complete_current_action(executor);
  auto command = executor.current_command();
  ASSERT_EQ(command.action, Action::kFinalReversePivot);
  EXPECT_TRUE(executor.report_realign_required(command.action, command.action_token));
  EXPECT_EQ(executor.current_command().action, Action::kNavigate);

  complete_current_action(executor);
  complete_current_action(executor);
  command = executor.current_command();
  ASSERT_EQ(command.action, Action::kFinalReverse);
  EXPECT_FALSE(executor.report_realign_required(command.action, command.action_token));
}

TEST(SimpleTaskExecutor, RejectsLateResultAndPersistsPhysicalReviewFacts)
{
  const auto runtime = runtime_config();
  bringup::SimpleTaskExecutor executor(runtime, initial_snapshot(runtime));
  const auto command = executor.current_command();

  EXPECT_FALSE(executor.report_action_succeeded(
      command.action, command.action_token + 1U));
  EXPECT_EQ(executor.current_command().action_token, command.action_token);

  EXPECT_TRUE(executor.observe_physical_state({true, true, true, true, true}));
  EXPECT_EQ(
    executor.snapshot().recovery_boundary,
    mission::RecoveryBoundary::kLiftInProgress);
  EXPECT_EQ(
    executor.snapshot().load_state,
    mission::MissionLoadState::kLoaded);
}

TEST(SimpleTaskExecutor, RestoresCompletedCycleAsFinalPark)
{
  const auto runtime = runtime_config();
  bringup::SimpleTaskExecutor original(runtime, initial_snapshot(runtime));

  while (original.current_command().action != bringup::SimpleTaskAction::kFinalPark) {
    complete_current_action(original);
  }
  const auto completed = original.snapshot();
  ASSERT_EQ(completed.state, mission::MissionState::kComplete);

  bringup::SimpleTaskExecutor restored(runtime, completed);
  EXPECT_EQ(restored.current_command().action, bringup::SimpleTaskAction::kFinalPark);
  EXPECT_EQ(restored.decision().state, mission::MissionState::kComplete);
  EXPECT_TRUE(restored.decision().station_2_keepout_active);
  EXPECT_TRUE(restored.decision().station_3_keepout_active);
  // 完成态不再保留任何可执行的4号运动几何，只剩持续PARK。
  EXPECT_FALSE(restored.current_plan().final_parking.has_value());
  EXPECT_DOUBLE_EQ(
    restored.current_plan().navigation_pose.x_m,
    runtime.mission.station_4.navigation_pose.x_m);
  EXPECT_DOUBLE_EQ(
    restored.current_plan().navigation_pose.y_m,
    runtime.mission.station_4.navigation_pose.y_m);
}

TEST(SimpleTaskExecutor, RestoresManualReviewAsHoldWithoutDerivingMotion)
{
  const auto runtime = runtime_config();
  auto held = initial_snapshot(runtime);
  held.state = mission::MissionState::kManualReviewHold;
  held.recovery_boundary = mission::RecoveryBoundary::kInternalFault;
  held.revision = 3U;

  bringup::SimpleTaskExecutor restored(runtime, held);
  EXPECT_EQ(restored.current_command().action, bringup::SimpleTaskAction::kHold);
  EXPECT_EQ(restored.decision().state, mission::MissionState::kManualReviewHold);
  EXPECT_FALSE(restored.decision().process_should_exit);
}

TEST(SimpleTaskExecutor, RestoredOperationalHoldCanResumeItsSameStep)
{
  const auto runtime = runtime_config();
  auto held = initial_snapshot(runtime);
  held.state = mission::MissionState::kOperationalHold;
  held.revision = 2U;

  bringup::SimpleTaskExecutor restored(runtime, held);
  EXPECT_EQ(restored.current_command().action, bringup::SimpleTaskAction::kHold);
  ASSERT_TRUE(restored.set_operational_hold(false));
  EXPECT_EQ(restored.current_command().action, bringup::SimpleTaskAction::kNavigate);
  EXPECT_EQ(restored.decision().current_step, 0U);
}

TEST(SimpleTaskExecutor, RestartCannotResetPartialInsertionDistance)
{
  const auto runtime = runtime_config();
  for (const auto state : {mission::MissionState::kAwaitingCompletion,
      mission::MissionState::kOperationalHold})
  {
    auto saved = initial_snapshot(runtime);
    saved.action_progress = 5U;
    saved.state = state;
    bringup::SimpleTaskExecutor restored(runtime, saved);
    if (state == mission::MissionState::kOperationalHold) {
      static_cast<void>(restored.set_operational_hold(false));
    }
    EXPECT_EQ(restored.current_command().action, bringup::SimpleTaskAction::kHold);
    EXPECT_EQ(restored.decision().state, mission::MissionState::kManualReviewHold);
    EXPECT_EQ(restored.snapshot().action_progress, 5U);
    EXPECT_FALSE(restored.decision().automatic_replay_allowed);
  }
}

TEST(SimpleTaskExecutor, RestoresCurrentReversibleActionWithoutRepeatingNavigation)
{
  const auto runtime = runtime_config();
  auto saved = initial_snapshot(runtime);
  saved.action_progress = 3U;
  saved.revision = 3U;

  bringup::SimpleTaskExecutor restored(runtime, saved);
  EXPECT_EQ(
    restored.current_command().action,
    bringup::SimpleTaskAction::kPrecisionApproach);
  EXPECT_EQ(restored.decision().current_step, 0U);
  EXPECT_GT(restored.snapshot().task_epoch, saved.task_epoch);
}

TEST(SimpleTaskExecutor, RealignsOnlyBeforeContactWithoutAdvancingMission)
{
  const auto runtime = runtime_config();
  bringup::SimpleTaskExecutor executor(runtime, initial_snapshot(runtime));
  using Action = bringup::SimpleTaskAction;

  complete_current_action(executor);
  auto command = executor.current_command();
  ASSERT_EQ(command.action, Action::kStationPivot);
  const auto initial_epoch = command.task_epoch;
  EXPECT_TRUE(executor.report_realign_required(command.action, command.action_token));
  EXPECT_EQ(executor.current_command().action, Action::kNavigate);
  EXPECT_EQ(executor.current_command().task_epoch, initial_epoch);
  EXPECT_EQ(executor.decision().current_step, 0U);

  complete_current_action(executor);
  complete_current_action(executor);
  command = executor.current_command();
  ASSERT_EQ(command.action, Action::kPrecisionApproach);
  EXPECT_TRUE(executor.report_realign_required(command.action, command.action_token));
  EXPECT_EQ(executor.current_command().action, Action::kPickupOutsideApproach);
  EXPECT_EQ(executor.decision().current_step, 0U);
  complete_current_action(executor);
  command = executor.current_command();
  ASSERT_EQ(command.action, Action::kPrecisionApproach);
  complete_current_action(executor);
  command = executor.current_command();
  ASSERT_EQ(command.action, Action::kPrepareForkHeight);
  EXPECT_FALSE(executor.report_realign_required(command.action, command.action_token));
  complete_current_action(executor);
  command = executor.current_command();
  ASSERT_EQ(command.action, Action::kInsertForks);
  EXPECT_FALSE(executor.report_realign_required(command.action, command.action_token));
  EXPECT_EQ(executor.current_command().action, Action::kInsertForks);
}

TEST(SimpleTaskExecutor, ManualWithdrawalResetRestartsNavigationAndFinishesRemainingCycle)
{
  const auto runtime = runtime_config();
  using Action = bringup::SimpleTaskAction;
  for (const std::size_t step : {0U, 2U}) {
    auto saved = initial_snapshot(runtime);
    saved.current_step = step;
    saved.action_progress = 5U;
    saved.task_epoch = 7U;
    saved.revision = 21U;
    saved.state = mission::MissionState::kManualReviewHold;
    saved.recovery_boundary = mission::RecoveryBoundary::kInsertionInProgress;
    saved.load_state = mission::MissionLoadState::kLoaded;
    bringup::SimpleTaskExecutor held(runtime, saved);
    EXPECT_EQ(held.current_command().action, Action::kHold);
    mission::MissionCycle reviewed(saved.plan);
    ASSERT_TRUE(reviewed.restore(saved));
    ASSERT_TRUE(reviewed.confirm_manual_pickup_reset(true, true, true));
    bringup::SimpleTaskExecutor resumed(runtime, reviewed.snapshot());
    EXPECT_EQ(resumed.current_command().action, Action::kNavigate);
    EXPECT_EQ(resumed.current_command().station_id, 1U);
    EXPECT_EQ(resumed.decision().station_2_keepout_active, step == 2U);
    EXPECT_GT(resumed.current_command().task_epoch, saved.task_epoch);
    // 有界推进剩余动作表，不能跳过本次取货或抹掉已完成放货事实。
    for (unsigned count = 0; count < 40U &&
      resumed.current_command().action != Action::kFinalPark; ++count) {
      complete_current_action(resumed);
    }
    EXPECT_EQ(resumed.current_command().action, Action::kFinalPark);
    EXPECT_TRUE(resumed.decision().station_2_keepout_active);
    EXPECT_TRUE(resumed.decision().station_3_keepout_active);
    bringup::SimpleTaskExecutor completed(runtime, resumed.snapshot());
    EXPECT_EQ(completed.current_command().action, Action::kFinalPark);
  }
}

TEST(SimpleTaskExecutor, RestoredPreLoweringCheckpointRechecksHeightInPlaceAndPreservesProgress)
{
  using Action = bringup::SimpleTaskAction;
  const auto runtime = runtime_config();
  for (const auto step : {1U, 3U}) {
    for (const auto checkpoint : {2U, 3U}) {
      auto saved = initial_snapshot(runtime);
      saved.current_step = step;
      saved.action_progress = checkpoint;
      saved.load_state = mission::MissionLoadState::kLoaded;
      saved.carried_pallet_geometry = mission::CarriedPalletGeometry{6U, 0.314, 0.024, -0.006};
      bringup::SimpleTaskExecutor restored(runtime, saved);
      const auto height = restored.current_command();
      EXPECT_EQ(height.action, Action::kPrepareTransportHeight);
      EXPECT_EQ(restored.snapshot().action_progress, checkpoint);
      EXPECT_FALSE(restored.report_action_succeeded(Action::kDropoffIngress, height.action_token));
      EXPECT_FALSE(restored.report_action_succeeded(height.action, height.action_token - 1U));
      mission::PhysicalState lifting;
      lifting.lift_moving = true;
      ASSERT_TRUE(restored.observe_physical_state(lifting));
      // No durable auxiliary state is invented: the real lift boundary itself
      // prevents blind repetition if power is lost during this absolute check.
      bringup::SimpleTaskExecutor interrupted(runtime, restored.snapshot());
      EXPECT_EQ(interrupted.current_command().action, Action::kHold);
      ASSERT_TRUE(restored.report_action_succeeded(height.action, height.action_token));
      EXPECT_EQ(restored.snapshot().action_progress, checkpoint);
      EXPECT_EQ(restored.decision().current_step, step);
      EXPECT_EQ(restored.decision().recovery_boundary, mission::RecoveryBoundary::kReversible);
      EXPECT_EQ(restored.current_command().action,
        checkpoint == 2U ? Action::kStationPivot : Action::kDropoffIngress);
      EXPECT_GT(restored.current_command().action_token, height.action_token);
      EXPECT_EQ(restored.decision().station_2_keepout_active, step == 3U);
      ASSERT_TRUE(restored.snapshot().carried_pallet_geometry.has_value());
      EXPECT_DOUBLE_EQ(restored.snapshot().carried_pallet_geometry->face_x_m, 0.314);
      // Another restart revalidates height again; it never turns into Nav2,
      // skips lowering, or loses the original ingress checkpoint.
      bringup::SimpleTaskExecutor again(runtime, restored.snapshot());
      EXPECT_EQ(again.current_command().action, Action::kPrepareTransportHeight);
      EXPECT_EQ(again.snapshot().action_progress, checkpoint);
    }
  }
}

TEST(SimpleTaskExecutor, ReviewedLoweredWithdrawalResumesOnlyRemainingTravel)
{
  const auto runtime = runtime_config();
  auto saved = initial_snapshot(runtime);
  saved.current_step = 1U;
  saved.action_progress = 5U;
  saved.task_epoch = 33U;
  saved.revision = 108U;
  saved.state = mission::MissionState::kManualReviewHold;
  saved.recovery_boundary = mission::RecoveryBoundary::kLiftInProgress;
  saved.load_state = mission::MissionLoadState::kLoaded;
  saved.carried_pallet_geometry = mission::CarriedPalletGeometry{6U, 0.325, 0.0, 0.0};
  bringup::ReviewedWithdrawal review;
  review.snapshot_epoch = 33U;
  review.snapshot_revision = 108U;
  review.completed_m = 0.58;
  review.current_face.x = -0.255;
  review.observed_fork_height_m = runtime.vehicle.fork.pickup_and_dropoff_height_m;
  review.pallet_grounded = true;
  review.evidence_record = "stopped three-source field evidence";
  for (int mismatch = 0; mismatch < 4; ++mismatch) {
    auto invalid = review;
    if (mismatch == 0) {++invalid.snapshot_revision;}
    if (mismatch == 1) {invalid.pallet_grounded = false;}
    if (mismatch == 2) {invalid.observed_fork_height_m = 0.2;}
    if (mismatch == 3) {invalid.completed_m = 0.88;}
    EXPECT_THROW(bringup::SimpleTaskExecutor(runtime, saved, std::nullopt, std::nullopt,
      invalid), std::runtime_error);
  }
  bringup::SimpleTaskExecutor resumed(runtime, saved, std::nullopt, std::nullopt, review);
  EXPECT_EQ(resumed.current_command().action, bringup::SimpleTaskAction::kWithdrawForks);
  EXPECT_EQ(resumed.snapshot().action_progress, 5U);
  EXPECT_EQ(resumed.snapshot().recovery_boundary, mission::RecoveryBoundary::kLiftInProgress);
  // Restore and explicit physical review each invalidate the preceding epoch.
  EXPECT_EQ(resumed.snapshot().task_epoch, 35U);
  EXPECT_THROW(bringup::SimpleTaskExecutor(runtime, resumed.snapshot(), std::nullopt,
    std::nullopt, review), std::runtime_error);
  complete_current_action(resumed);
  EXPECT_EQ(resumed.current_command().action, bringup::SimpleTaskAction::kRetreatClear);
}

TEST(SimpleTaskExecutor, ReviewedFullWithdrawalDispatchesRetreatWithoutRepeatingForkTravel)
{
  const auto runtime = runtime_config();
  auto saved = initial_snapshot(runtime);
  saved.current_step = 1U;
  saved.action_progress = 6U;
  saved.task_epoch = 35U;
  saved.revision = 110U;
  saved.recovery_boundary = mission::RecoveryBoundary::kLiftInProgress;
  saved.load_state = mission::MissionLoadState::kLoaded;
  saved.carried_pallet_geometry = mission::CarriedPalletGeometry{6U, 0.325, 0.0, 0.0};
  bringup::ReviewedWithdrawal review;
  review.snapshot_epoch = 35U;
  review.snapshot_revision = 110U;
  review.completed_m = runtime.vehicle.geometry.nominal_insertion_depth_m;
  review.current_face.x = 0.325 - review.completed_m;
  review.observed_fork_height_m = runtime.vehicle.fork.pickup_and_dropoff_height_m;
  review.pallet_grounded = true;
  review.evidence_record = "durable full-withdrawal result and stopped measurements";
  bringup::SimpleTaskExecutor resumed(runtime, saved, std::nullopt, std::nullopt, review);
  EXPECT_EQ(resumed.current_command().action, bringup::SimpleTaskAction::kRetreatClear);
  auto deeper_saved = saved;
  deeper_saved.carried_pallet_geometry->face_x_m = 0.425;
  auto deeper = review;
  deeper.completed_m = 0.98;
  deeper.travel_target_m = 0.98;
  deeper.current_face.x = 0.425 - deeper.completed_m;
  bringup::SimpleTaskExecutor deeper_resumed(
    runtime, deeper_saved, std::nullopt, std::nullopt, deeper);
  EXPECT_EQ(deeper_resumed.current_command().action, bringup::SimpleTaskAction::kRetreatClear);
  auto partial = review;
  partial.completed_m -= 0.1;
  EXPECT_THROW(bringup::SimpleTaskExecutor(runtime, saved, std::nullopt, std::nullopt,
    partial), std::runtime_error);
  complete_current_action(resumed);
  EXPECT_EQ(resumed.current_command().station_id, 1U);
  EXPECT_EQ(resumed.current_command().action, bringup::SimpleTaskAction::kNavigate);
  EXPECT_TRUE(resumed.decision().station_2_keepout_active);
}

TEST(SimpleTaskExecutor, BeforeIngressReusesNav2AtFinalHeadingWithoutRepeatingQuarterTurn)
{
  const auto runtime = runtime_config();
  auto saved = initial_snapshot(runtime);
  saved.current_step = 3U;
  saved.action_progress = 3U;
  saved.load_state = mission::MissionLoadState::kLoaded;
  bringup::SimpleTaskExecutor executor(runtime, saved);
  // Restored pre-lowering checkpoints first revalidate absolute transport height.
  complete_current_action(executor);
  const auto command = executor.current_command();
  ASSERT_EQ(command.action, bringup::SimpleTaskAction::kDropoffIngress);
  ASSERT_TRUE(executor.report_realign_required(command.action, command.action_token));
  EXPECT_EQ(executor.current_command().action, bringup::SimpleTaskAction::kNavigate);
  EXPECT_EQ(executor.snapshot().action_progress, 1U);
  EXPECT_DOUBLE_EQ(executor.current_plan().navigation_pose.yaw_rad,
    runtime.mission.station_3.pre_dock_pose.yaw_rad);
  EXPECT_EQ(executor.snapshot().load_state, mission::MissionLoadState::kLoaded);
  EXPECT_TRUE(executor.decision().station_2_keepout_active);
  ASSERT_TRUE(executor.snapshot().dropoff_alignment_retry);
  bringup::SimpleTaskExecutor resumed(runtime, executor.snapshot());
  EXPECT_EQ(resumed.current_command().action, bringup::SimpleTaskAction::kPrepareTransportHeight);
  complete_current_action(resumed);
  EXPECT_EQ(resumed.current_command().action, bringup::SimpleTaskAction::kNavigate);
  EXPECT_DOUBLE_EQ(resumed.current_plan().navigation_pose.yaw_rad,
    runtime.mission.station_3.pre_dock_pose.yaw_rad);
  ASSERT_TRUE(resumed.set_operational_hold(true));
  bringup::SimpleTaskExecutor held(runtime, resumed.snapshot());
  EXPECT_EQ(held.current_command().action, bringup::SimpleTaskAction::kHold);
  ASSERT_TRUE(held.set_operational_hold(false));
  EXPECT_DOUBLE_EQ(held.current_plan().navigation_pose.yaw_rad,
    runtime.mission.station_3.pre_dock_pose.yaw_rad);
  complete_current_action(executor);
  EXPECT_EQ(executor.current_command().action, bringup::SimpleTaskAction::kStationPivot);
  complete_current_action(executor);
  EXPECT_EQ(executor.current_command().action, bringup::SimpleTaskAction::kPrepareTransportHeight);
  EXPECT_EQ(executor.snapshot().action_progress, 3U);
  complete_current_action(executor);
  EXPECT_EQ(executor.current_command().action, bringup::SimpleTaskAction::kDropoffIngress);
}

TEST(SimpleTaskExecutor, PickupPivotStartsVisionEarlyAndLegacyCheckpointRemainsReadable)
{
  const auto runtime = runtime_config();
  using Action = bringup::SimpleTaskAction;
  for (const std::size_t step : {0U, 2U}) {
    auto saved = initial_snapshot(runtime);
    saved.current_step = step;
    saved.action_progress = 1U;
    bringup::SimpleTaskExecutor executor(runtime, saved);
    ASSERT_EQ(executor.current_command().action, Action::kStationPivot);
    complete_current_action(executor);
    EXPECT_EQ(executor.current_command().action, Action::kPrecisionApproach);
    EXPECT_EQ(executor.snapshot().action_progress, 3U);
    bringup::SimpleTaskExecutor restored(runtime, executor.snapshot());
    EXPECT_EQ(restored.current_command().action, Action::kPrecisionApproach);
    saved.action_progress = 2U;
    bringup::SimpleTaskExecutor legacy(runtime, saved);
    EXPECT_EQ(legacy.current_command().action, Action::kPickupOutsideApproach);
    complete_current_action(legacy);
    EXPECT_EQ(legacy.current_command().action, Action::kPrecisionApproach);
  }
}
