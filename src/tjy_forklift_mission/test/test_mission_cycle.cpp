#include <gtest/gtest.h>

#include <cstdint>
#include <limits>
#include <stdexcept>
#include <vector>

#include "tjy_forklift_mission/mission_cycle.hpp"

namespace mission = tjy_forklift_mission;

namespace
{

std::vector<mission::MissionStep> cycle_plan()
{
  return {
    {4U, mission::MissionOperation::kNavigate},
    {1U, mission::MissionOperation::kPickup},
    {2U, mission::MissionOperation::kDropoff},
    {1U, mission::MissionOperation::kPickup},
    {3U, mission::MissionOperation::kDropoff},
    {4U, mission::MissionOperation::kNavigate},
  };
}

mission::CompletionEvent expected_event(const mission::MissionDecision & decision)
{
  return {decision.station_id, decision.expected_source, decision.task_epoch};
}

TEST(MissionCycle, ReviewedLoadedPickupRevalidatesHeightAndRestartRequiresReviewAgain)
{
  mission::MissionSnapshot saved;
  saved.plan = cycle_plan();
  saved.current_step = 1U;
  saved.action_progress = 7U;
  saved.task_epoch = 16U;
  saved.revision = 62U;
  saved.state = mission::MissionState::kManualReviewHold;
  saved.load_state = mission::MissionLoadState::kLoaded;
  saved.recovery_boundary = mission::RecoveryBoundary::kLiftInProgress;
  mission::MissionCycle cycle(saved.plan);
  ASSERT_TRUE(cycle.restore(saved));
  EXPECT_FALSE(cycle.confirm_loaded_pickup_retreat(false, true));
  EXPECT_FALSE(cycle.confirm_loaded_pickup_retreat(true, false));
  ASSERT_TRUE(cycle.confirm_loaded_pickup_retreat(true, true));
  EXPECT_EQ(cycle.decision().state, mission::MissionState::kAwaitingCompletion);
  EXPECT_EQ(cycle.snapshot().action_progress, 6U);
  EXPECT_EQ(cycle.decision().load_state, mission::MissionLoadState::kLoaded);
  EXPECT_EQ(cycle.decision().recovery_boundary, mission::RecoveryBoundary::kLiftInProgress);
  EXPECT_FALSE(cycle.decision().automatic_replay_allowed);
  EXPECT_GT(cycle.decision().task_epoch, saved.task_epoch);
  EXPECT_FALSE(cycle.confirm_loaded_pickup_retreat(true, true));
  mission::MissionCycle restarted(saved.plan);
  ASSERT_TRUE(restarted.restore(cycle.snapshot()));
  EXPECT_EQ(restarted.decision().state, mission::MissionState::kManualReviewHold);
}

TEST(MissionCycle, ReviewedLiftHoldKeepsFullInsertionAndRechecksHeight)
{
  mission::MissionSnapshot saved;
  saved.plan = cycle_plan();
  saved.current_step = 3U;
  saved.action_progress = 6U;
  saved.task_epoch = 4U;
  saved.revision = 40U;
  saved.state = mission::MissionState::kManualReviewHold;
  saved.load_state = mission::MissionLoadState::kLoaded;
  saved.recovery_boundary = mission::RecoveryBoundary::kLiftInProgress;
  mission::MissionCycle cycle(saved.plan);
  ASSERT_TRUE(cycle.restore(saved));
  EXPECT_FALSE(cycle.confirm_loaded_pickup_retreat(true, false));
  ASSERT_TRUE(cycle.confirm_loaded_pickup_retreat(true, true));
  EXPECT_EQ(cycle.snapshot().current_step, 3U);
  EXPECT_EQ(cycle.snapshot().action_progress, 6U);
  EXPECT_GT(cycle.snapshot().task_epoch, saved.task_epoch);
  EXPECT_EQ(cycle.snapshot().recovery_boundary, mission::RecoveryBoundary::kLiftInProgress);
}

TEST(MissionCycle, LoadedPickupReviewCannotSkipInsertionOrClearContradictions)
{
  for (int invalid_case = 0; invalid_case < 4; ++invalid_case) {
    mission::MissionSnapshot saved;
    saved.plan = cycle_plan();
    saved.current_step = 1U;
    saved.action_progress = 7U;
    saved.task_epoch = 16U;
    saved.revision = 62U;
    saved.state = mission::MissionState::kManualReviewHold;
    saved.load_state = mission::MissionLoadState::kLoaded;
    saved.recovery_boundary = mission::RecoveryBoundary::kLiftInProgress;
    if (invalid_case == 0) {saved.action_progress = 5U;}
    if (invalid_case == 1) {saved.current_step = 2U;}
    if (invalid_case == 2) {saved.recovery_boundary = mission::RecoveryBoundary::kFeedbackContradiction;}
    if (invalid_case == 3) {saved.recovery_boundary = mission::RecoveryBoundary::kInternalFault;}
    mission::MissionCycle cycle(saved.plan);
    ASSERT_TRUE(cycle.restore(saved));
    EXPECT_FALSE(cycle.confirm_loaded_pickup_retreat(true, true));
  }
}

TEST(MissionCycle, RejectsEmptyInvalidOrUnknownPlans)
{
  EXPECT_THROW(mission::MissionCycle({}), std::invalid_argument);
  EXPECT_THROW(
    mission::MissionCycle({{0U, mission::MissionOperation::kNavigate}}),
    std::invalid_argument);
  EXPECT_THROW(
    mission::MissionCycle(
      {{1U, static_cast<mission::MissionOperation>(99)}}),
    std::invalid_argument);
  EXPECT_THROW(
    mission::MissionCycle({{2U, mission::MissionOperation::kDropoff}}),
    std::invalid_argument);
  EXPECT_THROW(
    mission::MissionCycle({
        {1U, mission::MissionOperation::kPickup},
        {1U, mission::MissionOperation::kPickup}}),
    std::invalid_argument);
}

TEST(MissionCycle, ExecutesInjectedStationOrderAndOnlyExpectedSourcesAdvance)
{
  mission::MissionCycle cycle(cycle_plan());
  const std::vector<std::uint32_t> expected_stations{4U, 1U, 2U, 1U, 3U, 4U};
  const std::vector<mission::MissionLoadState> expected_load{
    mission::MissionLoadState::kEmpty,
    mission::MissionLoadState::kEmpty,
    mission::MissionLoadState::kLoaded,
    mission::MissionLoadState::kEmpty,
    mission::MissionLoadState::kLoaded,
    mission::MissionLoadState::kEmpty};

  for (std::size_t index = 0U; index < expected_stations.size(); ++index) {
    const auto before = cycle.decision();
    ASSERT_EQ(before.current_step, index);
    ASSERT_EQ(before.station_id, expected_stations[index]);
    ASSERT_EQ(before.load_state, expected_load[index]);

    auto wrong_station = expected_event(before);
    ++wrong_station.station_id;
    EXPECT_FALSE(cycle.report_completion(wrong_station));
    auto stale_epoch = expected_event(before);
    stale_epoch.task_epoch = before.task_epoch + 1U;
    EXPECT_FALSE(cycle.report_completion(stale_epoch));
    auto wrong_source = expected_event(before);
    wrong_source.source = before.expected_source == mission::CompletionSource::kNavigation ?
      mission::CompletionSource::kPrecisionDocking : mission::CompletionSource::kNavigation;
    EXPECT_FALSE(cycle.report_completion(wrong_source));
    EXPECT_EQ(cycle.decision().current_step, index);

    ASSERT_TRUE(cycle.report_completion(expected_event(before)));
  }

  const auto complete = cycle.decision();
  EXPECT_EQ(complete.state, mission::MissionState::kComplete);
  EXPECT_EQ(complete.current_step, expected_stations.size());
  EXPECT_FALSE(complete.automatic_replay_allowed);
  EXPECT_FALSE(complete.process_should_exit);
}

TEST(MissionCycle, OperationalHoldPreservesStepAndEpochWithoutExiting)
{
  mission::MissionCycle cycle(cycle_plan());
  const auto before = cycle.decision();
  ASSERT_TRUE(cycle.set_operational_hold(true));
  const auto held = cycle.decision();
  EXPECT_EQ(held.state, mission::MissionState::kOperationalHold);
  EXPECT_EQ(held.current_step, before.current_step);
  EXPECT_EQ(held.task_epoch, before.task_epoch);
  EXPECT_TRUE(held.task_preserved);
  EXPECT_FALSE(held.automatic_replay_allowed);
  EXPECT_FALSE(held.process_should_exit);
  EXPECT_FALSE(cycle.report_completion(expected_event(before)));

  ASSERT_TRUE(cycle.set_operational_hold(false));
  EXPECT_EQ(cycle.decision().state, mission::MissionState::kAwaitingCompletion);
  EXPECT_TRUE(cycle.report_completion(expected_event(before)));
}

TEST(MissionCycle, PersistsReversibleActionProgressAndResetsAtStepBoundary)
{
  mission::MissionCycle cycle(cycle_plan());
  ASSERT_TRUE(cycle.report_action_progress(1U));
  ASSERT_TRUE(cycle.report_action_progress(2U));
  EXPECT_EQ(cycle.snapshot().action_progress, 2U);
  EXPECT_FALSE(cycle.report_action_progress(4U));

  mission::MissionCycle restored(cycle_plan());
  ASSERT_TRUE(restored.restore(cycle.snapshot()));
  EXPECT_EQ(restored.snapshot().action_progress, 2U);
  ASSERT_TRUE(restored.rewind_action_progress(1U));
  EXPECT_EQ(restored.snapshot().action_progress, 1U);
  ASSERT_TRUE(restored.rewind_action_progress(0U));
  EXPECT_EQ(restored.snapshot().action_progress, 0U);
  EXPECT_FALSE(restored.rewind_action_progress(0U));
  ASSERT_TRUE(restored.report_completion(expected_event(restored.decision())));
  EXPECT_EQ(restored.snapshot().action_progress, 0U);
}

TEST(MissionCycle, ExplicitPlanCanSequenceAllThreeCompletionSources)
{
  mission::MissionCycle cycle({
      {4U, mission::MissionOperation::kNavigate},
      {1U, mission::MissionOperation::kPrecisionDock},
      {1U, mission::MissionOperation::kPickup}});

  ASSERT_TRUE(cycle.report_completion(expected_event(cycle.decision())));
  ASSERT_EQ(cycle.decision().expected_source, mission::CompletionSource::kPrecisionDocking);
  ASSERT_TRUE(cycle.report_completion(expected_event(cycle.decision())));
  ASSERT_EQ(cycle.decision().expected_source, mission::CompletionSource::kLoadTransfer);

  ASSERT_TRUE(cycle.observe_physical_state({true, true, true, true}));
  EXPECT_FALSE(cycle.decision().automatic_replay_allowed);
  ASSERT_TRUE(cycle.report_completion(expected_event(cycle.decision())));
  EXPECT_EQ(cycle.decision().state, mission::MissionState::kComplete);
  EXPECT_EQ(cycle.decision().recovery_boundary, mission::RecoveryBoundary::kReversible);
}

TEST(MissionCycle, NonTransferPhysicalContactImmediatelyRequiresReview)
{
  mission::MissionCycle cycle({{1U, mission::MissionOperation::kPrecisionDock}});
  EXPECT_FALSE(cycle.observe_physical_state({true, false, false, true}));
  EXPECT_EQ(cycle.decision().state, mission::MissionState::kManualReviewHold);
  EXPECT_FALSE(cycle.report_completion(expected_event(cycle.decision())));
  EXPECT_EQ(cycle.decision().state, mission::MissionState::kManualReviewHold);
  EXPECT_EQ(cycle.decision().current_step, 0U);
}

TEST(MissionCycle, PickupUsesLoadedFootprintAtContactAndDropKeepsItUntilCompletion)
{
  mission::MissionCycle cycle(cycle_plan());
  ASSERT_TRUE(cycle.report_completion(expected_event(cycle.decision())));
  ASSERT_EQ(cycle.decision().operation, mission::MissionOperation::kPickup);
  ASSERT_EQ(cycle.decision().load_state, mission::MissionLoadState::kEmpty);

  ASSERT_TRUE(cycle.observe_physical_state({true, false, false, true}));
  EXPECT_EQ(cycle.decision().load_state, mission::MissionLoadState::kLoaded);
  ASSERT_TRUE(cycle.report_completion(expected_event(cycle.decision())));
  ASSERT_EQ(cycle.decision().operation, mission::MissionOperation::kDropoff);
  EXPECT_EQ(cycle.decision().load_state, mission::MissionLoadState::kLoaded);

  ASSERT_TRUE(cycle.report_completion(expected_event(cycle.decision())));
  EXPECT_EQ(cycle.decision().load_state, mission::MissionLoadState::kEmpty);
}

TEST(MissionCycle, InsertionProgressIsDurablyIrreversibleBeforeContactIsKnown)
{
  mission::MissionCycle cycle(cycle_plan());
  ASSERT_TRUE(cycle.report_completion(expected_event(cycle.decision())));
  ASSERT_EQ(cycle.decision().operation, mission::MissionOperation::kPickup);

  mission::PhysicalState progress;
  progress.insertion_irreversible = true;
  ASSERT_TRUE(cycle.observe_physical_state(progress));
  EXPECT_EQ(
    cycle.decision().recovery_boundary,
    mission::RecoveryBoundary::kInsertionInProgress);
  EXPECT_EQ(cycle.decision().load_state, mission::MissionLoadState::kLoaded);
  EXPECT_FALSE(cycle.decision().automatic_replay_allowed);
}

TEST(MissionCycle, ContradictoryFeedbackRequiresManualReview)
{
  mission::MissionCycle cycle(cycle_plan());
  EXPECT_FALSE(cycle.observe_physical_state({false, true, false, true}));
  const auto held = cycle.decision();
  EXPECT_EQ(held.state, mission::MissionState::kManualReviewHold);
  EXPECT_EQ(held.recovery_boundary, mission::RecoveryBoundary::kFeedbackContradiction);
  EXPECT_FALSE(held.automatic_replay_allowed);
  EXPECT_FALSE(held.process_should_exit);
  EXPECT_FALSE(cycle.set_operational_hold(false));
  EXPECT_FALSE(cycle.report_completion(expected_event(held)));
}

TEST(MissionCycle, ExternalIrreversibleAuthorityLossRequiresManualReview)
{
  mission::MissionCycle cycle(cycle_plan());
  const auto before = cycle.decision();
  ASSERT_TRUE(cycle.require_manual_review(mission::RecoveryBoundary::kInternalFault));
  const auto held = cycle.decision();
  EXPECT_EQ(held.state, mission::MissionState::kManualReviewHold);
  EXPECT_EQ(held.recovery_boundary, mission::RecoveryBoundary::kInternalFault);
  EXPECT_EQ(held.task_epoch, before.task_epoch);
  EXPECT_EQ(held.current_step, before.current_step);
  EXPECT_FALSE(held.automatic_replay_allowed);
  EXPECT_FALSE(cycle.set_operational_hold(false));
}

TEST(MissionCycle, ConfirmedBeforeContactSoftwareHoldResumesExactActionCheckpoint)
{
  mission::MissionCycle cycle({
      {1U, mission::MissionOperation::kPickup},
      {2U, mission::MissionOperation::kDropoff}});
  ASSERT_TRUE(cycle.report_action_progress(1U));
  ASSERT_TRUE(cycle.require_manual_review(mission::RecoveryBoundary::kInternalFault));
  ASSERT_TRUE(cycle.confirm_before_contact_recovery(3U));
  EXPECT_EQ(cycle.decision().state, mission::MissionState::kAwaitingCompletion);
  EXPECT_EQ(cycle.decision().recovery_boundary, mission::RecoveryBoundary::kReversible);
  EXPECT_EQ(cycle.snapshot().action_progress, 3U);

  mission::MissionCycle irreversible({
      {1U, mission::MissionOperation::kPickup},
      {2U, mission::MissionOperation::kDropoff}});
  ASSERT_TRUE(irreversible.observe_physical_state({true, false, false, true}));
  ASSERT_TRUE(irreversible.require_manual_review(mission::RecoveryBoundary::kForkContact));
  EXPECT_FALSE(irreversible.confirm_before_contact_recovery(3U));
}

TEST(MissionCycle, ConfirmedPreContactRestartRewindsOnlyCurrentPickup)
{
  mission::MissionCycle cycle({
      {1U, mission::MissionOperation::kPickup},
      {2U, mission::MissionOperation::kDropoff},
      {1U, mission::MissionOperation::kPickup}});
  ASSERT_TRUE(cycle.report_completion(expected_event(cycle.decision())));
  ASSERT_TRUE(cycle.report_completion(expected_event(cycle.decision())));
  for (std::uint32_t index = 1; index <= 5; ++index) {
    ASSERT_TRUE(cycle.report_action_progress(index));
  }
  const auto saved = cycle.snapshot();
  EXPECT_FALSE(cycle.confirm_before_contact_recovery(5U));
  EXPECT_FALSE(cycle.confirm_before_contact_recovery(6U));
  ASSERT_TRUE(cycle.confirm_before_contact_recovery(0U));
  EXPECT_EQ(cycle.snapshot().action_progress, 0U);
  EXPECT_EQ(cycle.snapshot().current_step, saved.current_step);
  EXPECT_EQ(cycle.snapshot().task_epoch, saved.task_epoch);
  EXPECT_GT(cycle.snapshot().revision, saved.revision);
  EXPECT_TRUE(cycle.decision().station_2_keepout_active);
  EXPECT_FALSE(cycle.decision().station_3_keepout_active);
}

TEST(MissionCycle, ConfirmedPreContactRestartRejectsPhysicalBoundaries)
{
  for (const auto boundary : {mission::RecoveryBoundary::kForkContact,
      mission::RecoveryBoundary::kInsertionInProgress,
      mission::RecoveryBoundary::kLiftInProgress,
      mission::RecoveryBoundary::kFeedbackContradiction})
  {
    mission::MissionCycle cycle({{1U, mission::MissionOperation::kPickup}});
    ASSERT_TRUE(cycle.report_action_progress(1U));
    ASSERT_TRUE(cycle.require_manual_review(boundary));
    EXPECT_FALSE(cycle.confirm_before_contact_recovery(0U));
  }
  mission::MissionCycle held({{1U, mission::MissionOperation::kPickup}});
  ASSERT_TRUE(held.report_action_progress(1U));
  ASSERT_TRUE(held.require_manual_review(mission::RecoveryBoundary::kInternalFault));
  EXPECT_TRUE(held.confirm_before_contact_recovery(0U));
}

TEST(MissionCycle, ReviewedEmptyNavigationRetriesCurrentRouteAndPreservesDropoffs)
{
  mission::MissionSnapshot saved;
  saved.plan = {
    {1U, mission::MissionOperation::kPickup},
    {2U, mission::MissionOperation::kDropoff},
    {1U, mission::MissionOperation::kPickup},
    {3U, mission::MissionOperation::kDropoff},
    {4U, mission::MissionOperation::kNavigate},
  };
  saved.current_step = 4U;
  saved.task_epoch = 44U;
  saved.revision = 142U;
  saved.state = mission::MissionState::kManualReviewHold;
  saved.recovery_boundary = mission::RecoveryBoundary::kInternalFault;
  mission::MissionCycle cycle(saved.plan);
  ASSERT_TRUE(cycle.restore(saved));
  const auto before = cycle.snapshot();

  ASSERT_TRUE(cycle.confirm_before_contact_recovery(0U));
  const auto after = cycle.snapshot();
  EXPECT_EQ(after.current_step, before.current_step);
  EXPECT_EQ(after.action_progress, 0U);
  EXPECT_EQ(after.task_epoch, before.task_epoch);
  EXPECT_EQ(after.revision, before.revision + 1U);
  EXPECT_EQ(after.state, mission::MissionState::kAwaitingCompletion);
  EXPECT_EQ(after.recovery_boundary, mission::RecoveryBoundary::kReversible);
  EXPECT_TRUE(cycle.decision().station_2_keepout_active);
  EXPECT_TRUE(cycle.decision().station_3_keepout_active);
  EXPECT_FALSE(cycle.confirm_before_contact_recovery(0U));
}

TEST(MissionCycle, NavigationReviewCannotSkipParkingActionsOrClearPhysicalBoundaries)
{
  for (const auto boundary : {mission::RecoveryBoundary::kInternalFault,
      mission::RecoveryBoundary::kForkContact, mission::RecoveryBoundary::kForkInserted,
      mission::RecoveryBoundary::kInsertionInProgress,
      mission::RecoveryBoundary::kLiftInProgress,
      mission::RecoveryBoundary::kFeedbackContradiction})
  {
    for (const auto progress : {0U, 1U, 2U, 3U}) {
      for (const auto requested : {0U, 1U, 2U, 3U}) {
        mission::MissionSnapshot saved;
        saved.plan = {{4U, mission::MissionOperation::kNavigate}};
        saved.action_progress = progress;
        saved.task_epoch = 44U;
        saved.revision = 142U;
        saved.state = mission::MissionState::kManualReviewHold;
        saved.recovery_boundary = boundary;
        mission::MissionCycle cycle(saved.plan);
        ASSERT_TRUE(cycle.restore(saved));
        const auto before = cycle.snapshot();
        const bool accepted = boundary == mission::RecoveryBoundary::kInternalFault &&
          progress <= 2U && requested == progress;
        EXPECT_EQ(cycle.confirm_before_contact_recovery(requested), accepted);
        EXPECT_EQ(cycle.snapshot().current_step, before.current_step);
        EXPECT_EQ(cycle.snapshot().action_progress, before.action_progress);
        EXPECT_EQ(cycle.snapshot().revision, before.revision + (accepted ? 1U : 0U));
      }
    }
  }
}

TEST(MissionCycle, ReversibleSnapshotRestoresWithNewEpoch)
{
  mission::MissionCycle original(cycle_plan());
  ASSERT_TRUE(original.report_completion(expected_event(original.decision())));
  const auto saved = original.snapshot();

  mission::MissionCycle restored(cycle_plan());
  ASSERT_TRUE(restored.restore(saved));
  const auto decision = restored.decision();
  EXPECT_EQ(decision.current_step, 1U);
  EXPECT_GT(decision.task_epoch, saved.task_epoch);
  EXPECT_EQ(decision.state, mission::MissionState::kAwaitingCompletion);
  EXPECT_FALSE(restored.report_completion(
    {decision.station_id, decision.expected_source, saved.task_epoch}));
  EXPECT_TRUE(restored.report_completion(expected_event(decision)));
}

TEST(MissionCycle, RestoreAcrossIrreversibleBoundaryRequiresManualReview)
{
  for (const auto physical : {
      mission::PhysicalState{true, false, false, true},
      mission::PhysicalState{true, true, false, true},
      mission::PhysicalState{true, true, true, true},
      mission::PhysicalState{false, false, false, false}})
  {
    mission::MissionCycle original(cycle_plan());
    static_cast<void>(original.observe_physical_state(physical));
    const auto saved = original.snapshot();
    mission::MissionCycle restored(cycle_plan());
    EXPECT_TRUE(restored.restore(saved));
    const auto decision = restored.decision();
    EXPECT_EQ(decision.state, mission::MissionState::kManualReviewHold);
    EXPECT_FALSE(decision.automatic_replay_allowed);
    EXPECT_FALSE(decision.process_should_exit);
  }
}

TEST(MissionCycle, RejectsMismatchedOrMalformedSnapshotsFailClosed)
{
  mission::MissionCycle source(cycle_plan());
  auto wrong_plan = source.snapshot();
  wrong_plan.plan[1].station_id = 99U;
  mission::MissionCycle target(cycle_plan());
  EXPECT_FALSE(target.restore(wrong_plan));
  EXPECT_EQ(target.decision().state, mission::MissionState::kManualReviewHold);

  auto malformed = source.snapshot();
  malformed.current_step = malformed.plan.size() + 1U;
  mission::MissionCycle other(cycle_plan());
  EXPECT_FALSE(other.restore(malformed));
  EXPECT_EQ(other.decision().state, mission::MissionState::kManualReviewHold);
}

TEST(MissionCycle, RestoreIsSingleUseAndCannotOverwriteActiveTask)
{
  mission::MissionCycle source(cycle_plan());
  const auto saved = source.snapshot();
  mission::MissionCycle target(cycle_plan());
  ASSERT_TRUE(target.report_completion(expected_event(target.decision())));
  EXPECT_FALSE(target.restore(saved));
  EXPECT_EQ(target.decision().state, mission::MissionState::kManualReviewHold);
}

TEST(MissionCycle, DropoffKeepoutsPersistUntilAttendedNewEmptyFieldMission)
{
  mission::MissionCycle cycle({
      {1U, mission::MissionOperation::kPickup},
      {2U, mission::MissionOperation::kDropoff},
      {1U, mission::MissionOperation::kPickup},
      {3U, mission::MissionOperation::kDropoff},
      {4U, mission::MissionOperation::kNavigate}});

  EXPECT_FALSE(cycle.decision().station_2_keepout_active);
  EXPECT_FALSE(cycle.decision().station_3_keepout_active);
  ASSERT_TRUE(cycle.report_completion(expected_event(cycle.decision())));
  ASSERT_TRUE(cycle.report_completion(expected_event(cycle.decision())));
  EXPECT_TRUE(cycle.decision().station_2_keepout_active);
  EXPECT_FALSE(cycle.decision().station_3_keepout_active);
  mission::MissionCycle restored({
      {1U, mission::MissionOperation::kPickup},
      {2U, mission::MissionOperation::kDropoff},
      {1U, mission::MissionOperation::kPickup},
      {3U, mission::MissionOperation::kDropoff},
      {4U, mission::MissionOperation::kNavigate}});
  ASSERT_TRUE(restored.restore(cycle.snapshot()));
  EXPECT_TRUE(restored.decision().station_2_keepout_active);
  EXPECT_FALSE(restored.decision().station_3_keepout_active);
  ASSERT_TRUE(cycle.report_completion(expected_event(cycle.decision())));
  ASSERT_TRUE(cycle.report_completion(expected_event(cycle.decision())));
  EXPECT_TRUE(cycle.decision().station_2_keepout_active);
  EXPECT_TRUE(cycle.decision().station_3_keepout_active);
  mission::MissionCycle restored_after_both({
      {1U, mission::MissionOperation::kPickup},
      {2U, mission::MissionOperation::kDropoff},
      {1U, mission::MissionOperation::kPickup},
      {3U, mission::MissionOperation::kDropoff},
      {4U, mission::MissionOperation::kNavigate}});
  ASSERT_TRUE(restored_after_both.restore(cycle.snapshot()));
  EXPECT_TRUE(restored_after_both.decision().station_2_keepout_active);
  EXPECT_TRUE(restored_after_both.decision().station_3_keepout_active);
  ASSERT_TRUE(cycle.report_completion(expected_event(cycle.decision())));
  const auto completed_epoch = cycle.decision().task_epoch;
  ASSERT_EQ(cycle.decision().state, mission::MissionState::kComplete);

  ASSERT_TRUE(cycle.start_new_empty_field_mission());
  EXPECT_EQ(cycle.decision().current_step, 0U);
  EXPECT_GT(cycle.decision().task_epoch, completed_epoch);
  EXPECT_FALSE(cycle.decision().station_2_keepout_active);
  EXPECT_FALSE(cycle.decision().station_3_keepout_active);
}

TEST(MissionCycle, NewEmptyFieldMissionRejectsUnsafeOrIncompleteState)
{
  mission::MissionCycle incomplete(cycle_plan());
  EXPECT_FALSE(incomplete.start_new_empty_field_mission());

  mission::MissionCycle loaded(cycle_plan());
  ASSERT_TRUE(loaded.report_completion(expected_event(loaded.decision())));
  ASSERT_TRUE(loaded.report_completion(expected_event(loaded.decision())));
  ASSERT_EQ(loaded.decision().load_state, mission::MissionLoadState::kLoaded);
  EXPECT_FALSE(loaded.start_new_empty_field_mission());

  mission::MissionCycle irreversible(cycle_plan());
  ASSERT_TRUE(irreversible.require_manual_review(
      mission::RecoveryBoundary::kForkInserted));
  EXPECT_FALSE(irreversible.start_new_empty_field_mission());
}

}  // namespace

TEST(MissionCycle, ManualWithdrawalResetPreservesCurrentPickupAndKeepouts)
{
  for (const auto boundary : {mission::RecoveryBoundary::kInsertionInProgress,
      mission::RecoveryBoundary::kForkContact, mission::RecoveryBoundary::kForkInserted,
      mission::RecoveryBoundary::kLiftInProgress}) {
    for (const std::size_t pickup_index : {1U, 3U}) {
      mission::MissionCycle original(cycle_plan());
      for (std::size_t i = 0; i < pickup_index; ++i) {
        ASSERT_TRUE(original.report_completion(expected_event(original.decision())));
      }
      ASSERT_TRUE(original.report_action_progress(1U));
      ASSERT_TRUE(original.observe_physical_state({false, false, false, true, true}));
      ASSERT_TRUE(original.require_manual_review(boundary));
      const auto saved = original.snapshot();
      mission::MissionCycle restored(cycle_plan());
      ASSERT_TRUE(restored.restore(saved));
      const auto old_event = expected_event(restored.decision());
      ASSERT_TRUE(restored.confirm_manual_pickup_reset(true, true, true));
      const auto after = restored.snapshot();
      EXPECT_EQ(after.plan, saved.plan);
      EXPECT_EQ(after.current_step, pickup_index);
      EXPECT_EQ(after.action_progress, 0U);
      EXPECT_EQ(after.load_state, mission::MissionLoadState::kEmpty);
      EXPECT_EQ(after.recovery_boundary, mission::RecoveryBoundary::kReversible);
      EXPECT_EQ(after.state, mission::MissionState::kAwaitingCompletion);
      EXPECT_GT(after.task_epoch, old_event.task_epoch);
      EXPECT_GT(after.revision, saved.revision);
      EXPECT_EQ(restored.decision().station_2_keepout_active, pickup_index == 3U);
      EXPECT_FALSE(restored.decision().station_3_keepout_active);
      EXPECT_FALSE(restored.report_completion(old_event));
      EXPECT_FALSE(restored.confirm_manual_pickup_reset(true, true, true));
      EXPECT_EQ(restored.snapshot().revision, after.revision);
    }
  }
}

TEST(MissionCycle, ReviewedLoadedIngressResumesOnlyTheSamePreLoweringCheckpoint)
{
  for (const auto requested : {0U, 2U, 3U, 4U}) {
    mission::MissionSnapshot saved;
    saved.plan = cycle_plan();
    saved.current_step = 2U;
    saved.action_progress = 3U;
    saved.task_epoch = 25U;
    saved.revision = 88U;
    saved.state = mission::MissionState::kManualReviewHold;
    saved.recovery_boundary = mission::RecoveryBoundary::kInternalFault;
    saved.load_state = mission::MissionLoadState::kLoaded;
    mission::MissionCycle cycle(saved.plan);
    ASSERT_TRUE(cycle.restore(saved));
    EXPECT_EQ(cycle.confirm_before_contact_recovery(requested), requested == 3U);
    EXPECT_EQ(cycle.snapshot().action_progress, 3U);
    EXPECT_EQ(cycle.decision().load_state, mission::MissionLoadState::kLoaded);
  }
}

TEST(MissionCycle, TransportLiftReviewRequiresSupportedDropoffBeforeLowering)
{
  for (const auto step : {1U, 2U, 3U, 4U}) {
    for (const auto progress : {0U, 2U, 3U, 4U, 5U}) {
      for (const bool reviewed : {false, true}) {
        mission::MissionSnapshot saved;
        saved.plan = cycle_plan();
        saved.current_step = step;
        saved.action_progress = progress;
        saved.task_epoch = 29U;
        saved.revision = 95U;
        saved.state = mission::MissionState::kManualReviewHold;
        saved.recovery_boundary = mission::RecoveryBoundary::kLiftInProgress;
        saved.load_state = mission::MissionLoadState::kLoaded;
        mission::MissionCycle cycle(saved.plan);
        ASSERT_TRUE(cycle.restore(saved));
        const auto before = cycle.snapshot();
        const bool accepted = reviewed && (step == 2U || step == 4U) && progress == 3U;
        EXPECT_EQ(cycle.confirm_before_contact_recovery(3U, reviewed), accepted);
        const auto after = cycle.snapshot();
        EXPECT_EQ(after.plan, before.plan);
        EXPECT_EQ(after.current_step, before.current_step);
        EXPECT_EQ(after.action_progress, before.action_progress);
        EXPECT_EQ(after.load_state, mission::MissionLoadState::kLoaded);
        EXPECT_EQ(after.revision, before.revision + (accepted ? 1U : 0U));
        EXPECT_EQ(after.recovery_boundary, accepted ?
          mission::RecoveryBoundary::kReversible : mission::RecoveryBoundary::kLiftInProgress);
      }
    }
  }
}

TEST(MissionCycle, SupportedLoadReviewCannotClearContactOrContradictoryFeedback)
{
  for (const auto boundary : {mission::RecoveryBoundary::kForkContact,
      mission::RecoveryBoundary::kForkInserted,
      mission::RecoveryBoundary::kInsertionInProgress,
      mission::RecoveryBoundary::kFeedbackContradiction})
  {
    mission::MissionSnapshot saved;
    saved.plan = cycle_plan();
    saved.current_step = 2U;
    saved.action_progress = 3U;
    saved.task_epoch = 29U;
    saved.revision = 95U;
    saved.state = mission::MissionState::kManualReviewHold;
    saved.recovery_boundary = boundary;
    saved.load_state = mission::MissionLoadState::kLoaded;
    mission::MissionCycle cycle(saved.plan);
    ASSERT_TRUE(cycle.restore(saved));
    const auto before = cycle.snapshot();
    EXPECT_FALSE(cycle.confirm_before_contact_recovery(3U, true));
    EXPECT_EQ(cycle.snapshot().revision, before.revision);
  }
}

TEST(MissionCycle, ReviewedTransportHeightResumeKeepsEarlyDropoffCheckpoint)
{
  for (const auto step : {2U, 4U}) {
    for (const auto progress : {1U, 2U}) {
      mission::MissionSnapshot saved;
      saved.plan = cycle_plan();
      saved.current_step = step;
      saved.action_progress = progress;
      saved.task_epoch = 8U;
      saved.revision = 49U;
      saved.state = mission::MissionState::kManualReviewHold;
      saved.recovery_boundary = mission::RecoveryBoundary::kLiftInProgress;
      saved.load_state = mission::MissionLoadState::kLoaded;
      mission::MissionCycle cycle(saved.plan);
      ASSERT_TRUE(cycle.restore(saved));
      EXPECT_FALSE(cycle.confirm_before_contact_recovery(progress, false));
      EXPECT_FALSE(cycle.confirm_before_contact_recovery(3U, true));
      ASSERT_TRUE(cycle.confirm_before_contact_recovery(progress, true));
      EXPECT_EQ(cycle.snapshot().current_step, step);
      EXPECT_EQ(cycle.snapshot().action_progress, progress);
      EXPECT_EQ(cycle.snapshot().load_state, mission::MissionLoadState::kLoaded);
      EXPECT_EQ(cycle.snapshot().recovery_boundary, mission::RecoveryBoundary::kReversible);
      EXPECT_EQ(cycle.decision().station_2_keepout_active, step == 4U);
    }
  }
}

TEST(MissionCycle, ManualReturnOfCompletedPickupPreservesEarlierDropoffs)
{
  for (const auto step : {2U, 4U}) {
    for (const auto progress : {0U, 1U, 2U}) {
      mission::MissionSnapshot saved;
      saved.plan = cycle_plan();
      saved.current_step = step;
      saved.action_progress = progress;
      saved.task_epoch = 21U;
      saved.revision = 68U;
      saved.load_state = mission::MissionLoadState::kLoaded;
      mission::MissionCycle cycle(saved.plan);
      ASSERT_TRUE(cycle.restore(saved));
      EXPECT_FALSE(cycle.confirm_manual_pickup_reset(false, true, true));
      EXPECT_FALSE(cycle.confirm_manual_pickup_reset(true, false, true));
      EXPECT_FALSE(cycle.confirm_manual_pickup_reset(true, true, false));
      EXPECT_EQ(cycle.confirm_manual_pickup_reset(true, true, true), progress <= 1U);
      if (progress <= 1U) {
        EXPECT_EQ(cycle.snapshot().current_step, step - 1U);
        EXPECT_EQ(cycle.snapshot().action_progress, 0U);
        EXPECT_EQ(cycle.snapshot().load_state, mission::MissionLoadState::kEmpty);
        EXPECT_EQ(cycle.snapshot().recovery_boundary, mission::RecoveryBoundary::kReversible);
        EXPECT_EQ(cycle.decision().station_2_keepout_active, step == 4U);
        EXPECT_FALSE(cycle.decision().station_3_keepout_active);
        EXPECT_FALSE(cycle.confirm_manual_pickup_reset(true, true, true));
      }
    }
  }
}

TEST(MissionCycle, ManualWithdrawalResetRejectsMissingConfirmationAndUnsupportedBoundary)
{
  for (const auto boundary : {mission::RecoveryBoundary::kInsertionInProgress,
      mission::RecoveryBoundary::kForkContact, mission::RecoveryBoundary::kForkInserted,
      mission::RecoveryBoundary::kLiftInProgress, mission::RecoveryBoundary::kFeedbackContradiction,
      mission::RecoveryBoundary::kInternalFault}) {
    mission::MissionCycle cycle(cycle_plan());
    auto saved = cycle.snapshot();
    saved.current_step = 1U;
    saved.action_progress = 5U;
    saved.state = mission::MissionState::kManualReviewHold;
    saved.recovery_boundary = boundary;
    saved.load_state = mission::MissionLoadState::kLoaded;
    ASSERT_TRUE(cycle.restore(saved));
    const auto before = cycle.snapshot();
    EXPECT_FALSE(cycle.confirm_manual_pickup_reset(false, true, true));
    EXPECT_FALSE(cycle.confirm_manual_pickup_reset(true, false, true));
    EXPECT_FALSE(cycle.confirm_manual_pickup_reset(true, true, false));
    EXPECT_EQ(cycle.snapshot().revision, before.revision);
    EXPECT_EQ(cycle.confirm_manual_pickup_reset(true, true, true),
      boundary == mission::RecoveryBoundary::kInsertionInProgress ||
      boundary == mission::RecoveryBoundary::kForkContact ||
      boundary == mission::RecoveryBoundary::kForkInserted ||
      boundary == mission::RecoveryBoundary::kLiftInProgress);
  }
  // 放货中途、尚未插入、计数器耗尽均不能使用此人工退叉入口。
  for (const int scenario : {0, 1, 2, 3}) {
    mission::MissionCycle cycle(cycle_plan());
    auto saved = cycle.snapshot();
    saved.current_step = scenario == 0 ? 2U : 1U;
    saved.action_progress = scenario == 1 ? 0U : 5U;
    saved.state = mission::MissionState::kManualReviewHold;
    saved.recovery_boundary = mission::RecoveryBoundary::kInsertionInProgress;
    saved.load_state = mission::MissionLoadState::kLoaded;
    if (scenario == 2) {saved.task_epoch = std::numeric_limits<std::uint64_t>::max() - 1U;}
    if (scenario == 3) {saved.revision = std::numeric_limits<std::uint64_t>::max();}
    ASSERT_TRUE(cycle.restore(saved));
    const auto before = cycle.snapshot();
    EXPECT_FALSE(cycle.confirm_manual_pickup_reset(true, true, true));
    EXPECT_EQ(cycle.snapshot().current_step, before.current_step);
    EXPECT_EQ(cycle.snapshot().revision, before.revision);
    EXPECT_EQ(cycle.snapshot().load_state, before.load_state);
  }
}

TEST(MissionCycle, TransportHeightConfirmationIsLimitedToLoadedPreLoweringActions)
{
  for (const auto step : {2U, 4U}) {
    for (std::uint32_t progress = 0U; progress <= 6U; ++progress) {
      mission::MissionSnapshot saved;
      saved.plan = cycle_plan();
      saved.current_step = step;
      saved.action_progress = progress;
      saved.task_epoch = 27U;
      saved.state = mission::MissionState::kAwaitingCompletion;
      saved.load_state = mission::MissionLoadState::kLoaded;
      mission::MissionCycle cycle(saved.plan);
      ASSERT_TRUE(cycle.restore(saved));
      mission::PhysicalState lifting;
      lifting.lift_moving = true;
      ASSERT_TRUE(cycle.observe_physical_state(lifting));
      EXPECT_EQ(cycle.confirm_transport_height_ready(), progress <= 3U);
      EXPECT_EQ(cycle.snapshot().action_progress, progress);
      EXPECT_EQ(cycle.snapshot().current_step, step);
      EXPECT_EQ(cycle.snapshot().load_state, mission::MissionLoadState::kLoaded);
      if (progress <= 3U) {
        EXPECT_EQ(cycle.snapshot().recovery_boundary, mission::RecoveryBoundary::kReversible);
      } else {
        EXPECT_EQ(cycle.snapshot().recovery_boundary, mission::RecoveryBoundary::kLiftInProgress);
      }
    }
  }
}

TEST(MissionCycle, GroundedWithdrawalReviewPreservesIrreversibleCheckpoint)
{
  for (const auto step : {1U, 2U, 3U, 4U}) {
    for (const auto progress : {4U, 5U, 6U}) {
      for (const bool grounded : {false, true}) {
        mission::MissionSnapshot saved;
        saved.plan = cycle_plan();
        saved.current_step = step;
        saved.action_progress = progress;
        saved.task_epoch = 33U;
        saved.revision = 108U;
        saved.state = mission::MissionState::kManualReviewHold;
        saved.recovery_boundary = mission::RecoveryBoundary::kLiftInProgress;
        saved.load_state = mission::MissionLoadState::kLoaded;
        mission::MissionCycle cycle(saved.plan);
        ASSERT_TRUE(cycle.restore(saved));
        const bool accepted = grounded && (step == 2U || step == 4U) && (progress == 5U || progress == 6U);
        EXPECT_EQ(cycle.confirm_lowered_withdrawal_resume(grounded), accepted);
        EXPECT_EQ(cycle.snapshot().action_progress, progress);
        EXPECT_EQ(cycle.snapshot().recovery_boundary, mission::RecoveryBoundary::kLiftInProgress);
        EXPECT_EQ(cycle.snapshot().revision, 108U + (accepted ? 1U : 0U));
      }
    }
  }
}
