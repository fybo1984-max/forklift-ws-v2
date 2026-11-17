#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <limits>
#include <string>

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_docking/docking_task_profile.hpp"
#include "tjy_forklift_docking/precision_dock_server_core.hpp"
#include "tjy_forklift_sensors/sensor_config.hpp"

namespace
{

using Core = tjy_forklift_docking::PrecisionDockActionServerCore;
using State = tjy_forklift_docking::PrecisionDockServerState;
using TimePoint = Core::TimePoint;
using Goal = tjy_forklift_interfaces::action::PrecisionDock::Goal;
using Geometry = tjy_forklift_interfaces::msg::BoundPrecisionGeometry;
using Physical = tjy_forklift_interfaces::msg::DockingTransferStatus;

TimePoint at_ms(std::int64_t value)
{
  return TimePoint{} + std::chrono::milliseconds(value);
}

struct Configs
{
  tjy_forklift_config::RuntimeConfiguration runtime;
  tjy_forklift_sensors::SensorConfiguration sensors;
};

Configs load_configs(bool enable)
{
  Configs output{
    tjy_forklift_config::load_runtime_configuration(
      TJY_VEHICLE_CONFIG_PATH, TJY_MISSION_CONFIG_PATH),
    tjy_forklift_sensors::parse_sensor_configuration_file(TJY_SENSOR_CONFIG_PATH)};
  output.runtime.mission.docking_runtime.enabled = enable;
  output.sensors.d435i.precision_docking_enabled = enable;
  return output;
}

Goal make_goal(
  const Configs & configs, std::uint32_t station, std::uint8_t maneuver,
  std::uint64_t epoch = 11U, std::uint64_t token = 7U)
{
  using tjy_forklift_docking::DockingAction;
  using tjy_forklift_docking::DockingDecision;
  using tjy_forklift_docking::DockingPhase;
  using tjy_forklift_docking::TransferMode;
  const auto mode = station == 1U ? TransferMode::kPickup : TransferMode::kDropoff;
  const auto profile = tjy_forklift_docking::make_docking_task_profile(
    configs.runtime.vehicle, configs.runtime.mission, mode, station);
  DockingAction action = DockingAction::kPrecisionApproach;
  DockingPhase phase = DockingPhase::kPrecisionApproach;
  if (maneuver == Goal::MANEUVER_INSERT) {
    action = DockingAction::kInsertForks;
    phase = DockingPhase::kInsertOrWithdraw;
  } else if (maneuver == Goal::MANEUVER_WITHDRAW) {
    action = DockingAction::kWithdrawForks;
    phase = DockingPhase::kInsertOrWithdraw;
  }
  return tjy_forklift_docking::make_precision_goal(
    profile, {phase, action, epoch, 1U, token, true, false},
    configs.runtime.vehicle, configs.runtime.mission);
}

Geometry geometry_for(
  const Goal & goal, std::uint64_t binding_revision,
  double lateral = 0.01, double heading = 0.005,
  double longitudinal = 0.02)
{
  Geometry output;
  output.header.frame_id = "base_footprint";
  output.header.stamp.sec = static_cast<std::int32_t>(binding_revision);
  output.mission_epoch = goal.mission_epoch;
  output.action_token = goal.action_token;
  output.binding_revision = binding_revision;
  output.source_observation_revision = binding_revision + 100U;
  output.longitudinal_error_m = longitudinal;
  output.lateral_error_m = lateral;
  output.heading_error_rad = heading;
  output.valid = true;
  output.status_detail = "fresh";
  return output;
}

Physical physical_for(
  const Goal & goal, std::uint64_t revision, bool contact, bool inserted,
  bool moving = false, bool height_reached = false)
{
  Physical output;
  output.header.stamp.sec = static_cast<std::int32_t>(revision);
  output.mission_epoch = goal.mission_epoch;
  output.action_token = goal.action_token;
  output.feedback_revision = revision;
  output.fork_contact_known = true;
  output.fork_contact = contact;
  output.fork_inserted_known = true;
  output.fork_inserted = inserted;
  output.lift_moving_known = true;
  output.lift_moving = moving;
  output.target_height_reached_known = true;
  output.target_height_reached = height_reached;
  output.feedback_consistent = true;
  return output;
}

TEST(PrecisionDockServerCore, InstalledConfigurationKeepsBoundaryDisabled)
{
  const auto configs = load_configs(false);
  Core core(configs.runtime.vehicle, configs.runtime.mission, configs.sensors);
  EXPECT_EQ(State::kDisabled, core.snapshot().state);
  EXPECT_FALSE(core.set_lifecycle_active(true, at_ms(1)));
  EXPECT_FALSE(core.accept_goal(
    make_goal(configs, 1U, Goal::MANEUVER_APPROACH), at_ms(2)));
}

TEST(PrecisionDockServerCore, ApproachCombinesGeometryWithOwnerFactsOnly)
{
  const auto configs = load_configs(true);
  Core core(configs.runtime.vehicle, configs.runtime.mission, configs.sensors);
  const auto goal = make_goal(configs, 1U, Goal::MANEUVER_APPROACH);
  ASSERT_TRUE(core.set_lifecycle_active(true, at_ms(1)));
  ASSERT_TRUE(core.accept_goal(goal, at_ms(2)));

  ASSERT_TRUE(core.observe_owner_physical(
    physical_for(goal, 1U, false, false), at_ms(3)));
  EXPECT_FALSE(core.snapshot().feedback.has_value());
  ASSERT_TRUE(core.observe_bound_geometry(geometry_for(goal, 1U), at_ms(4)));

  const auto snapshot = core.snapshot();
  ASSERT_TRUE(snapshot.feedback.has_value());
  EXPECT_EQ(goal.mission_epoch, snapshot.feedback->mission_epoch);
  EXPECT_EQ(goal.action_token, snapshot.feedback->action_token);
  EXPECT_EQ(1U, snapshot.feedback->observation.observation_revision);
  EXPECT_DOUBLE_EQ(0.01, snapshot.feedback->observation.lateral_or_center_error_m);
  EXPECT_FALSE(snapshot.feedback->observation.fork_contact);
  EXPECT_FALSE(snapshot.feedback->observation.fork_inserted);
  EXPECT_TRUE(snapshot.feedback->observation.feedback_consistent);
  EXPECT_FALSE(snapshot.result.has_value());
}

TEST(PrecisionDockServerCore, ApproachRequiresConfiguredStableGeometryCount)
{
  const auto configs = load_configs(true);
  Core core(configs.runtime.vehicle, configs.runtime.mission, configs.sensors);
  const auto goal = make_goal(configs, 1U, Goal::MANEUVER_APPROACH);
  ASSERT_TRUE(core.set_lifecycle_active(true, at_ms(1)));
  ASSERT_TRUE(core.accept_goal(goal, at_ms(2)));
  ASSERT_TRUE(core.observe_owner_physical(
    physical_for(goal, 1U, false, false), at_ms(3)));

  for (std::uint64_t revision = 1U; revision < 5U; ++revision) {
    ASSERT_TRUE(core.observe_bound_geometry(
      geometry_for(goal, revision), at_ms(3 + static_cast<std::int64_t>(revision))));
    EXPECT_FALSE(core.snapshot().result.has_value());
  }
  ASSERT_TRUE(core.observe_bound_geometry(geometry_for(goal, 5U), at_ms(9)));
  const auto completed = core.snapshot();
  EXPECT_EQ(State::kSucceeded, completed.state);
  ASSERT_TRUE(completed.result.has_value());
  EXPECT_TRUE(completed.result->success);
  EXPECT_EQ(goal.mission_epoch, completed.result->mission_epoch);
  EXPECT_EQ(goal.action_token, completed.result->action_token);
}

TEST(PrecisionDockServerCore, LongitudinalErrorCannotCompleteApproach)
{
  const auto configs = load_configs(true);
  Core core(configs.runtime.vehicle, configs.runtime.mission, configs.sensors);
  const auto goal = make_goal(configs, 1U, Goal::MANEUVER_APPROACH);
  ASSERT_TRUE(core.set_lifecycle_active(true, at_ms(1)));
  ASSERT_TRUE(core.accept_goal(goal, at_ms(2)));
  ASSERT_TRUE(core.observe_owner_physical(
    physical_for(goal, 1U, false, false), at_ms(3)));

  for (std::uint64_t revision = 1U; revision <= 8U; ++revision) {
    ASSERT_TRUE(core.observe_bound_geometry(
      geometry_for(goal, revision, 0.01, 0.005, 0.021),
      at_ms(3 + static_cast<std::int64_t>(revision))));
  }
  EXPECT_EQ(State::kExecuting, core.snapshot().state);
  EXPECT_FALSE(core.snapshot().result.has_value());
}

TEST(PrecisionDockServerCore, PickupApproachKeepsUnknownFactsWithoutDeadlocking)
{
  const auto configs = load_configs(true);
  Core core(configs.runtime.vehicle, configs.runtime.mission, configs.sensors);
  const auto goal = make_goal(configs, 1U, Goal::MANEUVER_APPROACH);
  ASSERT_TRUE(core.set_lifecycle_active(true, at_ms(1)));
  ASSERT_TRUE(core.accept_goal(goal, at_ms(2)));

  auto unknown = physical_for(goal, 1U, false, false);
  unknown.fork_contact_known = false;
  unknown.fork_inserted_known = false;
  ASSERT_TRUE(core.observe_owner_physical(unknown, at_ms(3)));
  ASSERT_TRUE(core.observe_bound_geometry(geometry_for(goal, 1U), at_ms(4)));
  const auto active = core.snapshot();
  EXPECT_EQ(State::kExecuting, active.state);
  ASSERT_TRUE(active.feedback.has_value());
  EXPECT_FALSE(active.feedback->transfer_status.fork_contact_known);
  EXPECT_FALSE(active.feedback->transfer_status.fork_inserted_known);
  EXPECT_FALSE(active.result.has_value());
}

TEST(PrecisionDockServerCore, VisualGeometryCannotAuthorizePickupContact)
{
  const auto configs = load_configs(true);
  Core core(configs.runtime.vehicle, configs.runtime.mission, configs.sensors);
  const auto goal = make_goal(configs, 1U, Goal::MANEUVER_APPROACH);
  ASSERT_TRUE(core.set_lifecycle_active(true, at_ms(1)));
  ASSERT_TRUE(core.accept_goal(goal, at_ms(2)));
  ASSERT_TRUE(core.observe_bound_geometry(geometry_for(goal, 1U), at_ms(3)));

  EXPECT_FALSE(core.observe_owner_physical(
    physical_for(goal, 1U, true, true), at_ms(4)));
  EXPECT_EQ(State::kManualReviewHold, core.snapshot().state);
  EXPECT_FALSE(core.snapshot().result.has_value());
}

TEST(PrecisionDockServerCore, DropoffApproachRequiresOwnerContactAndInsertion)
{
  const auto configs = load_configs(true);
  Core core(configs.runtime.vehicle, configs.runtime.mission, configs.sensors);
  const auto goal = make_goal(configs, 2U, Goal::MANEUVER_APPROACH);
  ASSERT_TRUE(core.set_lifecycle_active(true, at_ms(1)));
  ASSERT_TRUE(core.accept_goal(goal, at_ms(2)));
  ASSERT_TRUE(core.observe_bound_geometry(geometry_for(goal, 1U), at_ms(3)));
  EXPECT_FALSE(core.observe_owner_physical(
    physical_for(goal, 1U, false, false), at_ms(4)));
  EXPECT_EQ(State::kManualReviewHold, core.snapshot().state);
}

TEST(PrecisionDockServerCore, InsertCompletesOnlyFromFusedPhysicalFeedback)
{
  const auto configs = load_configs(true);
  Core core(configs.runtime.vehicle, configs.runtime.mission, configs.sensors);
  const auto insert = make_goal(configs, 1U, Goal::MANEUVER_INSERT, 12U, 8U);
  ASSERT_TRUE(core.set_lifecycle_active(true, at_ms(1)));
  ASSERT_TRUE(core.accept_goal(insert, at_ms(2)));
  EXPECT_FALSE(core.observe_bound_geometry(geometry_for(insert, 1U), at_ms(3)));
  EXPECT_FALSE(core.snapshot().result.has_value());
  ASSERT_TRUE(core.observe_owner_physical(
    physical_for(insert, 1U, true, true), at_ms(4)));
  ASSERT_TRUE(core.snapshot().result.has_value());
  EXPECT_TRUE(core.snapshot().result->success);

}

TEST(PrecisionDockServerCore, WithdrawLoadedBaselineCannotClaimCompletion)
{
  const auto configs = load_configs(true);
  Core core(configs.runtime.vehicle, configs.runtime.mission, configs.sensors);
  const auto withdraw = make_goal(configs, 2U, Goal::MANEUVER_WITHDRAW, 12U, 9U);
  ASSERT_TRUE(core.set_lifecycle_active(true, at_ms(1)));
  ASSERT_TRUE(core.accept_goal(withdraw, at_ms(2)));
  ASSERT_TRUE(core.observe_owner_physical(
    physical_for(withdraw, 1U, true, true, false, true), at_ms(3)));
  EXPECT_EQ(State::kExecuting, core.snapshot().state);
  EXPECT_FALSE(core.snapshot().result.has_value());
}

TEST(PrecisionDockServerCore, IdentityAndRevisionMismatchFailClosed)
{
  const auto configs = load_configs(true);
  Core core(configs.runtime.vehicle, configs.runtime.mission, configs.sensors);
  const auto goal = make_goal(configs, 1U, Goal::MANEUVER_APPROACH);
  ASSERT_TRUE(core.set_lifecycle_active(true, at_ms(1)));
  ASSERT_TRUE(core.accept_goal(goal, at_ms(2)));
  auto wrong = geometry_for(goal, 1U);
  ++wrong.action_token;
  EXPECT_FALSE(core.observe_bound_geometry(wrong, at_ms(3)));
  EXPECT_EQ(State::kManualReviewHold, core.snapshot().state);

  Core replay(configs.runtime.vehicle, configs.runtime.mission, configs.sensors);
  ASSERT_TRUE(replay.set_lifecycle_active(true, at_ms(1)));
  ASSERT_TRUE(replay.accept_goal(goal, at_ms(2)));
  ASSERT_TRUE(replay.observe_owner_physical(
    physical_for(goal, 1U, false, false), at_ms(3)));
  EXPECT_FALSE(replay.observe_owner_physical(
    physical_for(goal, 1U, false, false), at_ms(4)));
  EXPECT_EQ(State::kManualReviewHold, replay.snapshot().state);
}

TEST(PrecisionDockServerCore, FreshnessExpiryPreservesProcessAndNeverFabricatesResult)
{
  const auto configs = load_configs(true);
  Core core(configs.runtime.vehicle, configs.runtime.mission, configs.sensors);
  const auto approach = make_goal(configs, 1U, Goal::MANEUVER_APPROACH);
  ASSERT_TRUE(core.set_lifecycle_active(true, at_ms(1)));
  ASSERT_TRUE(core.accept_goal(approach, at_ms(2)));
  ASSERT_TRUE(core.observe_owner_physical(
    physical_for(approach, 1U, false, false), at_ms(3)));
  ASSERT_TRUE(core.observe_bound_geometry(geometry_for(approach, 1U), at_ms(4)));
  const auto stale = core.tick(at_ms(700));
  EXPECT_EQ(State::kOperationalHold, stale.state);
  EXPECT_TRUE(stale.task_preserved);
  EXPECT_FALSE(stale.process_should_exit);
  EXPECT_FALSE(stale.result.has_value());

  Core insert_core(configs.runtime.vehicle, configs.runtime.mission, configs.sensors);
  const auto insert = make_goal(configs, 1U, Goal::MANEUVER_INSERT, 15U, 1U);
  ASSERT_TRUE(insert_core.set_lifecycle_active(true, at_ms(1)));
  ASSERT_TRUE(insert_core.accept_goal(insert, at_ms(2)));
  ASSERT_TRUE(insert_core.observe_owner_physical(
    physical_for(insert, 2U, true, false), at_ms(3)));
  const auto uncertain = insert_core.tick(at_ms(300));
  EXPECT_EQ(State::kOperationalHold, uncertain.state);
  EXPECT_FALSE(uncertain.process_should_exit);
  EXPECT_FALSE(uncertain.result.has_value());
}

TEST(PrecisionDockServerCore, ExactReviewedGoalAndMonotonicIdentityAreRequired)
{
  const auto configs = load_configs(true);
  Core core(configs.runtime.vehicle, configs.runtime.mission, configs.sensors);
  ASSERT_TRUE(core.set_lifecycle_active(true, at_ms(1)));
  auto altered = make_goal(configs, 1U, Goal::MANEUVER_APPROACH);
  altered.target_pose.pose.position.x += 0.001;
  EXPECT_FALSE(core.accept_goal(altered, at_ms(2)));
  EXPECT_EQ(State::kIdle, core.snapshot().state);

  const auto first = make_goal(configs, 1U, Goal::MANEUVER_INSERT, 20U, 4U);
  ASSERT_TRUE(core.accept_goal(first, at_ms(3)));
  ASSERT_TRUE(core.observe_owner_physical(
    physical_for(first, 3U, true, true), at_ms(4)));
  ASSERT_TRUE(core.release_goal({20U, 4U}, at_ms(5)));
  EXPECT_FALSE(core.accept_goal(first, at_ms(6)));
  EXPECT_EQ(State::kIdle, core.snapshot().state);
}

TEST(PrecisionDockServerCore, ClockRegressionLatchesFault)
{
  const auto configs = load_configs(true);
  Core core(configs.runtime.vehicle, configs.runtime.mission, configs.sensors);
  ASSERT_TRUE(core.set_lifecycle_active(true, at_ms(10)));
  EXPECT_EQ(State::kFault, core.tick(at_ms(9)).state);
  EXPECT_FALSE(core.tick(at_ms(20)).process_should_exit);
}

}  // namespace
