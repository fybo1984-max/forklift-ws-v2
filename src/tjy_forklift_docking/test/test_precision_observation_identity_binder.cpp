#include <gtest/gtest.h>

#include <chrono>
#include <limits>

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_docking/precision_observation_identity_binder.hpp"
#include "tjy_forklift_sensors/sensor_config.hpp"

namespace config = tjy_forklift_config;
namespace docking = tjy_forklift_docking;
namespace interfaces = tjy_forklift_interfaces;

namespace
{

using namespace std::chrono_literals;

docking::PrecisionObservationBindingConfig enabled_config()
{
  return {true, "base_footprint", 600ms};
}

docking::DockingDecision approach_decision(
  std::uint64_t epoch = 7U, std::uint64_t token = 11U)
{
  docking::DockingDecision decision;
  decision.action = docking::DockingAction::kPrecisionApproach;
  decision.mission_epoch = epoch;
  decision.action_token = token;
  return decision;
}

interfaces::action::PrecisionDock::Goal approach_goal(
  std::uint64_t epoch = 7U, std::uint64_t token = 11U)
{
  interfaces::action::PrecisionDock::Goal goal;
  goal.mission_epoch = epoch;
  goal.action_token = token;
  goal.station_id = "station_1";
  goal.maneuver = interfaces::action::PrecisionDock::Goal::MANEUVER_APPROACH;
  return goal;
}

interfaces::msg::PrecisionGeometryObservation geometry(
  std::uint64_t revision, double longitudinal = 0.2,
  double lateral = 0.01, double heading = 0.005)
{
  interfaces::msg::PrecisionGeometryObservation message;
  message.header.frame_id = "base_footprint";
  message.header.stamp.sec = static_cast<std::int32_t>(revision);
  message.observation_revision = revision;
  message.longitudinal_error_m = longitudinal;
  message.lateral_error_m = lateral;
  message.heading_error_rad = heading;
  message.valid = true;
  message.status_detail = "fresh";
  return message;
}

}  // namespace

TEST(PrecisionObservationIdentityBinder, AdmittedCameraCannotBypassDisabledDockingRuntime)
{
  auto mission = config::parse_mission_configuration_file(
    TJY_MISSION_CONFIG_PATH);
  mission.docking_runtime.enabled = false;
  const auto sensors = tjy_forklift_sensors::parse_sensor_configuration_file(
    TJY_SENSOR_CONFIG_PATH);
  const auto policy = docking::make_precision_observation_binding_config(
    mission, sensors);

  EXPECT_FALSE(mission.docking_runtime.enabled);
  EXPECT_TRUE(sensors.d435i.precision_docking_enabled);
  EXPECT_FALSE(policy.enabled);
  EXPECT_EQ(policy.expected_frame_id, "base_footprint");
  EXPECT_EQ(policy.source_timeout, 600ms);

  docking::PrecisionObservationIdentityBinder binder(policy);
  const auto now = docking::PrecisionObservationIdentityBinder::TimePoint(10s);
  EXPECT_FALSE(binder.set_lifecycle_active(true, now));
  EXPECT_FALSE(binder.bind_active_goal(
      approach_decision(), approach_goal(), now));
  EXPECT_FALSE(binder.observe(geometry(1U), now));
  const auto snapshot = binder.snapshot();
  EXPECT_EQ(snapshot.state, docking::PrecisionObservationBindingState::kDisabled);
  EXPECT_FALSE(snapshot.message.valid);
  EXPECT_EQ(snapshot.message.mission_epoch, 0U);
  EXPECT_EQ(snapshot.message.action_token, 0U);
}

TEST(PrecisionObservationIdentityBinder, RequiresNewGeometryAfterExactApproachBinding)
{
  const auto start = docking::PrecisionObservationIdentityBinder::TimePoint(20s);
  docking::PrecisionObservationIdentityBinder replayed(enabled_config());
  ASSERT_TRUE(replayed.set_lifecycle_active(true, start));
  EXPECT_FALSE(replayed.observe(geometry(4U), start + 1ms));
  ASSERT_TRUE(replayed.bind_active_goal(
      approach_decision(), approach_goal(), start + 2ms));
  EXPECT_FALSE(replayed.observe(geometry(4U), start + 3ms));
  EXPECT_EQ(
    replayed.snapshot().state,
    docking::PrecisionObservationBindingState::kFault);

  docking::PrecisionObservationIdentityBinder binder(enabled_config());
  ASSERT_TRUE(binder.set_lifecycle_active(true, start));

  // A sample seen before the action is useful only as a replay floor. It may
  // never be attached retroactively to a later goal.
  EXPECT_FALSE(binder.observe(geometry(4U), start + 10ms));
  EXPECT_EQ(
    binder.snapshot().state,
    docking::PrecisionObservationBindingState::kAwaitingGoal);
  ASSERT_TRUE(binder.bind_active_goal(
      approach_decision(), approach_goal(), start + 20ms));
  EXPECT_EQ(
    binder.snapshot().state,
    docking::PrecisionObservationBindingState::kAwaitingObservation);

  ASSERT_TRUE(binder.observe(geometry(5U), start + 30ms));
  const auto bound = binder.snapshot();
  EXPECT_EQ(bound.state, docking::PrecisionObservationBindingState::kFresh);
  EXPECT_TRUE(bound.message.valid);
  EXPECT_EQ(bound.message.mission_epoch, 7U);
  EXPECT_EQ(bound.message.action_token, 11U);
  EXPECT_EQ(bound.message.source_observation_revision, 5U);
  EXPECT_DOUBLE_EQ(bound.message.longitudinal_error_m, 0.2);
  EXPECT_DOUBLE_EQ(bound.message.lateral_error_m, 0.01);
  EXPECT_DOUBLE_EQ(bound.message.heading_error_rad, 0.005);
  EXPECT_NE(
    bound.message.status_detail.find("physical transfer state is not attached"),
    std::string::npos);
}

TEST(PrecisionObservationIdentityBinder, SupportsInsertButCannotReplaceActiveIdentity)
{
  docking::PrecisionObservationIdentityBinder binder(enabled_config());
  const auto start = docking::PrecisionObservationIdentityBinder::TimePoint(30s);
  ASSERT_TRUE(binder.set_lifecycle_active(true, start));

  auto insert_decision = approach_decision();
  insert_decision.action = docking::DockingAction::kInsertForks;
  auto insert_goal = approach_goal();
  insert_goal.maneuver = interfaces::action::PrecisionDock::Goal::MANEUVER_INSERT;
  ASSERT_TRUE(binder.bind_active_goal(
      insert_decision, insert_goal, start + 1ms));
  ASSERT_TRUE(binder.release_active_goal({7U, 11U}, start + 2ms));

  auto wrong_goal = approach_goal();
  wrong_goal.action_token = 12U;
  EXPECT_FALSE(binder.bind_active_goal(
      approach_decision(), wrong_goal, start + 3ms));
  ASSERT_TRUE(binder.bind_active_goal(
      approach_decision(), approach_goal(), start + 4ms));
  EXPECT_FALSE(binder.bind_active_goal(
      approach_decision(8U, 20U), approach_goal(8U, 20U), start + 5ms));

  EXPECT_FALSE(binder.release_active_goal({8U, 20U}, start + 6ms));
  ASSERT_TRUE(binder.observe(geometry(1U), start + 7ms));
  EXPECT_EQ(binder.snapshot().message.mission_epoch, 7U);
  EXPECT_EQ(binder.snapshot().message.action_token, 11U);

  ASSERT_TRUE(binder.release_active_goal({7U, 11U}, start + 8ms));
  const auto released = binder.snapshot();
  EXPECT_EQ(
    released.state, docking::PrecisionObservationBindingState::kAwaitingGoal);
  EXPECT_FALSE(released.message.valid);
  EXPECT_EQ(released.message.mission_epoch, 0U);
  EXPECT_EQ(released.message.action_token, 0U);

  ASSERT_TRUE(binder.bind_active_goal(
      approach_decision(8U, 20U), approach_goal(8U, 20U), start + 9ms));
  ASSERT_TRUE(binder.observe(geometry(2U), start + 10ms));
  EXPECT_EQ(binder.snapshot().message.mission_epoch, 8U);
  EXPECT_EQ(binder.snapshot().message.action_token, 20U);
}

TEST(PrecisionObservationIdentityBinder, ExactLeaseBoundaryClearsGeometryAndCanRecover)
{
  docking::PrecisionObservationIdentityBinder binder(enabled_config());
  const auto start = docking::PrecisionObservationIdentityBinder::TimePoint(40s);
  ASSERT_TRUE(binder.set_lifecycle_active(true, start));
  ASSERT_TRUE(binder.bind_active_goal(
      approach_decision(), approach_goal(), start + 1ms));
  ASSERT_TRUE(binder.observe(geometry(1U), start + 10ms));

  EXPECT_EQ(
    binder.tick(start + 609ms).state,
    docking::PrecisionObservationBindingState::kFresh);
  const auto stale = binder.tick(start + 610ms);
  EXPECT_EQ(stale.state, docking::PrecisionObservationBindingState::kStale);
  EXPECT_FALSE(stale.message.valid);
  EXPECT_EQ(stale.message.mission_epoch, 7U);
  EXPECT_EQ(stale.message.action_token, 11U);
  EXPECT_DOUBLE_EQ(stale.message.longitudinal_error_m, 0.0);
  EXPECT_DOUBLE_EQ(stale.message.lateral_error_m, 0.0);
  EXPECT_DOUBLE_EQ(stale.message.heading_error_rad, 0.0);

  ASSERT_TRUE(binder.observe(geometry(2U, 0.1, -0.02, -0.01), start + 620ms));
  EXPECT_EQ(
    binder.snapshot().state, docking::PrecisionObservationBindingState::kFresh);
  EXPECT_GT(
    binder.snapshot().message.binding_revision, stale.message.binding_revision);
}

TEST(PrecisionObservationIdentityBinder, InvalidSourceAndReplayFailClosed)
{
  docking::PrecisionObservationIdentityBinder binder(enabled_config());
  const auto start = docking::PrecisionObservationIdentityBinder::TimePoint(50s);
  ASSERT_TRUE(binder.set_lifecycle_active(true, start));
  ASSERT_TRUE(binder.bind_active_goal(
      approach_decision(), approach_goal(), start + 1ms));

  auto unavailable = geometry(1U);
  unavailable.valid = false;
  unavailable.header.stamp.sec = 0;
  unavailable.header.stamp.nanosec = 0U;
  EXPECT_FALSE(binder.observe(unavailable, start + 2ms));
  EXPECT_EQ(
    binder.snapshot().state,
    docking::PrecisionObservationBindingState::kSourceUnavailable);
  EXPECT_EQ(binder.snapshot().message.mission_epoch, 7U);
  EXPECT_EQ(binder.snapshot().message.action_token, 11U);

  ASSERT_TRUE(binder.observe(geometry(2U), start + 3ms));
  EXPECT_FALSE(binder.observe(geometry(2U), start + 4ms));
  EXPECT_EQ(
    binder.snapshot().state, docking::PrecisionObservationBindingState::kFault);
  EXPECT_FALSE(binder.snapshot().message.valid);
  EXPECT_FALSE(binder.set_lifecycle_active(true, start + 5ms));
  EXPECT_FALSE(binder.observe(geometry(3U), start + 6ms));
}

TEST(PrecisionObservationIdentityBinder, FrameValueAndClockFaultsAreSticky)
{
  const auto start = docking::PrecisionObservationIdentityBinder::TimePoint(60s);
  docking::PrecisionObservationIdentityBinder wrong_frame(enabled_config());
  ASSERT_TRUE(wrong_frame.set_lifecycle_active(true, start));
  auto misframed = geometry(1U);
  misframed.header.frame_id = "d435i_link";
  EXPECT_FALSE(wrong_frame.observe(misframed, start + 1ms));
  EXPECT_EQ(
    wrong_frame.snapshot().state,
    docking::PrecisionObservationBindingState::kFault);

  docking::PrecisionObservationIdentityBinder invalid_value(enabled_config());
  ASSERT_TRUE(invalid_value.set_lifecycle_active(true, start));
  ASSERT_TRUE(invalid_value.bind_active_goal(
      approach_decision(), approach_goal(), start + 1ms));
  auto nan = geometry(1U);
  nan.lateral_error_m = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(invalid_value.observe(nan, start + 2ms));
  EXPECT_EQ(
    invalid_value.snapshot().state,
    docking::PrecisionObservationBindingState::kFault);

  docking::PrecisionObservationIdentityBinder replayed_stamp(enabled_config());
  ASSERT_TRUE(replayed_stamp.set_lifecycle_active(true, start));
  ASSERT_TRUE(replayed_stamp.bind_active_goal(
      approach_decision(), approach_goal(), start + 1ms));
  ASSERT_TRUE(replayed_stamp.observe(geometry(1U), start + 2ms));
  auto newer_revision_old_stamp = geometry(2U);
  newer_revision_old_stamp.header.stamp.sec = 1;
  EXPECT_FALSE(replayed_stamp.observe(newer_revision_old_stamp, start + 3ms));
  EXPECT_EQ(
    replayed_stamp.snapshot().state,
    docking::PrecisionObservationBindingState::kFault);

  docking::PrecisionObservationIdentityBinder regressed_clock(enabled_config());
  ASSERT_TRUE(regressed_clock.set_lifecycle_active(true, start));
  EXPECT_EQ(
    regressed_clock.tick(start - 1ms).state,
    docking::PrecisionObservationBindingState::kFault);
  EXPECT_FALSE(regressed_clock.set_lifecycle_active(true, start + 1ms));
}
