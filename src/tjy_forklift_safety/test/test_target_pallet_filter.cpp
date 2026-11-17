#include "tjy_forklift_safety/target_pallet_filter.hpp"

#include <chrono>
#include <gtest/gtest.h>

namespace safety = tjy_forklift_safety;
namespace config = tjy_forklift_config;
namespace sensors = tjy_forklift_sensors;
using namespace std::chrono_literals;

namespace
{

builtin_interfaces::msg::Time stamp(std::int32_t seconds, std::uint32_t nanos = 0U)
{
  builtin_interfaces::msg::Time output;
  output.sec = seconds;
  output.nanosec = nanos;
  return output;
}
tjy_forklift_interfaces::msg::MissionLoadState station_1_pickup(
  const builtin_interfaces::msg::Time & source_stamp)
{
  tjy_forklift_interfaces::msg::MissionLoadState output;
  output.header.frame_id = "base_footprint";
  output.header.stamp = source_stamp;
  output.task_epoch = 80U;
  output.mission_revision = 191U;
  output.load_state = output.LOAD_EMPTY;
  output.station_id = 1U;
  output.operation = output.OPERATION_PICKUP;
  return output;
}

tjy_forklift_interfaces::msg::PalletFaceObservation pallet_face(
  const builtin_interfaces::msg::Time & source_stamp)
{
  tjy_forklift_interfaces::msg::PalletFaceObservation output;
  output.header.frame_id = "base_footprint";
  output.header.stamp = source_stamp;
  output.observation_revision = 41U;
  output.longitudinal_m = -0.555;
  output.lateral_m = 0.0;
  output.yaw_rad = 0.0;
  output.valid = true;
  return output;
}

struct Fixture
{
  config::RuntimeConfiguration runtime = config::load_runtime_configuration(
    TJY_VEHICLE_CONFIG_PATH, TJY_MISSION_CONFIG_PATH);
  sensors::SensorConfiguration sensor_config =
    sensors::parse_sensor_configuration_file(TJY_SENSOR_CONFIG_PATH);
  safety::TargetPalletFilter filter{safety::make_target_pallet_filter_config(
      runtime.vehicle, sensor_config, runtime.mission)};
};

}  // namespace

TEST(TargetPalletFilter, ExcludesOnlyFreshStationOnePickupRectangle)
{
  Fixture fixture;
  const auto now = safety::TargetPalletFilter::TimePoint{1000s};
  const auto ros_now = stamp(100);
  const auto source = stamp(99, 900000000U);
  ASSERT_TRUE(fixture.filter.observe_mission(
      station_1_pickup(source), ros_now, now));
  ASSERT_TRUE(fixture.filter.observe_observation(
      pallet_face(source), ros_now, now));

  const auto exclusion = fixture.filter.exclusion(now);
  ASSERT_TRUE(exclusion.has_value());
  EXPECT_TRUE(exclusion->contains({-1.055, 0.0}));
  EXPECT_FALSE(exclusion->contains({-1.055, 0.86}));
  EXPECT_FALSE(exclusion->contains({-0.055, 0.0}));
  EXPECT_FALSE(exclusion->contains({0.70, 0.0}));
}

TEST(TargetPalletFilter, WrongOperationAndExpiredLeaseExcludeNothing)
{
  Fixture fixture;
  const auto now = safety::TargetPalletFilter::TimePoint{1000s};
  const auto ros_now = stamp(100);
  const auto source = stamp(99, 900000000U);
  auto mission = station_1_pickup(source);
  mission.station_id = 2U;
  mission.operation = mission.OPERATION_DROPOFF;
  ASSERT_TRUE(fixture.filter.observe_mission(mission, ros_now, now));
  ASSERT_TRUE(fixture.filter.observe_observation(
      pallet_face(source), ros_now, now));
  EXPECT_FALSE(fixture.filter.exclusion(now).has_value());

  Fixture expired;
  ASSERT_TRUE(expired.filter.observe_mission(
      station_1_pickup(source), ros_now, now));
  ASSERT_TRUE(expired.filter.observe_observation(
      pallet_face(source), ros_now, now));
  EXPECT_FALSE(expired.filter.exclusion(now + 601ms).has_value());
}

TEST(TargetPalletFilter, RegressedMissionIdentityRevokesExclusion)
{
  Fixture fixture;
  const auto now = safety::TargetPalletFilter::TimePoint{1000s};
  ASSERT_TRUE(fixture.filter.observe_mission(
      station_1_pickup(stamp(100)), stamp(100), now));
  ASSERT_TRUE(fixture.filter.observe_observation(
      pallet_face(stamp(100)), stamp(100), now));
  ASSERT_TRUE(fixture.filter.exclusion(now).has_value());

  auto regressed = station_1_pickup(stamp(100, 1000000U));
  regressed.task_epoch = 79U;
  EXPECT_FALSE(fixture.filter.observe_mission(
      regressed, stamp(100, 1000000U), now + 1ms));
  EXPECT_FALSE(fixture.filter.exclusion(now + 1ms).has_value());
}

TEST(TargetPalletFilter, QueuedObservationDoesNotRevokeOrRenewFreshGeometry)
{
  Fixture fixture;
  const auto now = safety::TargetPalletFilter::TimePoint{1000s};
  const auto source = stamp(100);
  ASSERT_TRUE(fixture.filter.observe_mission(
      station_1_pickup(source), source, now));
  auto observation = pallet_face(source);
  observation.longitudinal_m = -1.20;
  observation.lateral_m = 0.30;
  ASSERT_TRUE(fixture.filter.observe_observation(observation, source, now));

  const auto exclusion = fixture.filter.exclusion(now);
  ASSERT_TRUE(exclusion.has_value());
  EXPECT_TRUE(exclusion->contains({-1.70, 0.30}));
  EXPECT_FALSE(exclusion->contains({-1.70, -0.50}));

  auto replay = observation;
  replay.header.stamp = stamp(100, 1000000U);
  EXPECT_FALSE(fixture.filter.observe_observation(replay, replay.header.stamp, now + 1ms));
  EXPECT_TRUE(fixture.filter.exclusion(now + 1ms).has_value());
  EXPECT_FALSE(fixture.filter.exclusion(now + 601ms).has_value());
}

TEST(TargetPalletFilter, InvalidObservationCannotBeReplayedAsValidAtSameRevision)
{
  for (const bool missing_stamp : {false, true}) {
    Fixture f;
    const auto now = safety::TargetPalletFilter::TimePoint{1000s};
    ASSERT_TRUE(f.filter.observe_mission(station_1_pickup(stamp(100)), stamp(100), now));
    auto observation = pallet_face(stamp(100));
    ASSERT_TRUE(f.filter.observe_observation(observation, stamp(100), now));
    ++observation.observation_revision;
    observation.header.stamp = missing_stamp ? stamp(0) : stamp(100, 1000000);
    observation.valid = false;
    EXPECT_FALSE(f.filter.observe_observation(observation, stamp(100, 1000000), now + 1ms));
    ASSERT_FALSE(f.filter.exclusion(now + 1ms).has_value());
    observation.header.stamp = stamp(100, 1000000);
    observation.valid = true;
    EXPECT_FALSE(f.filter.observe_observation(observation, stamp(100, 2000000), now + 2ms));
    EXPECT_FALSE(f.filter.exclusion(now + 2ms).has_value());
    ++observation.observation_revision;
    observation.header.stamp = stamp(100, 3000000);
    EXPECT_TRUE(f.filter.observe_observation(observation, observation.header.stamp, now + 3ms));
    EXPECT_TRUE(f.filter.exclusion(now + 3ms).has_value());
  }
}

namespace
{
tjy_forklift_interfaces::msg::PalletTargetEvidence tracked_target(
  const builtin_interfaces::msg::Time & time)
{
  tjy_forklift_interfaces::msg::PalletTargetEvidence m;
  m.header.frame_id = "base_footprint";
  m.header.stamp = time;
  m.pose_source_stamp = time;
  m.mission_epoch = 80U;
  m.mission_revision = 191U;
  m.action_token = 8U;
  m.maneuver = m.INSERT;
  m.face.x = -0.165;
  m.valid = true;
  return m;
}
}

TEST(TargetPalletFilter, HandoffSurvivesOcclusionButDoesNotHideAdjacentObstacle)
{
  Fixture f;
  const auto now = safety::TargetPalletFilter::TimePoint{1000s};
  ASSERT_TRUE(f.filter.observe_mission(station_1_pickup(stamp(100)), stamp(100), now));
  ASSERT_TRUE(f.filter.observe_observation(pallet_face(stamp(100)), stamp(100), now));
  ASSERT_TRUE(f.filter.observe_tracking(tracked_target(stamp(100)), stamp(100), now));
  auto occluded = pallet_face(stamp(100, 1000000));
  occluded.valid = false;
  ++occluded.observation_revision;
  EXPECT_FALSE(f.filter.observe_observation(occluded, occluded.header.stamp, now + 1ms));
  const auto target = f.filter.exclusion(now + 1ms);
  ASSERT_TRUE(target.has_value());
  EXPECT_TRUE(target->contains({-1.05, -0.29}));  // 11月7日停车后静态点位置。
  EXPECT_FALSE(target->contains({-1.05, -0.85}));
  EXPECT_FALSE(target->contains({0.10, 0.0}));
  // 旧帧不续租，任务心跳也不能替代目标源。
  EXPECT_FALSE(f.filter.observe_tracking(tracked_target(stamp(100)), stamp(100, 100000000), now + 100ms));
  auto heartbeat = station_1_pickup(stamp(100, 700000000));
  ASSERT_TRUE(f.filter.observe_mission(heartbeat, heartbeat.header.stamp, now + 700ms));
  EXPECT_FALSE(f.filter.exclusion(now + 700ms).has_value());
}

TEST(TargetPalletFilter, TrackingRevocationNeverFallsBackToOldCameraRectangle)
{
  Fixture f;
  const auto now = safety::TargetPalletFilter::TimePoint{1000s};
  ASSERT_TRUE(f.filter.observe_mission(station_1_pickup(stamp(100)), stamp(100), now));
  ASSERT_TRUE(f.filter.observe_observation(pallet_face(stamp(100)), stamp(100), now));
  auto target = tracked_target(stamp(100));
  ASSERT_TRUE(f.filter.observe_tracking(target, stamp(100), now));
  target.valid = false;
  EXPECT_FALSE(f.filter.observe_tracking(target, stamp(100), now + 1ms));
  EXPECT_FALSE(f.filter.exclusion(now + 1ms).has_value());
  target.valid = true;
  EXPECT_FALSE(f.filter.observe_tracking(target, stamp(100), now + 2ms));
  target.header.stamp = stamp(100, 3000000);
  target.pose_source_stamp = target.header.stamp;
  ASSERT_TRUE(f.filter.observe_tracking(target, target.header.stamp, now + 3ms));
  EXPECT_TRUE(f.filter.exclusion(now + 3ms).has_value());
}

TEST(TargetPalletFilter, OldActionAndMissionCannotReviveTargetOrClearNewEvidence)
{
  Fixture f;
  const auto now = safety::TargetPalletFilter::TimePoint{1000s};
  ASSERT_TRUE(f.filter.observe_mission(station_1_pickup(stamp(100)), stamp(100), now));
  auto target = tracked_target(stamp(100));
  ASSERT_TRUE(f.filter.observe_tracking(target, stamp(100), now));
  --target.action_token;
  target.valid = false;
  EXPECT_FALSE(f.filter.observe_tracking(target, stamp(100), now + 1ms));
  EXPECT_TRUE(f.filter.exclusion(now + 1ms).has_value());
  auto mission = station_1_pickup(stamp(100, 2000000));
  --mission.task_epoch;
  EXPECT_FALSE(f.filter.observe_mission(mission, mission.header.stamp, now + 2ms));
  mission.header.stamp = stamp(100, 3000000);
  EXPECT_FALSE(f.filter.observe_mission(mission, mission.header.stamp, now + 3ms));
  EXPECT_FALSE(f.filter.exclusion(now + 3ms).has_value());
}

TEST(TargetPalletFilter, FreshFeedbackCannotRenewOldPoseAndDropoffCannotReuseInsertEvidence)
{
  Fixture f;
  const auto now = safety::TargetPalletFilter::TimePoint{1000s};
  auto mission = station_1_pickup(stamp(100));
  ASSERT_TRUE(f.filter.observe_mission(mission, stamp(100), now));
  auto target = tracked_target(stamp(100));
  target.pose_source_stamp = stamp(99);
  EXPECT_FALSE(f.filter.observe_tracking(target, stamp(100), now));
  EXPECT_FALSE(f.filter.exclusion(now).has_value());
  target.pose_source_stamp = stamp(100);
  ASSERT_TRUE(f.filter.observe_tracking(target, stamp(100), now));
  mission.header.stamp = stamp(100, 1000000);
  mission.station_id = 2U;
  mission.operation = mission.OPERATION_DROPOFF;
  ++mission.mission_revision;
  ASSERT_TRUE(f.filter.observe_mission(mission, mission.header.stamp, now + 1ms));
  EXPECT_FALSE(f.filter.exclusion(now + 1ms).has_value());
  target.header.stamp = mission.header.stamp;
  target.mission_revision = mission.mission_revision;
  ++target.action_token;
  EXPECT_FALSE(f.filter.observe_tracking(target, target.header.stamp, now + 1ms));
  target.maneuver = target.WITHDRAW;
  ASSERT_TRUE(f.filter.observe_tracking(target, target.header.stamp, now + 1ms));
  EXPECT_TRUE(f.filter.exclusion(now + 1ms).has_value());
}
