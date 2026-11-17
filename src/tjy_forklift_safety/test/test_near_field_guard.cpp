#include "tjy_forklift_safety/near_field_guard.hpp"

#include <chrono>
#include <vector>

#include <gtest/gtest.h>

namespace safety = tjy_forklift_safety;
using namespace std::chrono_literals;

namespace
{

safety::NearFieldConfig config()
{
  safety::NearFieldConfig result;
  result.source_timeout = 300ms;
  result.resume_clear_duration = 1s;
  result.front_stop_m = 0.8;
  result.front_resume_m = 1.0;
  result.rear_stop_m = 0.8;
  result.rear_resume_m = 1.0;
  result.lateral_stop_m = 0.4;
  result.lateral_resume_m = 0.5;
  result.self_filter_margin_m = 0.05;
  result.sensor_names = {"front_left", "front_right", "fork"};
  result.empty_footprint = {{-1.0, -0.5}, {-1.0, 0.5}, {1.0, 0.5}, {1.0, -0.5}};
  result.loaded_footprint = {{-1.5, -0.7}, {-1.5, 0.7}, {1.0, 0.7}, {1.0, -0.7}};
  return result;
}

void update_all(
  safety::NearFieldGuard & guard, safety::NearFieldGuard::TimePoint stamp,
  std::vector<safety::Point2> first_points = {})
{
  ASSERT_TRUE(guard.update_sensor(
      safety::SensorIndex::kFrontLeft, stamp, std::move(first_points)));
  ASSERT_TRUE(guard.update_sensor(safety::SensorIndex::kFrontRight, stamp, {}));
  ASSERT_TRUE(guard.update_sensor(safety::SensorIndex::kFork, stamp, {}));
}

}  // namespace

TEST(NearFieldGuard, MissingAndExpiredSensorsFailClosed)
{
  safety::NearFieldGuard guard(config());
  const auto start = safety::NearFieldGuard::TimePoint{};

  const auto missing = guard.evaluate(
    start, safety::TravelDirection::kForward, safety::LoadState::kEmpty);
  EXPECT_EQ(missing.hold_mask,
    safety::kFrontLeftStaleHold | safety::kFrontRightStaleHold | safety::kForkStaleHold);

  update_all(guard, start);
  const auto fresh = guard.evaluate(
    start, safety::TravelDirection::kForward, safety::LoadState::kEmpty);
  EXPECT_FALSE(fresh.hold_required);
  EXPECT_GT(fresh.revision, missing.revision);

  const auto expired = guard.evaluate(
    start + 301ms, safety::TravelDirection::kForward, safety::LoadState::kEmpty);
  EXPECT_TRUE(expired.hold_required);
  EXPECT_GT(expired.revision, fresh.revision);
}

TEST(NearFieldGuard, FrontObstacleUsesStopResumeHysteresisAndContinuousClear)
{
  safety::NearFieldGuard guard(config());
  const auto start = safety::NearFieldGuard::TimePoint{};
  update_all(guard, start, {{1.7, 0.0}});

  const auto stopped = guard.evaluate(
    start, safety::TravelDirection::kForward, safety::LoadState::kEmpty);
  EXPECT_EQ(stopped.hold_mask, safety::kFrontObstacleHold);

  update_all(guard, start + 100ms, {{1.9, 0.0}});
  const auto hysteresis = guard.evaluate(
    start + 100ms, safety::TravelDirection::kForward, safety::LoadState::kEmpty);
  EXPECT_EQ(hysteresis.hold_mask, safety::kFrontObstacleHold);

  update_all(guard, start + 200ms, {{2.1, 0.0}});
  const auto clearing = guard.evaluate(
    start + 200ms, safety::TravelDirection::kForward, safety::LoadState::kEmpty);
  EXPECT_TRUE(clearing.obstacle_clear_pending);

  update_all(guard, start + 1200ms, {{2.1, 0.0}});
  const auto clear = guard.evaluate(
    start + 1200ms, safety::TravelDirection::kForward, safety::LoadState::kEmpty);
  EXPECT_FALSE(clear.hold_required);
  EXPECT_GT(clear.revision, stopped.revision);
}

TEST(NearFieldGuard, DirectionSelectsLongitudinalEndButAlwaysGuardsSides)
{
  const auto start = safety::NearFieldGuard::TimePoint{};
  safety::NearFieldGuard forward_guard(config());
  update_all(forward_guard, start, {{-1.5, 0.0}, {0.0, 0.8}});
  const auto forward = forward_guard.evaluate(
    start, safety::TravelDirection::kForward, safety::LoadState::kEmpty);
  EXPECT_EQ(forward.hold_mask, safety::kLeftObstacleHold);

  safety::NearFieldGuard reverse_guard(config());
  update_all(reverse_guard, start, {{-1.5, 0.0}});
  const auto reverse = reverse_guard.evaluate(
    start, safety::TravelDirection::kReverse, safety::LoadState::kEmpty);
  EXPECT_EQ(reverse.hold_mask, safety::kRearObstacleHold);
}

TEST(NearFieldGuard, LoadedFootprintFiltersOnlyItsConfiguredOutline)
{
  const auto start = safety::NearFieldGuard::TimePoint{};
  safety::NearFieldGuard empty_guard(config());
  update_all(empty_guard, start, {{-1.3, 0.0}});
  const auto empty = empty_guard.evaluate(
    start, safety::TravelDirection::kReverse, safety::LoadState::kEmpty);
  EXPECT_EQ(empty.hold_mask, safety::kRearObstacleHold);
  EXPECT_EQ(empty.retained_point_count[0], 1U);

  safety::NearFieldGuard loaded_guard(config());
  update_all(loaded_guard, start, {{-1.3, 0.0}});
  const auto loaded = loaded_guard.evaluate(
    start, safety::TravelDirection::kReverse, safety::LoadState::kLoaded);
  EXPECT_FALSE(loaded.hold_required);
  EXPECT_EQ(loaded.retained_point_count[0], 0U);
}

TEST(NearFieldGuard, InvalidOrRegressingInputInvalidatesOnlyThatSensor)
{
  safety::NearFieldGuard guard(config());
  const auto start = safety::NearFieldGuard::TimePoint{};
  update_all(guard, start + 10ms);
  EXPECT_FALSE(guard.update_sensor(
      safety::SensorIndex::kFrontRight, start, {{0.0, 0.0}}));

  const auto decision = guard.evaluate(
    start + 10ms, safety::TravelDirection::kStationary, safety::LoadState::kEmpty);
  EXPECT_EQ(decision.hold_mask, safety::kFrontRightStaleHold);
}

TEST(NearFieldGuard, ExplicitInvalidationRevokesPreviousObservation)
{
  safety::NearFieldGuard guard(config());
  const auto start = safety::NearFieldGuard::TimePoint{};
  update_all(guard, start);
  ASSERT_FALSE(guard.evaluate(
      start, safety::TravelDirection::kForward,
      safety::LoadState::kEmpty).hold_required);

  ASSERT_TRUE(guard.invalidate_sensor(safety::SensorIndex::kFork));
  const auto invalidated = guard.evaluate(
    start, safety::TravelDirection::kForward, safety::LoadState::kEmpty);
  EXPECT_EQ(invalidated.hold_mask, safety::kForkStaleHold);
}
