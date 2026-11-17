#include <gtest/gtest.h>
#include <cmath>
#include <limits>

#include "tjy_forklift_bringup/simple_task_plan.hpp"
#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_mission/mission_runtime_config.hpp"

namespace
{

tjy_forklift_config::RuntimeConfiguration runtime_config()
{
  return tjy_forklift_config::load_runtime_configuration(
    TJY_VEHICLE_CONFIG_PATH, TJY_MISSION_CONFIG_PATH);
}

tjy_forklift_mission::MissionSnapshot snapshot_at(
  const tjy_forklift_config::RuntimeConfiguration & runtime,
  std::size_t step,
  tjy_forklift_mission::MissionLoadState load)
{
  tjy_forklift_mission::MissionSnapshot snapshot;
  snapshot.plan = tjy_forklift_mission::make_mission_plan(runtime.mission);
  snapshot.current_step = step;
  snapshot.task_epoch = step + 1U;
  snapshot.revision = step;
  snapshot.load_state = load;
  return snapshot;
}

TEST(SimpleTaskPlan, UsesOneProfileForBothStationOneApproaches)
{
  const auto runtime = runtime_config();
  const auto first = tjy_forklift_bringup::make_simple_task_plan(
    runtime, snapshot_at(runtime, 0U, tjy_forklift_mission::MissionLoadState::kEmpty));
  const auto second = tjy_forklift_bringup::make_simple_task_plan(
    runtime, snapshot_at(runtime, 2U, tjy_forklift_mission::MissionLoadState::kEmpty));

  ASSERT_TRUE(first.docking.has_value());
  ASSERT_TRUE(second.docking.has_value());
  EXPECT_EQ(first.docking->station_id, 1U);
  EXPECT_EQ(second.docking->station_id, 1U);
  EXPECT_NE(first.navigation_pose.yaw_rad, second.navigation_pose.yaw_rad);
}

TEST(SimpleTaskPlan, RecognizesFinalParkWithoutHoldingMissionState)
{
  const auto runtime = runtime_config();
  const auto returning_home = tjy_forklift_bringup::make_simple_task_plan(
    runtime, snapshot_at(runtime, 4U, tjy_forklift_mission::MissionLoadState::kEmpty));

  EXPECT_TRUE(returning_home.requires_pivot());
  ASSERT_TRUE(returning_home.final_parking.has_value());
  EXPECT_DOUBLE_EQ(
    returning_home.navigation_pose.x_m,
    runtime.mission.station_4.return_approach_pose.x_m);
  EXPECT_DOUBLE_EQ(
    returning_home.navigation_pose.y_m,
    runtime.mission.station_4.return_approach_pose.y_m);
  EXPECT_DOUBLE_EQ(
    returning_home.navigation_pose.yaw_rad,
    runtime.mission.station_4.return_approach_pose.yaw_rad);
  EXPECT_NE(
    returning_home.navigation_pose.yaw_rad,
    returning_home.final_parking->reverse_start_pose.yaw_rad);
  EXPECT_NEAR(returning_home.final_parking->reverse_start_pose.yaw_rad, -2.008626493, 1e-9);
  EXPECT_DOUBLE_EQ(
    returning_home.final_parking->final_pose.yaw_rad,
    runtime.mission.station_4.navigation_pose.yaw_rad);
}

TEST(SimpleTaskPlan, RejectsLoadStateThatContradictsCurrentOperation)
{
  const auto runtime = runtime_config();
  EXPECT_THROW(
    tjy_forklift_bringup::make_simple_task_plan(
      runtime, snapshot_at(runtime, 1U, tjy_forklift_mission::MissionLoadState::kEmpty)),
    std::runtime_error);
}

TEST(SimpleTaskPlan, EmptyParkingUsesMeasuredHandoffAndPostPivotPosition)
{
  const auto runtime = runtime_config();
  const auto & mission = runtime.mission;
  const auto nominal = mission.station_4.return_approach_pose;
  for (const double shift : {-0.26, 0.0, 0.26}) {
    auto measured = nominal;
    measured.x_m += shift;
    const auto parking = tjy_forklift_bringup::make_live_final_parking_plan(mission, measured);
    ASSERT_TRUE(parking.has_value());
    EXPECT_DOUBLE_EQ(parking->reverse_start_pose.x_m, measured.x_m);
    EXPECT_DOUBLE_EQ(parking->reverse_start_pose.y_m, measured.y_m);
    const double heading = parking->reverse_start_pose.yaw_rad;
    const double dx = parking->final_pose.x_m - measured.x_m;
    const double dy = parking->final_pose.y_m - measured.y_m;
    EXPECT_LT(std::cos(heading) * dx + std::sin(heading) * dy, 0.0);
    EXPECT_NEAR(-std::sin(heading) * dx + std::cos(heading) * dy, 0.0, 1e-12);
    measured.x_m += 0.10;
    const auto after_pivot = tjy_forklift_bringup::make_live_final_parking_plan(mission, measured);
    ASSERT_TRUE(after_pivot.has_value());
    EXPECT_NE(after_pivot->reverse_start_pose.yaw_rad, heading);
    EXPECT_DOUBLE_EQ(after_pivot->final_pose.x_m, parking->final_pose.x_m);
  }
}

TEST(SimpleTaskPlan, ParkingRejectsUnboundedPoseAndHandlesAlreadyReachedEndpoint)
{
  const auto runtime = runtime_config();
  auto pose = runtime.mission.station_4.navigation_pose;
  const auto parking = tjy_forklift_bringup::make_live_final_parking_plan(runtime.mission, pose);
  ASSERT_TRUE(parking.has_value());
  EXPECT_DOUBLE_EQ(parking->reverse_start_pose.yaw_rad, pose.yaw_rad);
  pose.x_m += runtime.mission.acceptance.station4_max_approach_distance_m + 0.01;
  EXPECT_FALSE(tjy_forklift_bringup::make_live_final_parking_plan(runtime.mission, pose));
  pose.x_m = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(tjy_forklift_bringup::make_live_final_parking_plan(runtime.mission, pose));
}

TEST(SimpleTaskPlan, FinalParkingChecksConfiguredCoordinatesAndWrappedYaw)
{
  auto mission = runtime_config().mission;
  mission.station_4.navigation_pose = {0.0, 0.0, std::acos(-1.0) - 0.05};
  const auto & target = mission.station_4.navigation_pose;
  auto pose = target;
  EXPECT_TRUE(tjy_forklift_bringup::final_parking_pose_accepted(mission, pose));
  pose.x_m = mission.acceptance.station4_x_tolerance_m;
  pose.y_m = -mission.acceptance.station4_y_tolerance_m;
  pose.yaw_rad = -std::acos(-1.0) + 0.05;
  EXPECT_TRUE(tjy_forklift_bringup::final_parking_pose_accepted(mission, pose));
  pose.x_m += 0.001;
  EXPECT_FALSE(tjy_forklift_bringup::final_parking_pose_accepted(mission, pose));
  pose = target;
  pose.y_m = mission.acceptance.station4_y_tolerance_m + 0.001;
  EXPECT_FALSE(tjy_forklift_bringup::final_parking_pose_accepted(mission, pose));
  pose = target;
  pose.yaw_rad += mission.acceptance.station4_yaw_tolerance_rad + 0.001;
  EXPECT_FALSE(tjy_forklift_bringup::final_parking_pose_accepted(mission, pose));
  pose = target;
  pose.yaw_rad = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(tjy_forklift_bringup::final_parking_pose_accepted(mission, pose));
}

TEST(SimpleTaskPlan, ParkingWaitsForFreshFiniteMapPose)
{
  const auto mission = runtime_config().mission;
  auto pose = mission.station_4.navigation_pose;
  EXPECT_TRUE(tjy_forklift_bringup::fresh_map_pose(mission, pose, 0.0));
  EXPECT_TRUE(tjy_forklift_bringup::fresh_map_pose(
      mission, pose, mission.localization.tracked_pose_timeout_s * 0.5));
  EXPECT_FALSE(tjy_forklift_bringup::fresh_map_pose(
      mission, pose, mission.localization.tracked_pose_timeout_s));
  EXPECT_FALSE(tjy_forklift_bringup::fresh_map_pose(mission, pose, -0.001));
  EXPECT_FALSE(tjy_forklift_bringup::fresh_map_pose(
      mission, pose, std::numeric_limits<double>::quiet_NaN()));
  pose.x_m = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(tjy_forklift_bringup::fresh_map_pose(mission, pose, 0.0));
}

}  // namespace
