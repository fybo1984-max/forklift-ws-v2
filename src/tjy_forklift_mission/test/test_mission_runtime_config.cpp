#include <stdexcept>
#include <chrono>
#include <vector>

#include <gtest/gtest.h>

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_mission/mission_runtime_config.hpp"

namespace mission = tjy_forklift_mission;

TEST(MissionRuntimeConfig, ExpandsReviewedCycleIntoExplicitLoadOperations)
{
  const auto config = tjy_forklift_config::parse_mission_configuration_file(
    TJY_MISSION_CONFIG_PATH);
  const auto plan = mission::make_mission_plan(config);
  const std::vector<mission::MissionStep> expected{
    {1U, mission::MissionOperation::kPickup},
    {2U, mission::MissionOperation::kDropoff},
    {1U, mission::MissionOperation::kPickup},
    {3U, mission::MissionOperation::kDropoff},
    {4U, mission::MissionOperation::kNavigate}};
  EXPECT_EQ(plan, expected);

  mission::MissionCycle cycle(plan);
  EXPECT_EQ(cycle.decision().station_id, 1U);
  EXPECT_EQ(cycle.decision().operation, mission::MissionOperation::kPickup);
  EXPECT_EQ(cycle.decision().load_state, mission::MissionLoadState::kEmpty);

  const auto vehicle = tjy_forklift_config::parse_vehicle_configuration_file(
    TJY_VEHICLE_CONFIG_PATH);
  const auto runtime = mission::make_mission_runtime_config(vehicle, config);
  EXPECT_EQ(runtime.base_frame, "base_footprint");
  EXPECT_EQ(runtime.load_state_topic, "/forklift/mission/load_state");
  EXPECT_EQ(
    runtime.operator_confirmation_service,
    "/forklift/mission/confirm_step");
  EXPECT_EQ(runtime.load_heartbeat_period, std::chrono::milliseconds(125));
  EXPECT_EQ(
    runtime.snapshot_path,
    "/home/jetson/forklift_ws_v2/runtime/mission_snapshot.yaml");
}

TEST(MissionRuntimeConfig, RejectsAnyUnreviewedBusinessCycle)
{
  auto config = tjy_forklift_config::parse_mission_configuration_file(
    TJY_MISSION_CONFIG_PATH);
  config.cycle[2] = 3;
  EXPECT_THROW(
    static_cast<void>(mission::make_mission_plan(config)),
    std::invalid_argument);
}

TEST(MissionRuntimeConfig, RejectsInvalidLeaseOrHiddenSnapshotPath)
{
  auto vehicle = tjy_forklift_config::parse_vehicle_configuration_file(
    TJY_VEHICLE_CONFIG_PATH);
  auto config = tjy_forklift_config::parse_mission_configuration_file(
    TJY_MISSION_CONFIG_PATH);
  vehicle.can.intent_timeout_s = 0.0;
  EXPECT_THROW(
    static_cast<void>(mission::make_mission_runtime_config(vehicle, config)),
    std::invalid_argument);

  vehicle = tjy_forklift_config::parse_vehicle_configuration_file(
    TJY_VEHICLE_CONFIG_PATH);
  config.runtime.snapshot_path = "relative/hidden.yaml";
  EXPECT_THROW(
    static_cast<void>(mission::make_mission_runtime_config(vehicle, config)),
    std::invalid_argument);
}
