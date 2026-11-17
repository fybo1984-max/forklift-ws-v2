#include <algorithm>
#include <filesystem>
#include <fstream>

#include <unistd.h>

#include <gtest/gtest.h>

#include "tjy_forklift_bringup/production_preflight.hpp"
#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_sensors/sensor_config.hpp"
#include "tjy_forklift_mission/mission_runtime_config.hpp"
#include "tjy_forklift_mission/mission_snapshot_store.hpp"

namespace bringup = tjy_forklift_bringup;

namespace
{

std::filesystem::path owner_state_path()
{
  return std::filesystem::temp_directory_path() /
         ("tjy_minimal_owner_" + std::to_string(::getpid()));
}

bringup::LiveTestEnvelopeRecord attended_record()
{
  bringup::LiveTestEnvelopeRecord output;
  output.scope = bringup::LiveTestScope::kProduction;
  output.explicitly_approved = true;
  output.single_writer_verified = true;
  output.operator_attending_estop = true;
  output.rollback_point_recorded = true;
  output.revision = 1U;
  return output;
}

}  // namespace

TEST(MinimalPreflight, LegacyLoadedGeometrySeedIsVersionBoundAndValidatedBeforeCan)
{
  auto runtime = tjy_forklift_config::load_runtime_configuration(
    TJY_VEHICLE_CONFIG_PATH, TJY_MISSION_CONFIG_PATH);
  const auto sensors = tjy_forklift_sensors::parse_sensor_configuration_file(TJY_SENSOR_CONFIG_PATH);
  const auto directory = owner_state_path().string() + "_carried";
  std::filesystem::create_directory(directory);
  const auto record_path = std::filesystem::path(directory) / "envelope.yaml";
  std::ofstream(record_path) <<
    "schema_version: 2\nscope: production\ntest_id: carried-geometry\n"
    "vehicle_state: supported load reviewed\nrollback_point: hold\n"
    "explicitly_approved: true\nsingle_writer_verified: true\n"
    "operator_attending_estop: true\nrollback_point_recorded: true\nrevision: 1\n"
    "carried_pallet_seed:\n  snapshot_epoch: 21\n  snapshot_revision: 68\n"
    "  insertion_action_token: 10\n  carried_face: [0.325, -0.018, -0.003]\n"
    "  physical_state_confirmed: true\n  evidence_record: reviewed insertion log\n";
  auto envelope = bringup::load_live_test_envelope_record(record_path);
  ASSERT_TRUE(envelope.carried_pallet_seed.has_value());
  runtime.vehicle.can.owner_runtime.authority_epoch_state_path = directory + "/owner";
  runtime.mission.runtime.snapshot_path = directory + "/mission.yaml";
  std::ofstream(runtime.vehicle.can.owner_runtime.authority_epoch_state_path).put('1');
  tjy_forklift_mission::MissionSnapshot saved;
  saved.plan = tjy_forklift_mission::make_mission_plan(runtime.mission);
  saved.current_step = 1U;
  saved.task_epoch = 21U;
  saved.revision = 68U;
  saved.load_state = tjy_forklift_mission::MissionLoadState::kLoaded;
  const tjy_forklift_mission::MissionSnapshotStore store(runtime.mission.runtime.snapshot_path);
  ASSERT_EQ(store.save(saved).status, tjy_forklift_mission::SnapshotSaveStatus::kCommitted);
  EXPECT_TRUE(bringup::evaluate_minimal_navigation_preflight(runtime, sensors, envelope).accepted);
  auto invalid = envelope;
  ++invalid.carried_pallet_seed->snapshot_revision;
  EXPECT_FALSE(bringup::evaluate_minimal_navigation_preflight(runtime, sensors, invalid).accepted);
  invalid = envelope;
  invalid.carried_pallet_seed->carried_face.x += 0.2;
  EXPECT_FALSE(bringup::evaluate_minimal_navigation_preflight(runtime, sensors, invalid).accepted);
  const auto unchanged = store.load();
  ASSERT_TRUE(unchanged.snapshot.has_value());
  EXPECT_EQ(unchanged.snapshot->task_epoch, 21U);
  EXPECT_EQ(unchanged.snapshot->revision, 68U);
  EXPECT_FALSE(unchanged.snapshot->carried_pallet_geometry.has_value());
  std::filesystem::remove_all(directory);
}

TEST(MinimalPreflight, ReviewedPickupRecordAndSnapshotAreCheckedBeforeCan)
{
  auto runtime = tjy_forklift_config::load_runtime_configuration(
    TJY_VEHICLE_CONFIG_PATH, TJY_MISSION_CONFIG_PATH);
  const auto sensors = tjy_forklift_sensors::parse_sensor_configuration_file(TJY_SENSOR_CONFIG_PATH);
  const auto directory = owner_state_path().string() + "_review";
  std::filesystem::create_directory(directory);
  const auto record_path = std::filesystem::path(directory) / "envelope.yaml";
  const std::string record =
    "schema_version: 2\nscope: production\ntest_id: reviewed-pickup\n"
    "vehicle_state: stationary loaded pickup reviewed\nrollback_point: hold\n"
    "explicitly_approved: true\nsingle_writer_verified: true\n"
    "operator_attending_estop: true\nrollback_point_recorded: true\nrevision: 1\n"
    "pickup_retreat_resume:\n  snapshot_epoch: 16\n  snapshot_revision: 62\n"
    "  travel_target_m: 0.88\n"
    "  frame_id: map\n  insertion_action_token: 15\n"
    "  entry_pose: [1.82100487, 8.46384665, 3.097686]\n"
    "  inserted_pose: [2.700156, 8.425220, 3.097686]\n"
    "  carried_face: [0.325, 0.0, 0.0]\n"
    "  observed_fork_height_m: 0.1976\n  physical_state_confirmed: true\n"
    "  evidence_record: recorded measured insertion and successful lift\n";
  std::ofstream(record_path) << record;
  auto envelope = bringup::load_live_test_envelope_record(record_path);
  ASSERT_TRUE(envelope.pickup_retreat_resume.has_value());
  EXPECT_EQ(envelope.pickup_retreat_resume->snapshot_epoch, 16U);
  EXPECT_EQ(envelope.pickup_retreat_resume->path.travel_target_m, 0.88);
  runtime.vehicle.can.owner_runtime.authority_epoch_state_path = directory + "/owner";
  runtime.mission.runtime.snapshot_path = directory + "/mission.yaml";
  std::ofstream(runtime.vehicle.can.owner_runtime.authority_epoch_state_path).put('1');
  tjy_forklift_mission::MissionSnapshot saved;
  saved.plan = tjy_forklift_mission::make_mission_plan(runtime.mission);
  saved.task_epoch = 16U;
  saved.revision = 62U;
  saved.action_progress = 7U;
  saved.state = tjy_forklift_mission::MissionState::kManualReviewHold;
  saved.recovery_boundary = tjy_forklift_mission::RecoveryBoundary::kLiftInProgress;
  saved.load_state = tjy_forklift_mission::MissionLoadState::kLoaded;
  const tjy_forklift_mission::MissionSnapshotStore store(runtime.mission.runtime.snapshot_path);
  ASSERT_EQ(store.save(saved).status, tjy_forklift_mission::SnapshotSaveStatus::kCommitted);
  EXPECT_TRUE(bringup::evaluate_minimal_navigation_preflight(runtime, sensors, envelope).accepted);
  const auto before = store.load().snapshot;
  ASSERT_TRUE(before.has_value());
  EXPECT_EQ(before->task_epoch, 16U);
  EXPECT_EQ(before->revision, 62U);
  ++envelope.pickup_retreat_resume->snapshot_revision;
  EXPECT_FALSE(bringup::evaluate_minimal_navigation_preflight(runtime, sensors, envelope).accepted);
  for (const auto mutation : {"physical", "unknown", "pose"}) {
    auto invalid = record;
    if (std::string(mutation) == "physical") {
      const std::string confirmed = "physical_state_confirmed: true";
      invalid.replace(invalid.find(confirmed), confirmed.size(),
        "physical_state_confirmed: false");
    } else if (std::string(mutation) == "unknown") {
      invalid += "  unsupported_field: true\n";
    } else {
      const std::string valid_pose = "[1.82100487, 8.46384665, 3.097686]";
      invalid.replace(invalid.find(valid_pose), valid_pose.size(), "[.nan, 0, 0]");
    }
    std::ofstream(record_path) << invalid;
    EXPECT_THROW(bringup::load_live_test_envelope_record(record_path), std::exception);
  }
  std::filesystem::remove_all(directory);
}

TEST(MinimalPreflight, IgnoresDeletedCoordinatorAndMissionGates)
{
  auto runtime = tjy_forklift_config::load_runtime_configuration(
    TJY_VEHICLE_CONFIG_PATH, TJY_MISSION_CONFIG_PATH);
  const auto sensors = tjy_forklift_sensors::parse_sensor_configuration_file(
    TJY_SENSOR_CONFIG_PATH);
  const auto state = owner_state_path();
  std::ofstream(state).put('1');
  runtime.vehicle.can.owner_runtime.authority_epoch_state_path = state.string();
  runtime.mission.bringup_runtime.enabled = false;
  runtime.mission.bringup_runtime.diagnostics_field_acceptance_accepted = false;
  runtime.mission.bringup_runtime.docking_field_acceptance_accepted = false;
  runtime.mission.bringup_runtime.mission_field_acceptance_accepted = false;
  runtime.mission.docking_runtime.enabled = false;

  EXPECT_TRUE(bringup::evaluate_minimal_navigation_preflight(
      runtime, sensors, attended_record()).accepted);
  std::filesystem::remove(state);
}

TEST(MinimalPreflight, RejectsMissingNavigation)
{
  auto runtime = tjy_forklift_config::load_runtime_configuration(
    TJY_VEHICLE_CONFIG_PATH, TJY_MISSION_CONFIG_PATH);
  const auto sensors = tjy_forklift_sensors::parse_sensor_configuration_file(
    TJY_SENSOR_CONFIG_PATH);
  const auto state = owner_state_path();
  std::ofstream(state).put('1');
  runtime.vehicle.can.owner_runtime.authority_epoch_state_path = state.string();
  runtime.mission.navigation.field_acceptance_accepted = false;

  const auto result = bringup::evaluate_minimal_navigation_preflight(
    runtime, sensors, attended_record());
  EXPECT_FALSE(result.accepted);
  EXPECT_NE(std::find(result.issues.begin(), result.issues.end(),
      "Nav2导航未启用"), result.issues.end());
  std::filesystem::remove(state);
}

TEST(MinimalPreflight, KeyboardUsesSameOwnerContract)
{
  auto runtime = tjy_forklift_config::load_runtime_configuration(
    TJY_VEHICLE_CONFIG_PATH, TJY_MISSION_CONFIG_PATH);
  const auto state = owner_state_path();
  std::ofstream(state).put('1');
  runtime.vehicle.can.owner_runtime.authority_epoch_state_path = state.string();
  EXPECT_TRUE(bringup::evaluate_keyboard_teleop_preflight(
      runtime, attended_record()).accepted);
  std::filesystem::remove(state);
}

TEST(MinimalPreflight, PartialWithdrawalReviewIsValidatedWithoutChangingStoredSnapshot)
{
  auto runtime = tjy_forklift_config::load_runtime_configuration(
    TJY_VEHICLE_CONFIG_PATH, TJY_MISSION_CONFIG_PATH);
  const auto sensors = tjy_forklift_sensors::parse_sensor_configuration_file(TJY_SENSOR_CONFIG_PATH);
  const auto directory = owner_state_path().string() + "_withdrawal";
  std::filesystem::create_directory(directory);
  const auto record_path = std::filesystem::path(directory) / "envelope.yaml";
  std::ofstream(record_path) <<
    "schema_version: 2\nscope: production\ntest_id: withdrawal-review\n"
    "vehicle_state: pallet grounded and stable, forks partly inserted\nrollback_point: hold\n"
    "explicitly_approved: true\nsingle_writer_verified: true\n"
    "operator_attending_estop: true\nrollback_point_recorded: true\nrevision: 1\n"
    "withdrawal_resume:\n  snapshot_epoch: 33\n  snapshot_revision: 108\n"
    "  travel_target_m: 0.88\n"
    "  completed_m: 0.58\n  current_face: [-0.255, 0.0, 0.0]\n"
    "  observed_fork_height_m: 0.095721\n  pallet_grounded: true\n"
    "  evidence_record: stopped three-source measurement and physical review\n";
  auto envelope = bringup::load_live_test_envelope_record(record_path);
  ASSERT_TRUE(envelope.withdrawal_resume.has_value());
  EXPECT_EQ(envelope.withdrawal_resume->travel_target_m, 0.88);
  runtime.vehicle.can.owner_runtime.authority_epoch_state_path = directory + "/owner";
  runtime.mission.runtime.snapshot_path = directory + "/mission.yaml";
  std::ofstream(runtime.vehicle.can.owner_runtime.authority_epoch_state_path).put('1');
  tjy_forklift_mission::MissionSnapshot saved;
  saved.plan = tjy_forklift_mission::make_mission_plan(runtime.mission);
  saved.current_step = 1U;
  saved.action_progress = 5U;
  saved.task_epoch = 33U;
  saved.revision = 108U;
  saved.state = tjy_forklift_mission::MissionState::kManualReviewHold;
  saved.recovery_boundary = tjy_forklift_mission::RecoveryBoundary::kLiftInProgress;
  saved.load_state = tjy_forklift_mission::MissionLoadState::kLoaded;
  saved.carried_pallet_geometry = tjy_forklift_mission::CarriedPalletGeometry{6U, 0.325, 0.0, 0.0};
  const tjy_forklift_mission::MissionSnapshotStore store(runtime.mission.runtime.snapshot_path);
  ASSERT_EQ(store.save(saved).status, tjy_forklift_mission::SnapshotSaveStatus::kCommitted);
  EXPECT_TRUE(bringup::evaluate_minimal_navigation_preflight(runtime, sensors, envelope).accepted);
  auto invalid = envelope;
  ++invalid.withdrawal_resume->snapshot_revision;
  EXPECT_FALSE(bringup::evaluate_minimal_navigation_preflight(runtime, sensors, invalid).accepted);
  invalid = envelope;
  invalid.withdrawal_resume->current_face.x += 0.1;
  EXPECT_FALSE(bringup::evaluate_minimal_navigation_preflight(runtime, sensors, invalid).accepted);
  invalid = envelope;
  invalid.withdrawal_resume->observed_fork_height_m = 0.2;
  EXPECT_FALSE(bringup::evaluate_minimal_navigation_preflight(runtime, sensors, invalid).accepted);
  const auto unchanged = store.load();
  ASSERT_TRUE(unchanged.snapshot.has_value());
  EXPECT_EQ(unchanged.snapshot->task_epoch, 33U);
  EXPECT_EQ(unchanged.snapshot->revision, 108U);
  EXPECT_EQ(unchanged.snapshot->action_progress, 5U);
  std::filesystem::remove_all(directory);
}
