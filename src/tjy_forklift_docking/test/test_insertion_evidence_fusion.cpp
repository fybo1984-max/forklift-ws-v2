#include <gtest/gtest.h>

#include <chrono>
#include <cmath>

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_docking/insertion_evidence_fusion.hpp"
#include "tjy_forklift_docking/constrained_retreat_executor.hpp"
#include "tjy_forklift_sensors/sensor_config.hpp"

namespace config = tjy_forklift_config;
namespace docking = tjy_forklift_docking;
namespace interfaces = tjy_forklift_interfaces;

namespace
{

using namespace std::chrono_literals;
using Fusion = docking::InsertionEvidenceFusion;

docking::InsertionEvidenceConfig enabled_config()
{
  return {
    true, "base_footprint", "odom", "base_footprint",
    600ms, 500ms, 300ms, 0.88, 0.05, 0.02, 0.30, 0.10,
    // Lease/consistency tests start at contact. Production geometry is tested
    // separately with its real 10 cm pre-contact gap.
    0.017453292519943295, -0.555, 0.0, 0.0, 0.095721, 0.003, -0.555, 512U};
}

interfaces::action::PrecisionDock::Goal goal(
  std::uint64_t epoch = 7U, std::uint64_t token = 11U)
{
  interfaces::action::PrecisionDock::Goal output;
  output.mission_epoch = epoch;
  output.action_token = token;
  output.station_id = "station_1";
  output.target_pose.header.frame_id = "map";
  output.target_pose.pose.orientation.w = 1.0;
  output.maneuver = interfaces::action::PrecisionDock::Goal::MANEUVER_INSERT;
  return output;
}

interfaces::action::PrecisionDock::Goal withdraw_goal(
  std::uint64_t epoch = 7U, std::uint64_t token = 11U)
{
  auto output = goal(epoch, token);
  output.station_id = "station_2";
  output.maneuver = interfaces::action::PrecisionDock::Goal::MANEUVER_WITHDRAW;
  return output;
}

interfaces::msg::BoundPrecisionGeometry geometry(
  std::uint64_t revision, double progress, std::uint64_t epoch = 7U,
  std::uint64_t token = 11U)
{
  interfaces::msg::BoundPrecisionGeometry output;
  output.header.frame_id = "base_footprint";
  output.header.stamp.sec = static_cast<std::int32_t>(revision);
  output.mission_epoch = epoch;
  output.action_token = token;
  output.binding_revision = revision;
  output.source_observation_revision = revision;
  output.longitudinal_error_m = progress;
  output.valid = true;
  return output;
}

interfaces::msg::HardwareFeedback owner(
  std::uint64_t revision, double speed_mps, std::uint64_t owner_epoch = 31U)
{
  interfaces::msg::HardwareFeedback output;
  output.header.frame_id = "base_footprint";
  output.header.stamp.sec = static_cast<std::int32_t>(revision);
  output.authority_ack_valid = true;
  output.accepted_authority = output.AUTHORITY_DOCKING;
  output.accepted_authority_epoch = owner_epoch;
  output.traction_valid = true;
  output.traction_speed_mps = speed_mps;
  output.steering_valid = true;
  output.steering_angle_rad = 0.0;
  output.controller_fault_valid = true;
  output.drive_lift_link_state = output.LINK_ERROR_ACTIVE;
  output.steering_link_state = output.LINK_ERROR_ACTIVE;
  output.feedback_revision = revision;
  output.health_revision = 1U;
  return output;
}

nav_msgs::msg::Odometry odometry(std::uint64_t revision, double progress)
{
  nav_msgs::msg::Odometry output;
  output.header.frame_id = "odom";
  output.header.stamp.sec = static_cast<std::int32_t>(revision);
  output.child_frame_id = "base_footprint";
  output.pose.pose.position.x = -progress;
  output.pose.pose.orientation.w = 1.0;
  return output;
}

interfaces::msg::DockingTransferStatus physical(
  std::uint64_t revision, std::uint64_t epoch = 7U,
  std::uint64_t token = 11U)
{
  interfaces::msg::DockingTransferStatus output;
  output.header.frame_id = "base_footprint";
  output.header.stamp.sec = static_cast<std::int32_t>(revision);
  output.mission_epoch = epoch;
  output.action_token = token;
  output.feedback_revision = revision;
  output.lift_moving_known = true;
  output.lift_moving = false;
  output.feedback_consistent = true;
  return output;
}

interfaces::msg::DockingTransferStatus loaded_drop_physical(
  std::uint64_t revision, std::uint64_t epoch = 7U,
  std::uint64_t token = 11U)
{
  auto output = physical(revision, epoch, token);
  output.fork_contact_known = true;
  output.fork_contact = true;
  output.fork_inserted_known = true;
  output.fork_inserted = true;
  output.insertion_irreversible_known = true;
  output.insertion_irreversible = true;
  output.target_height_reached_known = true;
  output.target_height_reached = true;
  return output;
}

void establish_baseline(Fusion & fusion, Fusion::TimePoint now)
{
  ASSERT_TRUE(fusion.observe_geometry(geometry(1U, 0.0), now + 1ms));
  ASSERT_TRUE(fusion.observe_owner_feedback(owner(1U, -0.08), now + 2ms));
  ASSERT_TRUE(fusion.observe_control_odometry(odometry(1U, 0.0), now + 3ms));
  ASSERT_TRUE(fusion.observe_owner_physical(physical(1U), now + 4ms));
}

void establish_withdraw_baseline(Fusion & fusion, Fusion::TimePoint now)
{
  ASSERT_TRUE(fusion.observe_geometry(geometry(1U, 0.0), now + 1ms));
  ASSERT_TRUE(fusion.observe_owner_feedback(owner(1U, 0.08), now + 2ms));
  ASSERT_TRUE(fusion.observe_control_odometry(odometry(1U, 0.0), now + 3ms));
  // 实车CAN不提供接触/插入位；父任务事实由bind_goal显式传入。
  ASSERT_TRUE(fusion.observe_owner_physical(physical(1U), now + 4ms));
}

}  // namespace

TEST(InsertionEvidenceFusion, ExplicitlyDisabledConfigurationStaysLocked)
{
  const auto vehicle = config::parse_vehicle_configuration_file(TJY_VEHICLE_CONFIG_PATH);
  auto mission = config::parse_mission_configuration_file(TJY_MISSION_CONFIG_PATH);
  mission.docking_runtime.insertion_evidence.enabled = false;
  const auto sensors = tjy_forklift_sensors::parse_sensor_configuration_file(
    TJY_SENSOR_CONFIG_PATH);
  const auto policy = docking::make_insertion_evidence_config(vehicle, mission, sensors);
  EXPECT_FALSE(mission.docking_runtime.insertion_evidence.enabled);
  EXPECT_FALSE(policy.enabled);
  EXPECT_DOUBLE_EQ(policy.nominal_depth_m, 0.88);
  EXPECT_DOUBLE_EQ(policy.consistency_tolerance_m, 0.05);
  EXPECT_DOUBLE_EQ(policy.visual_handoff_depth_m, 0.30);
  EXPECT_DOUBLE_EQ(policy.irreversible_depth_m, 0.10);

  Fusion fusion(policy);
  const auto now = Fusion::TimePoint(1s);
  EXPECT_FALSE(fusion.set_lifecycle_active(true, now));
  EXPECT_FALSE(fusion.bind_goal(goal(), 31U, false, now));
  EXPECT_EQ(fusion.snapshot().state, docking::InsertionEvidenceState::kDisabled);
}

TEST(InsertionEvidenceFusion, ProductionDepthExcludesMeasuredPrecontactGap)
{
  auto policy = enabled_config();
  policy.fork_tip_x_m = -0.455;
  for (const double initial_error : {-0.005, 0.0, 0.005}) {
    Fusion fusion(policy);
    const auto start = Fusion::TimePoint(10s);
    ASSERT_TRUE(fusion.set_lifecycle_active(true, start));
    ASSERT_TRUE(fusion.bind_goal(goal(), 31U, false, start + 1ms));
    ASSERT_TRUE(fusion.observe_geometry(geometry(1U, initial_error), start + 11ms));
    ASSERT_TRUE(fusion.observe_owner_feedback(owner(1U, -0.08), start + 12ms));
    ASSERT_TRUE(fusion.observe_control_odometry(odometry(1U, 0.0), start + 13ms));
    ASSERT_TRUE(fusion.observe_owner_physical(physical(1U), start + 14ms));
    auto time = start + 14ms;
    bool completed = false;
    for (std::uint64_t index = 1U; index <= 50U; ++index) {
      time += 250ms;
      const double travel = static_cast<double>(index) * 0.02;
      ASSERT_TRUE(fusion.observe_geometry(geometry(index + 1U, initial_error + travel), time));
      ASSERT_TRUE(fusion.observe_owner_feedback(owner(index + 1U, -0.08), time + 1ms));
      ASSERT_TRUE(fusion.observe_control_odometry(odometry(index + 1U, travel), time + 2ms));
      if (travel <= policy.nominal_depth_m + 1e-9) {
        EXPECT_NE(fusion.snapshot().state, docking::InsertionEvidenceState::kComplete);
      }
      if (fusion.snapshot().state == docking::InsertionEvidenceState::kComplete) {
        const double penetration = policy.desired_face_x_m + initial_error + travel -
          policy.fork_tip_x_m;
        EXPECT_GE(penetration + 1e-9, policy.nominal_depth_m);
        EXPECT_LT(penetration, policy.nominal_depth_m + policy.consistency_tolerance_m);
        completed = true;
        break;
      }
      ASSERT_TRUE(fusion.observe_owner_physical(physical(index + 1U), time + 3ms));
    }
    EXPECT_TRUE(completed);
    ASSERT_TRUE(fusion.observe_owner_feedback(owner(1000U, 0.0), time + 10ms));
    const auto path = fusion.completed_insertion_path(time + 11ms);
    ASSERT_TRUE(path.has_value());
    ASSERT_TRUE(path->travel_target_m.has_value());
    EXPECT_NEAR(*path->travel_target_m,
      policy.fork_tip_x_m + policy.nominal_depth_m - policy.desired_face_x_m - initial_error,
      1e-9);
    const auto vehicle = config::parse_vehicle_configuration_file(TJY_VEHICLE_CONFIG_PATH);
    const auto mission = config::parse_mission_configuration_file(TJY_MISSION_CONFIG_PATH);
    const auto profile = docking::make_docking_task_profile(
      vehicle, mission, 0U, docking::TransferMode::kPickup, 1U);
    geometry_msgs::msg::TransformStamped transform;
    transform.header.frame_id = mission.frame_id;
    transform.child_frame_id = mission.localization.odom_frame;
    transform.transform.translation.x = profile.reviewed_alignment_pose.x_m;
    transform.transform.translation.y = profile.reviewed_alignment_pose.y_m;
    transform.transform.rotation.z = std::sin(profile.nominal_dock_pose.yaw_rad / 2.0);
    transform.transform.rotation.w = std::cos(profile.nominal_dock_pose.yaw_rad / 2.0);
    const auto observed = docking::make_observed_retreat_segment(*path, transform, mission.frame_id);
    ASSERT_TRUE(observed.has_value());
    EXPECT_EQ(observed->travel_target_m, path->travel_target_m);
    const auto clear = docking::make_retreat_clear_goal(profile,
      {docking::DockingPhase::kRetreatClear, docking::DockingAction::kRetreatClear,
        7U, 1U, 13U, true, false}, vehicle, mission);
    docking::ConstrainedRetreatExecutor retreat(vehicle, mission);
    ASSERT_TRUE(retreat.activate(time + 12ms));
    EXPECT_TRUE(retreat.start(profile, clear, 40U, time + 13ms, observed));
  }
}

TEST(InsertionEvidenceFusion, KeepsUnknownBitsUntilThreeSignedDistancesComplete)
{
  Fusion fusion(enabled_config());
  const auto start = Fusion::TimePoint(10s);
  ASSERT_TRUE(fusion.set_lifecycle_active(true, start));
  ASSERT_TRUE(fusion.bind_goal(goal(), 31U, false, start + 1ms));
  establish_baseline(fusion, start + 10ms);
  ASSERT_EQ(fusion.snapshot().state, docking::InsertionEvidenceState::kTracking);
  ASSERT_TRUE(fusion.snapshot().transfer_status.has_value());
  EXPECT_FALSE(fusion.snapshot().transfer_status->fork_contact_known);
  EXPECT_FALSE(fusion.snapshot().transfer_status->fork_inserted_known);
  EXPECT_TRUE(fusion.snapshot().transfer_status->insertion_irreversible_known);
  EXPECT_FALSE(fusion.snapshot().transfer_status->insertion_irreversible);

  auto time = start + 14ms;
  for (std::uint64_t index = 1U; index <= 44U; ++index) {
    time += 250ms;
    const double progress = static_cast<double>(index) * 0.02;
    ASSERT_TRUE(fusion.observe_geometry(geometry(index + 1U, progress), time))
      << index << ": " << fusion.snapshot().detail;
    ASSERT_TRUE(fusion.observe_owner_feedback(owner(index + 1U, -0.08), time + 1ms))
      << index << ": " << fusion.snapshot().detail;
    ASSERT_TRUE(fusion.observe_control_odometry(
        odometry(index + 1U, progress), time + 2ms))
      << index << ": " << fusion.snapshot().detail;
    if (index < 44U) {
      ASSERT_TRUE(fusion.observe_owner_physical(physical(index + 1U), time + 3ms))
        << index << ": " << fusion.snapshot().detail;
    }
  }

  const auto completed = fusion.snapshot();
  EXPECT_EQ(completed.state, docking::InsertionEvidenceState::kComplete);
  EXPECT_NEAR(completed.vision_progress_m, 0.30, 1e-9);
  EXPECT_NEAR(completed.traction_progress_m, 0.88, 1e-3);
  EXPECT_NEAR(completed.odometry_progress_m, 0.88, 1e-9);
  ASSERT_TRUE(completed.transfer_status.has_value());
  EXPECT_TRUE(completed.transfer_status->fork_contact_known);
  EXPECT_TRUE(completed.transfer_status->fork_contact);
  EXPECT_TRUE(completed.transfer_status->fork_inserted_known);
  EXPECT_TRUE(completed.transfer_status->fork_inserted);
  EXPECT_TRUE(completed.transfer_status->insertion_irreversible_known);
  EXPECT_TRUE(completed.transfer_status->insertion_irreversible);
  EXPECT_EQ(completed.transfer_status->mission_epoch, 7U);
  EXPECT_EQ(completed.transfer_status->action_token, 11U);
  EXPECT_FALSE(completed.process_should_exit);
}

TEST(InsertionEvidenceFusion, RemainingTravelRequiresFreshConsistentEvidence)
{
  Fusion fusion(enabled_config());
  const auto start = Fusion::TimePoint(10s);
  ASSERT_TRUE(fusion.set_lifecycle_active(true, start));
  ASSERT_TRUE(fusion.bind_goal(goal(), 31U, false, start + 1ms));
  EXPECT_FALSE(fusion.remaining_travel_m(start + 2ms).has_value());
  establish_baseline(fusion, start + 10ms);
  const auto initial = fusion.remaining_travel_m(start + 15ms);
  ASSERT_TRUE(initial.has_value());
  EXPECT_NEAR(*initial, 0.88, 1e-9);
  const auto time = start + 264ms;
  ASSERT_TRUE(fusion.observe_geometry(geometry(2U, 0.02), time));
  ASSERT_TRUE(fusion.observe_owner_feedback(owner(2U, -0.08), time + 1ms));
  ASSERT_TRUE(fusion.observe_control_odometry(odometry(2U, 0.02), time + 2ms));
  ASSERT_TRUE(fusion.observe_owner_physical(physical(2U), time + 3ms));
  const auto remaining = fusion.remaining_travel_m(time + 4ms);
  ASSERT_TRUE(remaining.has_value());
  EXPECT_NEAR(*remaining, 0.86, 1e-3);
  EXPECT_FALSE(fusion.remaining_travel_m(time + 1s).has_value());
}

TEST(InsertionEvidenceFusion, WithdrawKeepsLoadedFactsUntilThreeReverseDistancesComplete)
{
  Fusion fusion(enabled_config());
  const auto start = Fusion::TimePoint(15s);
  ASSERT_TRUE(fusion.set_lifecycle_active(true, start));
  EXPECT_FALSE(fusion.bind_goal(withdraw_goal(), 31U, false, start + 1ms));
  ASSERT_TRUE(fusion.bind_goal(withdraw_goal(), 31U, true, start + 1ms));
  establish_withdraw_baseline(fusion, start + 10ms);

  auto tracking = fusion.snapshot();
  ASSERT_EQ(tracking.state, docking::InsertionEvidenceState::kTracking);
  ASSERT_TRUE(tracking.transfer_status.has_value());
  EXPECT_TRUE(tracking.transfer_status->fork_contact_known);
  EXPECT_TRUE(tracking.transfer_status->fork_contact);
  EXPECT_TRUE(tracking.transfer_status->fork_inserted_known);
  EXPECT_TRUE(tracking.transfer_status->fork_inserted);

  auto time = start + 14ms;
  for (std::uint64_t index = 1U; index <= 44U; ++index) {
    time += 250ms;
    const double progress = static_cast<double>(index) * 0.02;
    ASSERT_TRUE(fusion.observe_geometry(geometry(index + 1U, -progress), time))
      << index << ": " << fusion.snapshot().detail;
    ASSERT_TRUE(fusion.observe_owner_feedback(owner(index + 1U, 0.08), time + 1ms))
      << index << ": " << fusion.snapshot().detail;
    ASSERT_TRUE(fusion.observe_control_odometry(
        odometry(index + 1U, -progress), time + 2ms))
      << index << ": " << fusion.snapshot().detail;
    if (index < 44U) {
      ASSERT_TRUE(fusion.observe_owner_physical(
          loaded_drop_physical(index + 1U), time + 3ms))
        << index << ": " << fusion.snapshot().detail;
    }
  }

  const auto completed = fusion.snapshot();
  EXPECT_EQ(completed.state, docking::InsertionEvidenceState::kComplete);
  EXPECT_NEAR(completed.vision_progress_m, 0.30, 1e-9);
  EXPECT_NEAR(completed.traction_progress_m, 0.88, 1e-3);
  EXPECT_NEAR(completed.odometry_progress_m, 0.88, 1e-9);
  ASSERT_TRUE(completed.transfer_status.has_value());
  EXPECT_TRUE(completed.transfer_status->fork_contact_known);
  EXPECT_FALSE(completed.transfer_status->fork_contact);
  EXPECT_TRUE(completed.transfer_status->fork_inserted_known);
  EXPECT_FALSE(completed.transfer_status->fork_inserted);
  EXPECT_TRUE(completed.transfer_status->target_height_reached_known);
  EXPECT_TRUE(completed.transfer_status->target_height_reached);
  EXPECT_TRUE(completed.transfer_status->insertion_irreversible_known);
  EXPECT_TRUE(completed.transfer_status->insertion_irreversible);
  EXPECT_FALSE(completed.process_should_exit);
}

TEST(InsertionEvidenceFusion, StationThreeUsesTheSameReviewedWithdrawEvidencePath)
{
  Fusion fusion(enabled_config());
  const auto start = Fusion::TimePoint(17s);
  auto station_three = withdraw_goal();
  station_three.station_id = "station_3";

  ASSERT_TRUE(fusion.set_lifecycle_active(true, start));
  EXPECT_TRUE(fusion.bind_goal(station_three, 31U, true, start + 1ms));
  EXPECT_TRUE(fusion.snapshot().irreversible_region_entered);
  EXPECT_EQ(fusion.snapshot().state, docking::InsertionEvidenceState::kAwaitingSources);
}

TEST(InsertionEvidenceFusion, WithdrawalLeaseGapParksAndFreshConsistentFramesResumeSameAction)
{
  Fusion reversed(enabled_config());
  const auto start = Fusion::TimePoint(18s);
  ASSERT_TRUE(reversed.set_lifecycle_active(true, start));
  ASSERT_TRUE(reversed.bind_goal(withdraw_goal(), 31U, true, start + 1ms));
  establish_withdraw_baseline(reversed, start + 10ms);

  EXPECT_FALSE(reversed.observe_geometry(geometry(2U, 0.03), start + 20ms));
  const auto reverse_hold = reversed.snapshot();
  EXPECT_EQ(reverse_hold.state, docking::InsertionEvidenceState::kOperationalHold);
  ASSERT_TRUE(reverse_hold.transfer_status.has_value());
  EXPECT_TRUE(reverse_hold.transfer_status->fork_contact);
  EXPECT_TRUE(reverse_hold.transfer_status->fork_inserted);
  EXPECT_TRUE(reverse_hold.task_preserved);
  EXPECT_FALSE(reverse_hold.process_should_exit);

  Fusion expired(enabled_config());
  ASSERT_TRUE(expired.set_lifecycle_active(true, start));
  ASSERT_TRUE(expired.bind_goal(withdraw_goal(), 31U, true, start + 1ms));
  establish_withdraw_baseline(expired, start + 10ms);
  const auto stale_hold = expired.tick(start + 615ms);
  EXPECT_EQ(stale_hold.state, docking::InsertionEvidenceState::kOperationalHold);
  ASSERT_TRUE(stale_hold.transfer_status.has_value());
  EXPECT_TRUE(stale_hold.transfer_status->fork_contact);
  EXPECT_TRUE(stale_hold.transfer_status->fork_inserted);
  EXPECT_FALSE(stale_hold.process_should_exit);

  // 车辆尚未抽叉时首帧延迟可以恢复，不应变成人工永久锁。
  ASSERT_TRUE(expired.observe_geometry(geometry(2U, 0.0), start + 620ms));
  ASSERT_TRUE(expired.observe_owner_feedback(owner(2U, 0.0), start + 621ms));
  ASSERT_TRUE(expired.observe_control_odometry(odometry(2U, 0.0), start + 622ms));
  ASSERT_TRUE(expired.observe_owner_physical(physical(2U), start + 623ms));
  EXPECT_EQ(expired.snapshot().state, docking::InsertionEvidenceState::kTracking);

  Fusion jitter(enabled_config());
  ASSERT_TRUE(jitter.set_lifecycle_active(true, start));
  ASSERT_TRUE(jitter.bind_goal(withdraw_goal(), 31U, true, start + 1ms));
  establish_withdraw_baseline(jitter, start + 10ms);
  ASSERT_TRUE(jitter.observe_geometry(geometry(2U, -0.01), start + 100ms));
  ASSERT_TRUE(jitter.observe_owner_feedback(owner(2U, 0.0), start + 101ms));
  ASSERT_TRUE(jitter.observe_control_odometry(odometry(2U, -0.01), start + 102ms));
  ASSERT_TRUE(jitter.observe_owner_physical(physical(2U), start + 103ms));
  EXPECT_EQ(
    jitter.tick(start + 705ms).state,
    docking::InsertionEvidenceState::kOperationalHold);

  Fusion moved(enabled_config());
  ASSERT_TRUE(moved.set_lifecycle_active(true, start));
  ASSERT_TRUE(moved.bind_goal(withdraw_goal(), 31U, true, start + 1ms));
  establish_withdraw_baseline(moved, start + 10ms);
  ASSERT_TRUE(moved.observe_geometry(geometry(2U, -0.02), start + 100ms));
  ASSERT_TRUE(moved.observe_owner_feedback(owner(2U, 0.08), start + 101ms));
  ASSERT_TRUE(moved.observe_control_odometry(odometry(2U, -0.02), start + 102ms));
  ASSERT_TRUE(moved.observe_owner_physical(physical(2U), start + 103ms));
  const auto moved_stale = moved.tick(start + 705ms);
  EXPECT_EQ(moved_stale.state, docking::InsertionEvidenceState::kOperationalHold);
  EXPECT_TRUE(moved_stale.task_preserved);
  EXPECT_FALSE(moved_stale.process_should_exit);

  ASSERT_TRUE(moved.observe_geometry(geometry(3U, -0.02), start + 710ms));
  // 第一张Owner新鲜帧只重建超时后的积分时基；车辆保持PARK，不补算未知间隔。
  EXPECT_FALSE(moved.observe_owner_feedback(owner(3U, 0.0), start + 711ms));
  ASSERT_TRUE(moved.observe_control_odometry(odometry(3U, -0.02), start + 712ms));
  ASSERT_TRUE(moved.observe_owner_physical(physical(3U), start + 713ms));
  ASSERT_TRUE(moved.observe_owner_feedback(owner(4U, 0.0), start + 714ms));
  EXPECT_EQ(moved.snapshot().state, docking::InsertionEvidenceState::kTracking);
}

TEST(InsertionEvidenceFusion, PostBoundaryInsertLeaseGapResumesWithoutReplayingTravel)
{
  Fusion fusion(enabled_config());
  const auto start = Fusion::TimePoint(19s);
  ASSERT_TRUE(fusion.set_lifecycle_active(true, start));
  ASSERT_TRUE(fusion.bind_goal(goal(), 31U, false, start + 1ms));
  establish_baseline(fusion, start + 10ms);

  for (std::uint64_t index = 1U; index <= 3U; ++index) {
    const double progress = 0.0216 + 0.04 * static_cast<double>(index - 1U);
    const auto time = start + 12ms + std::chrono::milliseconds(index * 40U);
    ASSERT_TRUE(fusion.observe_geometry(geometry(index + 1U, progress), time));
    ASSERT_TRUE(fusion.observe_owner_feedback(owner(index + 1U, -1.0), time + 1ms));
    ASSERT_TRUE(fusion.observe_control_odometry(
      odometry(index + 1U, progress), time + 2ms));
    ASSERT_TRUE(fusion.observe_owner_physical(physical(index + 1U), time + 3ms));
  }
  ASSERT_TRUE(fusion.snapshot().irreversible_region_entered);

  auto unavailable = physical(4U);
  unavailable.source_unavailable = true;
  unavailable.feedback_consistent = false;
  unavailable.lift_moving_known = false;
  EXPECT_FALSE(fusion.observe_owner_physical(unavailable, start + 140ms));
  EXPECT_EQ(fusion.snapshot().state, docking::InsertionEvidenceState::kOperationalHold);
  EXPECT_NEAR(fusion.snapshot().traction_progress_m, 0.1016, 1e-3);
  ASSERT_TRUE(fusion.observe_control_odometry(odometry(5U, 0.1016), start + 141ms));
  EXPECT_NE(fusion.snapshot().state, docking::InsertionEvidenceState::kTracking);

  const auto held = fusion.tick(start + 705ms);
  EXPECT_EQ(held.state, docking::InsertionEvidenceState::kOperationalHold);
  EXPECT_TRUE(held.irreversible_region_entered);
  EXPECT_TRUE(held.task_preserved);

  ASSERT_TRUE(fusion.observe_geometry(geometry(5U, 0.1016), start + 710ms));
  EXPECT_FALSE(fusion.observe_owner_feedback(owner(5U, 0.0), start + 711ms));
  ASSERT_TRUE(fusion.observe_control_odometry(odometry(6U, 0.1016), start + 712ms));
  ASSERT_TRUE(fusion.observe_owner_physical(physical(5U), start + 713ms));
  ASSERT_TRUE(fusion.observe_owner_feedback(owner(6U, 0.0), start + 714ms));
  EXPECT_EQ(fusion.snapshot().state, docking::InsertionEvidenceState::kTracking);
  EXPECT_NEAR(fusion.snapshot().traction_progress_m, 0.1016, 1.0e-3);
  EXPECT_NEAR(fusion.snapshot().odometry_progress_m, 0.1016, 1.0e-9);
}

TEST(InsertionEvidenceFusion, QueuedFramesAndOccludedVisionDoNotPoisonBoundAction)
{
  Fusion fusion(enabled_config());
  const auto start = Fusion::TimePoint(19s);
  ASSERT_TRUE(fusion.set_lifecycle_active(true, start));
  ASSERT_TRUE(fusion.bind_goal(goal(), 31U, false, start + 1ms));
  establish_baseline(fusion, start + 10ms);

  for (std::uint64_t index = 1U; index <= 8U; ++index) {
    const auto time = start + 12ms + std::chrono::milliseconds(index * 40U);
    const double progress = 0.0216 + 0.04 * static_cast<double>(index - 1U);
    ASSERT_TRUE(fusion.observe_geometry(geometry(index + 1U, progress), time));
    ASSERT_TRUE(fusion.observe_owner_feedback(owner(index + 1U, -1.0), time + 1ms));
    ASSERT_TRUE(fusion.observe_control_odometry(
      odometry(index + 1U, progress), time + 2ms));
    ASSERT_TRUE(fusion.observe_owner_physical(physical(index + 1U), time + 3ms));
  }
  ASSERT_EQ(fusion.snapshot().state, docking::InsertionEvidenceState::kTracking);

  // 视觉交接后该帧只做身份核对，内容和序号不再参与行程证据。
  EXPECT_TRUE(fusion.observe_geometry(geometry(2U, 0.10), start + 335ms));
  EXPECT_FALSE(fusion.observe_owner_feedback(owner(2U, -1.0), start + 336ms));
  EXPECT_FALSE(fusion.observe_control_odometry(odometry(2U, 0.10), start + 337ms));
  auto occluded = geometry(10U, 100.0);
  occluded.valid = false;
  EXPECT_TRUE(fusion.observe_geometry(occluded, start + 338ms));
  EXPECT_EQ(fusion.snapshot().state, docking::InsertionEvidenceState::kTracking);
}

TEST(InsertionEvidenceFusion, PreBoundaryExpiryParksAndCanRecover)
{
  Fusion fusion(enabled_config());
  const auto start = Fusion::TimePoint(20s);
  ASSERT_TRUE(fusion.set_lifecycle_active(true, start));
  ASSERT_TRUE(fusion.bind_goal(goal(), 31U, false, start + 1ms));
  establish_baseline(fusion, start + 10ms);

  const auto held = fusion.tick(start + 315ms);
  EXPECT_EQ(held.state, docking::InsertionEvidenceState::kOperationalHold);
  EXPECT_FALSE(held.irreversible_region_entered);
  EXPECT_FALSE(held.transfer_status.has_value());
  EXPECT_TRUE(held.task_preserved);
  EXPECT_FALSE(held.process_should_exit);

  ASSERT_TRUE(fusion.observe_geometry(geometry(2U, 0.0), start + 320ms));
  ASSERT_TRUE(fusion.observe_owner_feedback(owner(2U, 0.0), start + 321ms));
  ASSERT_TRUE(fusion.observe_control_odometry(odometry(2U, 0.0), start + 322ms));
  ASSERT_TRUE(fusion.observe_owner_physical(physical(2U), start + 323ms));
  EXPECT_EQ(fusion.snapshot().state, docking::InsertionEvidenceState::kTracking);
}

TEST(InsertionEvidenceFusion, PostBoundaryDisagreementLatchesManualReview)
{
  Fusion fusion(enabled_config());
  const auto start = Fusion::TimePoint(30s);
  ASSERT_TRUE(fusion.set_lifecycle_active(true, start));
  ASSERT_TRUE(fusion.bind_goal(goal(), 31U, false, start + 1ms));
  establish_baseline(fusion, start + 10ms);

  for (std::uint64_t index = 1U; index <= 3U; ++index) {
    const double progress = 0.0216 + 0.04 * static_cast<double>(index - 1U);
    const auto offset = std::chrono::milliseconds(
      static_cast<std::int64_t>(index) * 40);
    const auto time = start + 12ms + offset;
    ASSERT_TRUE(fusion.observe_geometry(geometry(index + 1U, progress), time))
      << index << ": " << fusion.snapshot().detail;
    ASSERT_TRUE(fusion.observe_owner_feedback(owner(index + 1U, -1.0), time + 1ms));
    ASSERT_TRUE(fusion.observe_control_odometry(
        odometry(index + 1U, progress), time + 2ms));
    ASSERT_TRUE(fusion.observe_owner_physical(physical(index + 1U), time + 3ms));
  }
  ASSERT_TRUE(fusion.snapshot().irreversible_region_entered);

  EXPECT_FALSE(fusion.observe_geometry(geometry(5U, 0.30), start + 140ms));
  EXPECT_EQ(fusion.snapshot().state, docking::InsertionEvidenceState::kManualReviewHold);
  ASSERT_TRUE(fusion.snapshot().transfer_status.has_value());
  EXPECT_TRUE(fusion.snapshot().transfer_status->insertion_irreversible_known);
  EXPECT_TRUE(fusion.snapshot().transfer_status->insertion_irreversible);
  EXPECT_FALSE(fusion.snapshot().transfer_status->fork_contact_known);
  EXPECT_FALSE(fusion.snapshot().transfer_status->fork_inserted_known);
  EXPECT_TRUE(fusion.snapshot().transfer_status->feedback_consistent);
  EXPECT_TRUE(fusion.snapshot().task_preserved);
  EXPECT_FALSE(fusion.snapshot().process_should_exit);
}

TEST(InsertionEvidenceFusion, FirstBoundaryCrossingPublishesMarkerBeforeDisagreementHold)
{
  Fusion fusion(enabled_config());
  const auto start = Fusion::TimePoint(35s);
  ASSERT_TRUE(fusion.set_lifecycle_active(true, start));
  ASSERT_TRUE(fusion.bind_goal(goal(), 31U, false, start + 1ms));
  establish_baseline(fusion, start + 10ms);

  // D435i先观测到跨越10 cm，而另外两源仍在零位：同一周期既形成不可重放
  // 事实又触发三源不一致。标记必须保留并先于人工复核结果向父层发布。
  EXPECT_FALSE(fusion.observe_geometry(geometry(2U, 0.12), start + 20ms));
  const auto held = fusion.snapshot();
  EXPECT_EQ(held.state, docking::InsertionEvidenceState::kManualReviewHold);
  EXPECT_TRUE(held.irreversible_region_entered);
  ASSERT_TRUE(held.transfer_status.has_value());
  EXPECT_EQ(held.transfer_status->mission_epoch, 7U);
  EXPECT_EQ(held.transfer_status->action_token, 11U);
  EXPECT_NE(held.transfer_status->feedback_revision, 0U);
  EXPECT_TRUE(held.transfer_status->insertion_irreversible_known);
  EXPECT_TRUE(held.transfer_status->insertion_irreversible);
  EXPECT_FALSE(held.transfer_status->fork_contact_known);
  EXPECT_FALSE(held.transfer_status->fork_inserted_known);
  EXPECT_TRUE(held.transfer_status->feedback_consistent);
  EXPECT_FALSE(held.process_should_exit);
}

TEST(InsertionEvidenceFusion, IdentityContradictionAndPostBoundaryReverseRequireReview)
{
  const auto start = Fusion::TimePoint(40s);
  Fusion wrong_identity(enabled_config());
  ASSERT_TRUE(wrong_identity.set_lifecycle_active(true, start));
  ASSERT_TRUE(wrong_identity.bind_goal(goal(), 31U, false, start + 1ms));
  EXPECT_FALSE(wrong_identity.observe_geometry(
      geometry(1U, 0.0, 8U, 11U), start + 2ms));
  EXPECT_EQ(
    wrong_identity.snapshot().state,
    docking::InsertionEvidenceState::kManualReviewHold);

  Fusion reversed(enabled_config());
  ASSERT_TRUE(reversed.set_lifecycle_active(true, start));
  ASSERT_TRUE(reversed.bind_goal(goal(), 31U, false, start + 1ms));
  establish_baseline(reversed, start + 10ms);
  for (std::uint64_t index = 1U; index <= 3U; ++index) {
    const double progress = 0.0216 + 0.04 * static_cast<double>(index - 1U);
    const auto offset = std::chrono::milliseconds(
      static_cast<std::int64_t>(index) * 40);
    const auto time = start + 12ms + offset;
    ASSERT_TRUE(reversed.observe_geometry(geometry(index + 1U, progress), time))
      << index << ": " << reversed.snapshot().detail;
    ASSERT_TRUE(reversed.observe_owner_feedback(owner(index + 1U, -1.0), time + 1ms));
    ASSERT_TRUE(reversed.observe_control_odometry(
        odometry(index + 1U, progress), time + 2ms));
    ASSERT_TRUE(reversed.observe_owner_physical(physical(index + 1U), time + 3ms));
  }
  EXPECT_FALSE(reversed.observe_control_odometry(
      odometry(5U, 0.06), start + 160ms));
  EXPECT_EQ(reversed.snapshot().state, docking::InsertionEvidenceState::kManualReviewHold);
}

namespace
{
Fusion::TimePoint complete_measured_insert(Fusion & fusion)
{
  const auto start = Fusion::TimePoint(50s);
  EXPECT_TRUE(fusion.set_lifecycle_active(true, start));
  EXPECT_TRUE(fusion.bind_goal(goal(), 31U, false, start + 1ms));
  establish_baseline(fusion, start + 10ms);
  auto time = start + 14ms;
  for (std::uint64_t i = 1; i <= 44; ++i) {
    time += 250ms;
    const double progress = i * 0.02;
    EXPECT_TRUE(fusion.observe_geometry(geometry(i + 1, progress), time));
    EXPECT_TRUE(fusion.observe_owner_feedback(owner(i + 1, -0.08), time + 1ms));
    EXPECT_TRUE(fusion.observe_control_odometry(odometry(i + 1, progress), time + 2ms));
    if (i < 44) {EXPECT_TRUE(fusion.observe_owner_physical(physical(i + 1), time + 3ms));}
  }
  EXPECT_EQ(fusion.snapshot().state, docking::InsertionEvidenceState::kComplete);
  EXPECT_FALSE(fusion.release_goal(7U, 11U, time + 3ms));
  EXPECT_TRUE(fusion.observe_owner_feedback(owner(46U, 0.0), time + 3ms));
  EXPECT_TRUE(fusion.observe_control_odometry(odometry(46U, 0.88), time + 3ms));
  EXPECT_TRUE(fusion.observe_owner_physical(physical(46U), time + 3ms));
  return time + 4ms;
}
interfaces::msg::HardwareFeedback lowered_owner(std::uint64_t rev, double speed = 0.0)
{
  auto sample = owner(rev, speed, 32U);
  sample.fork_height_valid = true;
  sample.fork_height_m = enabled_config().drop_height_m;
  return sample;
}
}

TEST(InsertionEvidenceFusion, ReviewedCarriedTargetStillRequiresFreshLoweredWithdrawalBaselines)
{
  for (const auto withdrawal_epoch : {8U, 9U}) {
    Fusion fusion(enabled_config());
    const auto time = Fusion::TimePoint(10s);
    geometry_msgs::msg::Pose2D face;
    face.x = 0.325;
    face.y = -0.018;
    face.theta = -0.003;
    EXPECT_FALSE(fusion.restore_carried_target(8U, 10U, face));
    ASSERT_TRUE(fusion.set_lifecycle_active(true, time));
    auto wrong = face;
    wrong.x += 0.2;
    EXPECT_FALSE(fusion.restore_carried_target(8U, 10U, wrong));
    EXPECT_FALSE(fusion.restore_carried_target(0U, 10U, face));
    ASSERT_TRUE(fusion.restore_carried_target(8U, 10U, face));
    EXPECT_FALSE(fusion.restore_carried_target(8U, 10U, face));
    ASSERT_TRUE(fusion.bind_goal(withdraw_goal(withdrawal_epoch, 17U), 32U, true, time + 1ms));
    EXPECT_FALSE(fusion.pallet_target(time + 2ms).has_value());
    auto raised = lowered_owner(48U);
    raised.fork_height_m = 0.2;
    EXPECT_FALSE(fusion.observe_owner_feedback(raised, time + 2ms));
    ASSERT_TRUE(fusion.observe_owner_feedback(lowered_owner(49U), time + 3ms));
    ASSERT_TRUE(fusion.observe_control_odometry(odometry(49U, 0.88), time + 4ms));
    ASSERT_TRUE(fusion.observe_owner_physical(physical(49U, withdrawal_epoch, 17U), time + 5ms));
    EXPECT_EQ(fusion.snapshot().state, docking::InsertionEvidenceState::kTracking);
    const auto target = fusion.pallet_target(time + 6ms);
    ASSERT_TRUE(target.has_value());
    EXPECT_NEAR(target->face.x, face.x, 1e-9);
    EXPECT_NEAR(target->face.y, face.y, 1e-9);
    EXPECT_FALSE(fusion.pallet_target(time + 304ms).has_value());
  }
}

TEST(InsertionEvidenceFusion, WithdrawalUsesMeasuredFaceForNewAndLegacyDepths)
{
  for (const double face_x : {0.325, 0.425}) {
    auto policy = enabled_config();
    policy.fork_tip_x_m = -0.455;
    Fusion fusion(policy);
    const auto start = Fusion::TimePoint(10s);
    ASSERT_TRUE(fusion.set_lifecycle_active(true, start));
    geometry_msgs::msg::Pose2D face;
    face.x = face_x;
    ASSERT_TRUE(fusion.restore_carried_target(7U, 10U, face));
    ASSERT_TRUE(fusion.bind_goal(withdraw_goal(8U, 17U), 32U, true, start + 1ms));
    auto hw = lowered_owner(1U);
    ASSERT_TRUE(fusion.observe_owner_feedback(hw, start + 2ms));
    ASSERT_TRUE(fusion.observe_control_odometry(odometry(1U, 0.0), start + 3ms));
    ASSERT_TRUE(fusion.observe_owner_physical(physical(1U, 8U, 17U), start + 4ms));
    auto time = start + 4ms;
    bool completed = false;
    for (std::uint64_t index = 1U; index <= 50U; ++index) {
      time += 250ms;
      const double travel = 0.02 * static_cast<double>(index);
      hw = lowered_owner(index + 1U);
      hw.traction_speed_mps = 0.08;
      ASSERT_TRUE(fusion.observe_owner_feedback(hw, time));
      ASSERT_TRUE(fusion.observe_control_odometry(odometry(index + 1U, -travel), time + 1ms));
      ASSERT_TRUE(fusion.observe_owner_physical(physical(index + 1U, 8U, 17U), time + 2ms));
      if (fusion.snapshot().state == docking::InsertionEvidenceState::kComplete) {
        // The first zero-to-0.08 m/s trapezoid contributes half a step less
        // wheel travel than this discrete pose fixture.
        EXPECT_GE(travel + 1e-9, face_x - policy.desired_face_x_m);
        EXPECT_LE(travel - (face_x - policy.desired_face_x_m), 0.02 + 1e-9);
        completed = true;
        break;
      }
    }
    EXPECT_TRUE(completed);
  }
}

TEST(InsertionEvidenceFusion, CompletedPathRequiresFreshStoppedInsertionAndExactLiveGoal)
{
  Fusion fusion(enabled_config());
  EXPECT_FALSE(fusion.completed_insertion_path(Fusion::TimePoint(1s)).has_value());
  const auto time = complete_measured_insert(fusion);
  const auto path = fusion.completed_insertion_path(time);
  ASSERT_TRUE(path.has_value());
  EXPECT_EQ(path->mission_epoch, 7U);
  EXPECT_EQ(path->action_token, 11U);
  EXPECT_EQ(path->frame_id, "odom");
  EXPECT_DOUBLE_EQ(path->entry_pose.x, 0.0);
  EXPECT_DOUBLE_EQ(path->entry_pose.theta, 0.0);
  EXPECT_DOUBLE_EQ(path->inserted_pose.x, -0.88);
  EXPECT_FALSE(fusion.completed_insertion_path(time + 301ms).has_value());
  ASSERT_TRUE(fusion.release_goal(7U, 11U, time));
  EXPECT_FALSE(fusion.completed_insertion_path(time).has_value());
  ASSERT_TRUE(fusion.bind_goal(withdraw_goal(7U, 12U), 32U, true, time + 1ms));
  EXPECT_FALSE(fusion.completed_insertion_path(time + 2ms).has_value());
}

TEST(InsertionEvidenceFusion, HandoffTargetUsesTravelAndExpiresWithoutNewPose)
{
  Fusion fusion(enabled_config());
  const auto time = complete_measured_insert(fusion);
  const auto target = fusion.pallet_target(time);
  ASSERT_TRUE(target.has_value());
  EXPECT_NEAR(target->face.x, -0.555 + 0.88, 1e-6);
  EXPECT_NEAR(target->face.y, 0.0, 1e-9);
  EXPECT_EQ(target->mission_epoch, 7U);
  EXPECT_EQ(target->action_token, 11U);
  EXPECT_FALSE(fusion.pallet_target(time + 301ms).has_value());
}

TEST(InsertionEvidenceFusion, OccludedWithdrawalRequiresMeasuredInsertAndFreshLoweredStop)
{
  Fusion fusion(enabled_config());
  auto time = complete_measured_insert(fusion);
  ASSERT_TRUE(fusion.release_goal(7U, 11U, time));
  ASSERT_TRUE(fusion.bind_goal(withdraw_goal(7U, 12U), 32U, true, time + 1ms));
  auto wrong_height = lowered_owner(46U);
  wrong_height.fork_height_m = 0.20;
  EXPECT_FALSE(fusion.observe_owner_feedback(wrong_height, time + 2ms));
  EXPECT_FALSE(fusion.observe_owner_feedback(lowered_owner(47U, 0.08), time + 3ms));
  ASSERT_TRUE(fusion.observe_owner_feedback(lowered_owner(48U), time + 4ms));
  ASSERT_TRUE(fusion.observe_control_odometry(odometry(48U, 0.88), time + 5ms));
  ASSERT_TRUE(fusion.observe_owner_physical(physical(48U, 7U, 12U), time + 6ms));
  EXPECT_EQ(fusion.snapshot().state, docking::InsertionEvidenceState::kTracking);
  ASSERT_TRUE(fusion.pallet_target(time + 7ms).has_value());

  time += 254ms;
  ASSERT_TRUE(fusion.observe_owner_feedback(lowered_owner(49U, 0.08), time));
  ASSERT_TRUE(fusion.observe_control_odometry(odometry(49U, 0.87), time + 1ms));
  ASSERT_TRUE(fusion.observe_owner_physical(physical(49U, 7U, 12U), time + 2ms));
  EXPECT_NEAR(fusion.snapshot().traction_progress_m, 0.01, 1e-6);
  EXPECT_NEAR(fusion.pallet_target(time + 3ms)->face.x, 0.315, 1e-6);
  // 相机重现后不是无条件忽略：检查它是否仍与搬运后保留的托盘几何一致。
  auto camera = geometry(50U, 0.87, 7U, 12U);
  camera.header.stamp.sec = 49;
  EXPECT_TRUE(fusion.observe_geometry(camera, time + 4ms));
  auto wrong_camera = geometry(51U, 0.40, 7U, 12U);
  wrong_camera.header.stamp.sec = 49;
  wrong_camera.header.stamp.nanosec = 1000000;
  EXPECT_FALSE(fusion.observe_geometry(wrong_camera, time + 5ms));
  auto fresh_owner = lowered_owner(50U, 0.08);
  fresh_owner.header.stamp.sec = 49;
  fresh_owner.header.stamp.nanosec = 2000000;
  EXPECT_FALSE(fusion.observe_owner_feedback(fresh_owner, time + 6ms));
  EXPECT_EQ(fusion.snapshot().state, docking::InsertionEvidenceState::kManualReviewHold);
  EXPECT_FALSE(fusion.pallet_target(time + 7ms).has_value());
}

TEST(InsertionEvidenceFusion, RestartOrUnrelatedMissionCannotInventAnOccludedWithdrawalSeed)
{
  for (bool new_mission : {false, true}) {
    Fusion fusion(enabled_config());
    auto time = Fusion::TimePoint(50s);
    const auto epoch = new_mission ? 9U : 7U;
    if (new_mission) {
      time = complete_measured_insert(fusion);
      ASSERT_TRUE(fusion.release_goal(7U, 11U, time));
    } else {
      ASSERT_TRUE(fusion.set_lifecycle_active(true, time));
    }
    ASSERT_TRUE(fusion.bind_goal(withdraw_goal(epoch, 12U), 32U, true, time + 1ms));
    ASSERT_TRUE(fusion.observe_owner_feedback(lowered_owner(50U), time + 2ms));
    ASSERT_TRUE(fusion.observe_control_odometry(odometry(50U, 0.88), time + 3ms));
    ASSERT_TRUE(fusion.observe_owner_physical(physical(50U, epoch, 12U), time + 4ms));
    EXPECT_NE(fusion.snapshot().state, docking::InsertionEvidenceState::kTracking);
    EXPECT_FALSE(fusion.pallet_target(time + 5ms).has_value());
  }
}

TEST(InsertionEvidenceFusion, LateralOdometryJumpCannotMasqueradeAsStraightTravel)
{
  Fusion fusion(enabled_config());
  const auto start = Fusion::TimePoint(70s);
  ASSERT_TRUE(fusion.set_lifecycle_active(true, start));
  ASSERT_TRUE(fusion.bind_goal(goal(), 31U, false, start + 1ms));
  establish_baseline(fusion, start + 10ms);
  auto jumped = odometry(2U, 0.0);
  jumped.pose.pose.position.y = 0.10;
  EXPECT_FALSE(fusion.observe_control_odometry(jumped, start + 20ms));
  EXPECT_NE(fusion.snapshot().state, docking::InsertionEvidenceState::kTracking);
  EXPECT_FALSE(fusion.pallet_target(start + 21ms).has_value());
}

TEST(InsertionEvidenceFusion, SameMeasurementHealthLossCannotRecoverFromUnrelatedPose)
{
  Fusion fusion(enabled_config());
  const auto time = Fusion::TimePoint(90s);
  ASSERT_TRUE(fusion.set_lifecycle_active(true, time));
  ASSERT_TRUE(fusion.bind_goal(goal(), 31U, false, time + 1ms));
  establish_baseline(fusion, time + 10ms);
  auto bad = owner(1U, 0.0);
  bad.health_revision = 2U;
  bad.transient_health_reasons = 1U;
  EXPECT_FALSE(fusion.observe_owner_feedback(bad, time + 15ms));
  ASSERT_TRUE(fusion.observe_control_odometry(odometry(2U, 0.0), time + 16ms));
  EXPECT_NE(fusion.snapshot().state, docking::InsertionEvidenceState::kTracking);
  EXPECT_FALSE(fusion.observe_owner_feedback(owner(2U, 0.0), time + 17ms));
  auto recovered = owner(2U, 0.0);
  recovered.health_revision = 3U;
  ASSERT_TRUE(fusion.observe_owner_feedback(recovered, time + 18ms));
  EXPECT_EQ(fusion.snapshot().state, docking::InsertionEvidenceState::kTracking);
  EXPECT_FALSE(fusion.observe_owner_feedback(bad, time + 19ms));
  EXPECT_EQ(fusion.snapshot().state, docking::InsertionEvidenceState::kTracking);
}

TEST(InsertionEvidenceFusion, ReviewedPartialWithdrawalRetainsTravelAndRequiresFreshSources)
{
  Fusion fusion(enabled_config());
  auto time = Fusion::TimePoint(10s);
  ASSERT_TRUE(fusion.set_lifecycle_active(true, time));
  geometry_msgs::msg::Pose2D carried;
  carried.x = 0.325;
  ASSERT_TRUE(fusion.restore_carried_target(8U, 10U, carried));
  ASSERT_TRUE(fusion.bind_goal(withdraw_goal(8U, 17U), 32U, true, time + 1ms));
  auto current = carried;
  current.x -= 0.58;
  EXPECT_FALSE(fusion.restore_withdrawal_checkpoint(0.88, current));
  auto wrong = current;
  wrong.x -= 0.1;
  EXPECT_FALSE(fusion.restore_withdrawal_checkpoint(0.58, wrong));
  ASSERT_TRUE(fusion.restore_withdrawal_checkpoint(0.58, current));
  EXPECT_FALSE(fusion.restore_withdrawal_checkpoint(0.58, current));
  EXPECT_FALSE(fusion.pallet_target(time + 2ms).has_value());
  EXPECT_EQ(fusion.snapshot().state, docking::InsertionEvidenceState::kAwaitingSources);
  ASSERT_TRUE(fusion.observe_owner_feedback(lowered_owner(1U), time + 2ms));
  ASSERT_TRUE(fusion.observe_control_odometry(odometry(1U, 0.0), time + 3ms));
  ASSERT_TRUE(fusion.observe_owner_physical(physical(1U, 8U, 17U), time + 4ms));
  EXPECT_FALSE(fusion.restore_withdrawal_checkpoint(0.58, current));
  ASSERT_TRUE(fusion.pallet_target(time + 5ms).has_value());
  EXPECT_NEAR(fusion.pallet_target(time + 5ms)->face.x, current.x, 1e-9);
  EXPECT_DOUBLE_EQ(fusion.snapshot().traction_progress_m, 0.58);
  EXPECT_DOUBLE_EQ(fusion.snapshot().odometry_progress_m, 0.58);
  time += 10ms;
  ASSERT_TRUE(fusion.observe_owner_feedback(lowered_owner(2U, 0.08), time));
  for (std::uint64_t i = 1U; i <= 15U; ++i) {
    time += 250ms;
    ASSERT_TRUE(fusion.observe_owner_feedback(lowered_owner(i + 2U, 0.08), time));
    ASSERT_TRUE(fusion.observe_control_odometry(odometry(i + 2U, -0.02 * i), time));
    ASSERT_TRUE(fusion.observe_owner_physical(physical(i + 2U, 8U, 17U), time));
    if (i < 15U) {
      EXPECT_EQ(fusion.snapshot().state, docking::InsertionEvidenceState::kTracking);
    }
  }
  EXPECT_EQ(fusion.snapshot().state, docking::InsertionEvidenceState::kComplete);
  EXPECT_NEAR(fusion.snapshot().odometry_progress_m, 0.88, 1e-9);
  EXPECT_NEAR(fusion.snapshot().traction_progress_m, 0.88032, 1e-8);
}

TEST(InsertionEvidenceFusion, ReturningCameraUsesTwoIndependentAngularBudgets)
{
  for (const double angular_limits : {1.2, 2.1}) {
    Fusion fusion(enabled_config());
    const auto time = Fusion::TimePoint(10s);
    ASSERT_TRUE(fusion.set_lifecycle_active(true, time));
    geometry_msgs::msg::Pose2D carried;
    carried.x = 0.325;
    ASSERT_TRUE(fusion.restore_carried_target(8U, 10U, carried));
    ASSERT_TRUE(fusion.bind_goal(withdraw_goal(8U, 17U), 32U, true, time + 1ms));
    ASSERT_TRUE(fusion.observe_owner_feedback(lowered_owner(1U), time + 2ms));
    ASSERT_TRUE(fusion.observe_control_odometry(odometry(1U, 0.0), time + 3ms));
    ASSERT_TRUE(fusion.observe_owner_physical(physical(1U, 8U, 17U), time + 4ms));
    auto camera = geometry(1U, 0.88, 8U, 17U);
    camera.heading_error_rad = angular_limits * enabled_config().heading_tolerance_rad;
    EXPECT_EQ(fusion.observe_geometry(camera, time + 5ms), angular_limits < 2.0);
    EXPECT_EQ(fusion.snapshot().state, angular_limits < 2.0 ?
      docking::InsertionEvidenceState::kTracking : docking::InsertionEvidenceState::kManualReviewHold);
  }
}

TEST(InsertionEvidenceFusion, InvalidPhysicalSampleCannotBeRevivedByUnrelatedFreshSources)
{
  Fusion fusion(enabled_config());
  const auto time = Fusion::TimePoint(100s);
  ASSERT_TRUE(fusion.set_lifecycle_active(true, time));
  ASSERT_TRUE(fusion.bind_goal(goal(), 31U, false, time + 1ms));
  establish_baseline(fusion, time + 10ms);
  auto bad = physical(2U);
  bad.feedback_consistent = false;
  EXPECT_FALSE(fusion.observe_owner_physical(bad, time + 15ms));
  ASSERT_TRUE(fusion.observe_control_odometry(odometry(2U, 0.0), time + 16ms));
  static_cast<void>(fusion.observe_owner_feedback(owner(2U, -0.08), time + 17ms));
  EXPECT_NE(fusion.tick(time + 18ms).state, docking::InsertionEvidenceState::kTracking);
  ASSERT_TRUE(fusion.observe_owner_physical(physical(3U), time + 19ms));
  EXPECT_EQ(fusion.tick(time + 20ms).state, docking::InsertionEvidenceState::kTracking);
}

TEST(InsertionEvidenceFusion, FastWithdrawalAcceptsBoundedOdometryLatencyAndPreservesBudget)
{
  auto policy = enabled_config();
  policy.fork_tip_x_m = -0.455;
  Fusion fusion(policy);
  const auto start = Fusion::TimePoint(110s);
  ASSERT_TRUE(fusion.set_lifecycle_active(true, start));
  geometry_msgs::msg::Pose2D face;
  face.x = 0.425;
  ASSERT_TRUE(fusion.restore_carried_target(7U, 10U, face));
  ASSERT_TRUE(fusion.bind_goal(withdraw_goal(8U, 17U), 32U, true, start + 1ms));
  ASSERT_TRUE(fusion.observe_owner_feedback(lowered_owner(1U), start + 2ms));
  ASSERT_TRUE(fusion.observe_control_odometry(odometry(1U, 0.0), start + 3ms));
  ASSERT_TRUE(fusion.observe_owner_physical(physical(1U, 8U, 17U), start + 4ms));
  auto time = start + 4ms;
  for (std::uint64_t i = 1; i <= 60; ++i) {
    time += 100ms;
    auto feedback = lowered_owner(i + 1);
    feedback.traction_speed_mps = 0.15;
    ASSERT_TRUE(fusion.observe_owner_feedback(feedback, time));
    // A 100 ms delayed pose lags by 1.5 cm, within the existing 5 cm budget.
    const double progress = std::max(0.0, (static_cast<double>(i) - 1.5) * 0.015);
    ASSERT_TRUE(fusion.observe_control_odometry(odometry(i + 1, -progress), time + 1ms));
    ASSERT_TRUE(fusion.observe_owner_physical(physical(i + 1, 8U, 17U), time + 2ms));
    const auto status = fusion.tick(time + 3ms);
    ASSERT_EQ(status.state, docking::InsertionEvidenceState::kTracking) << status.detail;
    EXPECT_LE(std::abs(status.traction_progress_m - status.odometry_progress_m), 0.05);
  }
  auto jumped = odometry(62U, -1.02);
  EXPECT_FALSE(fusion.observe_control_odometry(jumped, time + 4ms));
  EXPECT_EQ(fusion.tick(time + 5ms).state, docking::InsertionEvidenceState::kManualReviewHold);
}

TEST(InsertionEvidenceFusion, CompletedWithdrawalKeepsClearanceDuringNormalStoppingTravel)
{
  auto policy = enabled_config();
  policy.fork_tip_x_m = -0.455;
  Fusion fusion(policy);
  const auto start = Fusion::TimePoint(120s);
  ASSERT_TRUE(fusion.set_lifecycle_active(true, start));
  geometry_msgs::msg::Pose2D face;
  face.x = 0.425;
  ASSERT_TRUE(fusion.restore_carried_target(7U, 10U, face));
  ASSERT_TRUE(fusion.bind_goal(withdraw_goal(8U, 17U), 32U, true, start + 1ms));
  ASSERT_TRUE(fusion.observe_owner_feedback(lowered_owner(1U), start + 2ms));
  ASSERT_TRUE(fusion.observe_control_odometry(odometry(1U, 0.0), start + 3ms));
  ASSERT_TRUE(fusion.observe_owner_physical(physical(1U, 8U, 17U), start + 4ms));
  auto time = start + 4ms;
  double wheel_travel = 0.0;
  double previous_speed = 0.0;
  for (std::uint64_t i = 1; i <= 70; ++i) {
    time += 100ms;
    const double speed = i == 70 ? 0.0 : 0.15;
    wheel_travel += 0.05 * (previous_speed + speed);
    previous_speed = speed;
    auto feedback = lowered_owner(i + 1);
    feedback.traction_speed_mps = speed;
    ASSERT_TRUE(fusion.observe_owner_feedback(feedback, time));
    ASSERT_TRUE(fusion.observe_control_odometry(
      odometry(i + 1, -std::max(0.0, wheel_travel - 0.015)), time + 1ms));
    ASSERT_TRUE(fusion.observe_owner_physical(physical(i + 1, 8U, 17U), time + 2ms));
    const auto status = fusion.tick(time + 3ms);
    EXPECT_EQ(status.state, i >= 67 ? docking::InsertionEvidenceState::kComplete :
      docking::InsertionEvidenceState::kTracking) << status.detail;
  }
  EXPECT_GT(wheel_travel, 0.98 + policy.consistency_tolerance_m);
}

TEST(InsertionEvidenceFusion, ReturningCameraWaitsForMatchingWheelSourceTime)
{
  for (const double extra_distance : {0.0, 0.20}) {
    Fusion fusion(enabled_config());
    const auto time = Fusion::TimePoint(100s);
    ASSERT_TRUE(fusion.set_lifecycle_active(true, time));
    geometry_msgs::msg::Pose2D carried;
    carried.x = 0.325;
    ASSERT_TRUE(fusion.restore_carried_target(8U, 10U, carried));
    ASSERT_TRUE(fusion.bind_goal(withdraw_goal(8U, 17U), 32U, true, time + 1ms));
    auto feedback = lowered_owner(1U);
    feedback.header.stamp.sec = 100;
    ASSERT_TRUE(fusion.observe_owner_feedback(feedback, time + 2ms));
    auto pose = odometry(1U, 0.0);
    pose.header.stamp.sec = 100;
    ASSERT_TRUE(fusion.observe_control_odometry(pose, time + 3ms));
    ASSERT_TRUE(fusion.observe_owner_physical(physical(1U, 8U, 17U), time + 4ms));
    auto camera = geometry(1U, 0.88 + extra_distance, 8U, 17U);
    camera.header.stamp.sec = 100;
    camera.header.stamp.nanosec = 20000000;
    EXPECT_FALSE(fusion.observe_geometry(camera, time + 20ms));
    EXPECT_EQ(fusion.snapshot().state, docking::InsertionEvidenceState::kTracking);
    feedback = lowered_owner(2U);
    feedback.header.stamp.sec = 100;
    feedback.header.stamp.nanosec = 30000000;
    static_cast<void>(fusion.observe_owner_feedback(feedback, time + 30ms));
    EXPECT_EQ(fusion.snapshot().state, extra_distance == 0.0 ?
      docking::InsertionEvidenceState::kTracking : docking::InsertionEvidenceState::kManualReviewHold);
  }
}

TEST(InsertionEvidenceFusion, EvictedMovingHistoryCannotStandInForAnOlderPose)
{
  auto policy = enabled_config();
  policy.traction_history_capacity = 2;
  Fusion fusion(policy);
  const auto start = Fusion::TimePoint(100s);
  ASSERT_TRUE(fusion.set_lifecycle_active(true, start));
  geometry_msgs::msg::Pose2D carried;
  carried.x = 0.325;
  ASSERT_TRUE(fusion.restore_carried_target(8U, 10U, carried));
  ASSERT_TRUE(fusion.bind_goal(withdraw_goal(8U, 17U), 32U, true, start + 1ms));
  auto feedback = lowered_owner(1U);
  feedback.header.stamp.sec = 100;
  ASSERT_TRUE(fusion.observe_owner_feedback(feedback, start + 2ms));
  auto pose = odometry(1U, 0.0);
  pose.header.stamp.sec = 100;
  ASSERT_TRUE(fusion.observe_control_odometry(pose, start + 3ms));
  ASSERT_TRUE(fusion.observe_owner_physical(physical(1U, 8U, 17U), start + 4ms));
  for (std::uint64_t i = 1; i <= 4; ++i) {
    feedback = lowered_owner(i + 1, 0.15);
    feedback.header.stamp.sec = 100;
    feedback.header.stamp.nanosec = i * 100000000;
    static_cast<void>(fusion.observe_owner_feedback(feedback, start + 2ms + i * 100ms));
    static_cast<void>(fusion.observe_owner_physical(physical(i + 1, 8U, 17U),
      start + 4ms + i * 100ms));
  }
  // The 100.2 s pose precedes the retained moving samples at 100.3/100.4 s.
  // Using 100.3 s travel as its substitute would hide the current discrepancy.
  pose.header.stamp.nanosec = 200000000;
  EXPECT_FALSE(fusion.observe_control_odometry(pose, start + 405ms));
  EXPECT_NE(fusion.snapshot().state, docking::InsertionEvidenceState::kTracking);
  EXPECT_FALSE(fusion.pallet_target(start + 406ms).has_value());
}

TEST(InsertionEvidenceFusion, TimestampAlignmentStillRejectsRealSixCentimeterDisagreement)
{
  auto policy = enabled_config();
  policy.odometry_timeout = 750ms;
  Fusion fusion(policy);
  const auto start = Fusion::TimePoint(100s);
  const auto source_stamp = [](Fusion::TimePoint time) {
      const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(time.time_since_epoch()).count();
      builtin_interfaces::msg::Time stamp;
      stamp.sec = ns / 1000000000;
      stamp.nanosec = ns % 1000000000;
      return stamp;
    };
  ASSERT_TRUE(fusion.set_lifecycle_active(true, start));
  geometry_msgs::msg::Pose2D carried;
  carried.x = 0.325;
  ASSERT_TRUE(fusion.restore_carried_target(8U, 10U, carried));
  ASSERT_TRUE(fusion.bind_goal(withdraw_goal(8U, 17U), 32U, true, start + 1ms));
  auto feedback = lowered_owner(1U);
  feedback.header.stamp = source_stamp(start);
  ASSERT_TRUE(fusion.observe_owner_feedback(feedback, start + 2ms));
  auto pose = odometry(1U, 0.0);
  pose.header.stamp = source_stamp(start - 500ms);
  ASSERT_TRUE(fusion.observe_control_odometry(pose, start + 3ms));
  ASSERT_TRUE(fusion.observe_owner_physical(physical(1U, 8U, 17U), start + 4ms));
  for (std::uint64_t i = 1; i <= 10; ++i) {
    const auto time = start + i * 100ms;
    feedback = lowered_owner(i + 1, 0.15);
    feedback.header.stamp = source_stamp(time);
    ASSERT_TRUE(fusion.observe_owner_feedback(feedback, time + 5ms));
    const double delayed_progress = std::max(0.0, (static_cast<double>(i) - 5.5) * 0.015);
    pose = odometry(i + 1, -delayed_progress - (i == 10 ? 0.06 : 0.0));
    pose.header.stamp = source_stamp(time - 500ms);
    if (i == 10) {
      EXPECT_FALSE(fusion.observe_control_odometry(pose, time + 6ms));
      EXPECT_EQ(fusion.snapshot().state, docking::InsertionEvidenceState::kManualReviewHold);
      EXPECT_FALSE(fusion.pallet_target(time + 7ms).has_value());
    } else {
      ASSERT_TRUE(fusion.observe_control_odometry(pose, time + 6ms));
      ASSERT_TRUE(fusion.observe_owner_physical(physical(i + 1, 8U, 17U), time + 7ms));
      EXPECT_EQ(fusion.tick(time + 8ms).state, docking::InsertionEvidenceState::kTracking);
    }
  }
}

TEST(InsertionEvidenceFusion, PreHandoffTimestampAlignmentPreservesRealDisagreementLimit)
{
  for (const double extra_distance : {0.0, 0.06}) {
    auto policy = enabled_config();
    policy.odometry_timeout = 750ms;
    Fusion fusion(policy);
    const auto start = Fusion::TimePoint(100s);
    const auto stamp_at = [](Fusion::TimePoint time) {
        const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
          time.time_since_epoch()).count();
        builtin_interfaces::msg::Time stamp;
        stamp.sec = ns / 1000000000;
        stamp.nanosec = ns % 1000000000;
        return stamp;
      };
    ASSERT_TRUE(fusion.set_lifecycle_active(true, start));
    ASSERT_TRUE(fusion.bind_goal(goal(), 31U, false, start + 1ms));
    auto face = geometry(1U, 0.0);
    face.header.stamp = stamp_at(start);
    ASSERT_TRUE(fusion.observe_geometry(face, start + 2ms));
    auto feedback = owner(1U, 0.0);
    feedback.header.stamp = stamp_at(start);
    ASSERT_TRUE(fusion.observe_owner_feedback(feedback, start + 3ms));
    auto pose = odometry(1U, 0.0);
    pose.header.stamp = stamp_at(start - 500ms);
    ASSERT_TRUE(fusion.observe_control_odometry(pose, start + 4ms));
    ASSERT_TRUE(fusion.observe_owner_physical(physical(1U), start + 5ms));
    for (std::uint64_t i = 1U; i <= 35U; ++i) {
      const auto time = start + i * 50ms;
      feedback = owner(i + 1U, -0.10);
      feedback.header.stamp = stamp_at(time);
      ASSERT_TRUE(fusion.observe_owner_feedback(feedback, time + 3ms));
      pose = odometry(i + 1U, std::max(0.0, (static_cast<double>(i) - 10.5) * 0.005));
      pose.header.stamp = stamp_at(time - 500ms);
      ASSERT_TRUE(fusion.observe_control_odometry(pose, time + 4ms));
      ASSERT_TRUE(fusion.observe_owner_physical(physical(i + 1U), time + 5ms));
      face = geometry(i + 1U, (static_cast<double>(i) - 0.5) * 0.005 +
        (i == 35U ? extra_distance : 0.0));
      face.header.stamp = stamp_at(time);
      const bool accepted = fusion.observe_geometry(face, time + 6ms);
      if (i == 35U && extra_distance > 0.0) {
        EXPECT_FALSE(accepted);
        EXPECT_EQ(fusion.snapshot().state, docking::InsertionEvidenceState::kManualReviewHold);
      } else {
        ASSERT_TRUE(accepted) << fusion.snapshot().detail;
        EXPECT_EQ(fusion.tick(time + 7ms).state, docking::InsertionEvidenceState::kTracking);
      }
    }
  }
}
