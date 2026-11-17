#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <tuple>

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_docking/constrained_retreat_executor.hpp"
#include "tjy_forklift_docking/docking_task_profile.hpp"
#include "tjy_forklift_docking/insertion_evidence_fusion.hpp"

namespace
{

namespace docking = tjy_forklift_docking;
namespace interfaces = tjy_forklift_interfaces;
using Executor = docking::ConstrainedRetreatExecutor;
using State = docking::ConstrainedRetreatState;

Executor::TimePoint at_ms(std::int64_t value)
{
  return Executor::TimePoint(std::chrono::milliseconds(value));
}

std::tuple<
  tjy_forklift_config::VehicleConfiguration,
  tjy_forklift_config::MissionConfiguration> config()
{
  auto vehicle = tjy_forklift_config::parse_vehicle_configuration_file(
    TJY_VEHICLE_CONFIG_PATH);
  auto mission = tjy_forklift_config::parse_mission_configuration_file(
    TJY_MISSION_CONFIG_PATH);
  mission.docking_runtime.enabled = true;
  return {std::move(vehicle), std::move(mission)};
}

interfaces::action::RetreatClear::Goal goal_for(
  const tjy_forklift_config::VehicleConfiguration & vehicle,
  const tjy_forklift_config::MissionConfiguration & mission,
  std::uint64_t epoch = 8U, std::uint64_t token = 21U,
  std::uint8_t step = 1U, std::uint32_t station = 2U)
{
  const auto mode = station == 1U ? docking::TransferMode::kPickup :
    docking::TransferMode::kDropoff;
  const auto profile = docking::make_docking_task_profile(
    vehicle, mission, step, mode, station);
  return docking::make_retreat_clear_goal(
    profile,
    {docking::DockingPhase::kRetreatClear, docking::DockingAction::kRetreatClear,
      epoch, 1U, token, true, false},
    vehicle, mission);
}

interfaces::msg::HardwareFeedback feedback(
  std::uint64_t revision, std::uint64_t authority_epoch = 40U,
  double speed = 0.0)
{
  interfaces::msg::HardwareFeedback output;
  output.header.frame_id = "base_footprint";
  output.authority_ack_valid = true;
  output.accepted_authority = interfaces::msg::HardwareFeedback::AUTHORITY_DOCKING;
  output.accepted_authority_epoch = authority_epoch;
  output.traction_valid = true;
  output.traction_speed_mps = speed;
  output.steering_valid = true;
  output.fork_height_valid = true;
  output.fork_height_m = 0.200;
  output.controller_fault_valid = true;
  output.drive_lift_link_state = interfaces::msg::HardwareFeedback::LINK_ERROR_ACTIVE;
  output.steering_link_state = interfaces::msg::HardwareFeedback::LINK_ERROR_ACTIVE;
  output.feedback_revision = revision;
  output.health_revision = revision + 1U;
  return output;
}

tjy_forklift_config::Pose2d after_fork_clearance(
  const docking::DockingTaskProfile & profile)
{
  // Retreat starts after about one metre of fork withdrawal. The navigation
  // alignment pose may itself be the final clear pose after station tuning.
  auto current = profile.nominal_dock_pose;
  current.x_m = 0.5 * (current.x_m + profile.retreat_clear_pose.x_m);
  current.y_m = 0.5 * (current.y_m + profile.retreat_clear_pose.y_m);
  return current;
}

interfaces::msg::SafetyGate safety(std::uint64_t revision, bool permitted = true)
{
  interfaces::msg::SafetyGate output;
  output.header.frame_id = "base_footprint";
  output.motion_permitted = permitted;
  output.stationary_feedback_fresh = true;
  output.stationary = !permitted;
  output.gate_revision = revision;
  return output;
}

interfaces::msg::LocalizationQuality localization(std::uint64_t revision)
{
  interfaces::msg::LocalizationQuality output;
  output.header.frame_id = "map";
  output.motion_permitted = true;
  output.revision = revision;
  return output;
}

geometry_msgs::msg::PoseStamped pose(const tjy_forklift_config::Pose2d & source)
{
  geometry_msgs::msg::PoseStamped output;
  output.header.frame_id = "map";
  output.pose.position.x = source.x_m;
  output.pose.position.y = source.y_m;
  output.pose.orientation.z = std::sin(source.yaw_rad / 2.0);
  output.pose.orientation.w = std::cos(source.yaw_rad / 2.0);
  return output;
}

TEST(ConstrainedRetreatExecutor, VerifiedReturnUsesContinuousOdometryAndStillRejectsRealLateralDrift)
{
  auto [vehicle, mission] = config();
  const auto profile = docking::make_docking_task_profile(
    vehicle, mission, 0U, docking::TransferMode::kPickup, 1U);
  const auto goal = goal_for(vehicle, mission, 8U, 21U, 0U, 1U);
  const tjy_forklift_config::Pose2d inserted{2.705352797, 8.416685407, 3.099170249};
  const tjy_forklift_config::Pose2d entry{1.809011016, 8.465541689, 3.094669685};
  const docking::ObservedRetreatSegment observed{{8U, 19U}, entry, inserted};
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = mission.frame_id;
  transform.child_frame_id = mission.localization.odom_frame;
  transform.transform.translation.x = 1.5;
  transform.transform.translation.y = 8.0;
  transform.transform.rotation.z = std::sin(0.25 / 2.0);
  transform.transform.rotation.w = std::cos(0.25 / 2.0);
  Executor executor(vehicle, mission);
  ASSERT_TRUE(executor.activate(at_ms(1)));
  ASSERT_TRUE(executor.start(profile, goal, 40U, at_ms(2), observed, transform));
  EXPECT_EQ(executor.tracking_frame(), mission.localization.odom_frame);
  auto local = pose({
    std::cos(0.25) * (inserted.x_m - 1.5) + std::sin(0.25) * (inserted.y_m - 8.0),
    -std::sin(0.25) * (inserted.x_m - 1.5) + std::cos(0.25) * (inserted.y_m - 8.0),
    inserted.yaw_rad - 0.25});
  local.header.frame_id = mission.localization.odom_frame;
  auto gate = safety(1U);
  gate.stationary = true;
  ASSERT_TRUE(executor.observe_owner_feedback(feedback(12U), at_ms(3)));
  ASSERT_TRUE(executor.observe_safety_gate(gate, at_ms(3)));
  ASSERT_TRUE(executor.observe_localization_quality(localization(1U), at_ms(3)));
  executor.tick(at_ms(4));
  EXPECT_EQ(executor.tick(at_ms(5)).state, State::kOperationalHold);
  ASSERT_TRUE(executor.observe_tracked_pose(local, at_ms(6)));
  const auto first = executor.tick(at_ms(7));
  ASSERT_EQ(first.state, State::kMoving);
  // A new global localization solution does not redefine the odom line.
  ASSERT_TRUE(executor.observe_localization_quality(localization(2U), at_ms(100)));
  ASSERT_TRUE(executor.observe_tracked_pose(local, at_ms(100)));
  const auto corrected = executor.tick(at_ms(101));
  EXPECT_EQ(corrected.state, State::kMoving);
  EXPECT_DOUBLE_EQ(corrected.distance_remaining_m, first.distance_remaining_m);
  EXPECT_EQ(executor.tick(at_ms(600)).state, State::kOperationalHold);
  ASSERT_TRUE(executor.observe_owner_feedback(feedback(13U), at_ms(601)));
  gate.gate_revision = 2U;
  ASSERT_TRUE(executor.observe_safety_gate(gate, at_ms(601)));
  ASSERT_TRUE(executor.observe_localization_quality(localization(3U), at_ms(601)));
  ASSERT_TRUE(executor.observe_tracked_pose(local, at_ms(601)));
  EXPECT_EQ(executor.tick(at_ms(602)).state, State::kMoving);
  // Local scan matching may converge by 2.7 cm while the wheels remain zero.
  // This loaded return uses the already reviewed 5 cm insertion-evidence
  // uncertainty budget. Exceeding it still requires physical review.
  local.pose.position.x -= 0.04 * std::sin(inserted.yaw_rad - 0.25);
  local.pose.position.y += 0.04 * std::cos(inserted.yaw_rad - 0.25);
  ASSERT_TRUE(executor.observe_tracked_pose(local, at_ms(603)));
  EXPECT_EQ(executor.tick(at_ms(604)).state, State::kMoving);
  local.pose.position.x -= 0.02 * std::sin(inserted.yaw_rad - 0.25);
  local.pose.position.y += 0.02 * std::cos(inserted.yaw_rad - 0.25);
  ASSERT_TRUE(executor.observe_tracked_pose(local, at_ms(605)));
  EXPECT_EQ(executor.tick(at_ms(606)).state, State::kManualReviewHold);
}

TEST(ConstrainedRetreatExecutor, ReturnsAlongVerifiedInsertionInsteadOfNominalMapChord)
{
  auto [vehicle, mission] = config();
  const auto profile = docking::make_docking_task_profile(
    vehicle, mission, 0U, docking::TransferMode::kPickup, 1U);
  const auto goal = goal_for(vehicle, mission, 8U, 21U, 0U, 1U);
  // Field base pose after successful insertion/lift. The pallet-aligned yaw
  // differs by 3.55 degrees from the line through the two nominal map points.
  const tjy_forklift_config::Pose2d inserted{2.705352797, 8.416685407, 3.099170249};
  const tjy_forklift_config::Pose2d entry{1.809011016, 8.465541689, 3.094669685};
  const docking::ObservedRetreatSegment observed{{8U, 19U}, entry, inserted};
  Executor executor(vehicle, mission);
  ASSERT_TRUE(executor.activate(at_ms(1)));
  ASSERT_TRUE(executor.start(profile, goal, 40U, at_ms(2), observed));
  tjy_forklift_config::Pose2d current{2.709201817, 8.419719046, 3.098921468};
  double measured_speed = 0.0;
  bool moved = false;
  for (int tick = 0; tick < 1000; ++tick) {
    const auto time = at_ms(3 + tick * 50);
    ASSERT_TRUE(executor.observe_owner_feedback(feedback(12U + tick, 40U, measured_speed), time));
    auto gate = safety(1U + tick, !(tick >= 30 && tick < 70));
    gate.stationary = measured_speed == 0.0;
    ASSERT_TRUE(executor.observe_safety_gate(gate, time));
    ASSERT_TRUE(executor.observe_localization_quality(localization(1U + tick), time));
    ASSERT_TRUE(executor.observe_tracked_pose(pose(current), time));
    const auto decision = executor.tick(time);
    ASSERT_NE(decision.state, State::kManualReviewHold);
    if (decision.state == State::kSucceeded) {
      EXPECT_TRUE(moved);
      const double axis = std::atan2(entry.y_m - inserted.y_m, entry.x_m - inserted.x_m);
      const double dx = current.x_m - entry.x_m;
      const double dy = current.y_m - entry.y_m;
      EXPECT_LE(std::abs(dx * std::cos(axis) + dy * std::sin(axis)),
        mission.navigation.nav2.goal_xy_tolerance_m);
      EXPECT_LE(std::abs(-dx * std::sin(axis) + dy * std::cos(axis)),
        mission.docking_runtime.insertion_evidence.consistency_tolerance_m);
      EXPECT_DOUBLE_EQ(measured_speed, 0.0);
      return;
    }
    measured_speed = decision.intent.kind == interfaces::msg::VehicleIntent::KIND_BASE_MOTION ?
      decision.intent.linear_x_mps : 0.0;
    EXPECT_GE(measured_speed, 0.0);
    EXPECT_DOUBLE_EQ(decision.intent.angular_z_rad_s, 0.0);
    current.x_m += measured_speed * 0.05 * std::cos(current.yaw_rad);
    current.y_m += measured_speed * 0.05 * std::sin(current.yaw_rad);
    moved = moved || measured_speed > 0.0;
  }
  FAIL() << "verified pickup return failed to finish";
}

TEST(ConstrainedRetreatExecutor, VerifiedReturnCompletesOnMeasuredAxisWithinEvidenceBudget)
{
  auto [vehicle, mission] = config();
  const auto profile = docking::make_docking_task_profile(
    vehicle, mission, 0U, docking::TransferMode::kPickup, 1U);
  const auto goal = goal_for(vehicle, mission, 8U, 21U, 0U, 1U);
  const tjy_forklift_config::Pose2d entry{1.8116571376, 8.5140320684, 3.0897318390};
  const tjy_forklift_config::Pose2d inserted{2.8201122171, 8.4600766705, 3.0937868556};
  const docking::ObservedRetreatSegment observed{{8U, 19U}, entry, inserted, 0.9919278749};
  const double length = std::hypot(entry.x_m - inserted.x_m, entry.y_m - inserted.y_m);
  const double ux = (entry.x_m - inserted.x_m) / length;
  const double uy = (entry.y_m - inserted.y_m) / length;
  for (const double along : {-0.02, 0.04, 0.06}) {
    for (const double lateral : {0.04, 0.051}) {
      Executor executor(vehicle, mission);
      ASSERT_TRUE(executor.activate(at_ms(1)));
      ASSERT_TRUE(executor.start(profile, goal, 40U, at_ms(2), observed));
      auto current = entry;
      current.x_m += along * ux - lateral * uy;
      current.y_m += along * uy + lateral * ux;
      auto gate = safety(1U);
      gate.stationary = true;
      ASSERT_TRUE(executor.observe_owner_feedback(feedback(12U), at_ms(3)));
      ASSERT_TRUE(executor.observe_safety_gate(gate, at_ms(3)));
      ASSERT_TRUE(executor.observe_localization_quality(localization(1U), at_ms(3)));
      ASSERT_TRUE(executor.observe_tracked_pose(pose(current), at_ms(3)));
      executor.tick(at_ms(4));
      const auto stopped = executor.tick(at_ms(5));
      EXPECT_EQ(stopped.intent.kind, interfaces::msg::VehicleIntent::KIND_PARK);
      const bool accepted = along < 0.05 && lateral < 0.05;
      if (accepted) {
        ASSERT_EQ(stopped.state, State::kAwaitingStationaryProof);
        ASSERT_TRUE(executor.observe_owner_feedback(feedback(13U), at_ms(6)));
        EXPECT_EQ(executor.tick(at_ms(7)).state, State::kSucceeded);
      } else {
        EXPECT_EQ(stopped.state, State::kManualReviewHold);
      }
    }
  }
}

TEST(ConstrainedRetreatExecutor, ObservedReturnStillChecksCurrentHeightAndDoesNotRebaseDrift)
{
  auto [vehicle, mission] = config();
  const auto profile = docking::make_docking_task_profile(
    vehicle, mission, 0U, docking::TransferMode::kPickup, 1U);
  const auto goal = goal_for(vehicle, mission, 8U, 21U, 0U, 1U);
  const tjy_forklift_config::Pose2d inserted{2.705352797, 8.416685407, 3.099170249};
  const tjy_forklift_config::Pose2d entry{1.809011016, 8.465541689, 3.094669685};
  for (const bool height_lost : {true, false}) {
    Executor executor(vehicle, mission);
    ASSERT_TRUE(executor.activate(at_ms(1)));
    ASSERT_TRUE(executor.start(profile, goal, 40U, at_ms(2),
        docking::ObservedRetreatSegment{{8U, 19U}, entry, inserted}));
    auto gate = safety(1U);
    gate.stationary = true;
    ASSERT_TRUE(executor.observe_safety_gate(gate, at_ms(3)));
    ASSERT_TRUE(executor.observe_owner_feedback(feedback(12U), at_ms(3)));
    ASSERT_TRUE(executor.observe_localization_quality(localization(1U), at_ms(3)));
    ASSERT_TRUE(executor.observe_tracked_pose(pose(inserted), at_ms(3)));
    executor.tick(at_ms(4));
    ASSERT_EQ(executor.tick(at_ms(5)).state, State::kMoving);
    gate = safety(2U, false);
    ASSERT_TRUE(executor.observe_safety_gate(gate, at_ms(6)));
    ASSERT_EQ(executor.tick(at_ms(7)).state, State::kOperationalHold);
    auto sample = feedback(13U);
    auto current = inserted;
    if (height_lost) {
      sample.fork_height_m = vehicle.fork.pickup_and_dropoff_height_m;
    } else {
      current.x_m -= 0.06 * std::sin(inserted.yaw_rad);
      current.y_m += 0.06 * std::cos(inserted.yaw_rad);
    }
    gate = safety(3U);
    gate.stationary = true;
    ASSERT_TRUE(executor.observe_safety_gate(gate, at_ms(8)));
    ASSERT_TRUE(executor.observe_owner_feedback(sample, at_ms(8)));
    ASSERT_TRUE(executor.observe_tracked_pose(pose(current), at_ms(8)));
    const auto decision = executor.tick(at_ms(9));
    EXPECT_EQ(decision.state, State::kManualReviewHold);
    EXPECT_EQ(decision.intent.kind, interfaces::msg::VehicleIntent::KIND_PARK);
  }
}

TEST(ConstrainedRetreatExecutor, ObservedReturnRejectsWrongIdentityAndUnreviewedGeometry)
{
  auto [vehicle, mission] = config();
  const auto profile = docking::make_docking_task_profile(
    vehicle, mission, 0U, docking::TransferMode::kPickup, 1U);
  const auto goal = goal_for(vehicle, mission, 8U, 21U, 0U, 1U);
  const tjy_forklift_config::Pose2d inserted{2.700156, 8.425220, 3.097686};
  auto entry = inserted;
  entry.x_m += vehicle.geometry.nominal_insertion_depth_m * std::cos(inserted.yaw_rad);
  entry.y_m += vehicle.geometry.nominal_insertion_depth_m * std::sin(inserted.yaw_rad);
  for (int invalid_case = 0; invalid_case < 5; ++invalid_case) {
    SCOPED_TRACE(invalid_case);
    docking::ObservedRetreatSegment observed{{8U, 19U}, entry, inserted};
    if (invalid_case == 0) {observed.insertion.mission_epoch = 7U;}
    if (invalid_case == 1) {observed.insertion.action_token = goal.action_token;}
    if (invalid_case == 2) {observed.entry_pose.y_m += 0.5;}
    if (invalid_case == 3) {observed.inserted_pose.x_m += 0.5;}
    if (invalid_case == 4) {observed.entry_pose.yaw_rad += 0.1;}
    Executor executor(vehicle, mission);
    ASSERT_TRUE(executor.activate(at_ms(1)));
    EXPECT_FALSE(executor.start(profile, goal, 40U, at_ms(2), observed));
  }
}

TEST(ConstrainedRetreatExecutor, BothPathEndpointsUseOneOdometryToMapTransform)
{
  docking::VerifiedInsertionPath path;
  path.mission_epoch = 8U;
  path.action_token = 19U;
  path.frame_id = "odom";
  path.entry_pose.x = 1.0;
  path.entry_pose.y = 2.0;
  path.inserted_pose.x = 0.12;
  path.inserted_pose.y = 2.0;
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = "map";
  transform.child_frame_id = "odom";
  transform.transform.translation.x = 10.0;
  transform.transform.translation.y = 5.0;
  transform.transform.rotation.z = std::sin(3.14159265358979323846 / 4.0);
  transform.transform.rotation.w = std::cos(3.14159265358979323846 / 4.0);
  const auto observed = docking::make_observed_retreat_segment(path, transform, "map");
  ASSERT_TRUE(observed.has_value());
  EXPECT_NEAR(observed->entry_pose.x_m, 8.0, 1e-9);
  EXPECT_NEAR(observed->entry_pose.y_m, 6.0, 1e-9);
  EXPECT_NEAR(observed->inserted_pose.x_m, 8.0, 1e-9);
  EXPECT_NEAR(observed->inserted_pose.y_m, 5.12, 1e-9);
  EXPECT_NEAR(observed->entry_pose.yaw_rad, 3.14159265358979323846 / 2.0, 1e-9);
  transform.child_frame_id = "other_odom";
  EXPECT_FALSE(docking::make_observed_retreat_segment(path, transform, "map").has_value());
}

TEST(ConstrainedRetreatExecutor, DropoffReturnStartsAtActualNominalDepthWithdrawal)
{
  auto [vehicle, mission] = config();
  for (const auto station : {2U, 3U}) {
    SCOPED_TRACE(station);
    const auto step = station == 2U ? 1U : 3U;
    const auto profile = docking::make_docking_task_profile(
      vehicle, mission, step, docking::TransferMode::kDropoff, station);
    const auto goal = goal_for(vehicle, mission, 8U, 21U, step, station);
    auto current = profile.nominal_dock_pose;
    // The existing three-source withdrawal proves 0.88 m, not arrival at the
    // independently configured pre-dock map point (especially at station 3).
    current.x_m += vehicle.geometry.nominal_insertion_depth_m * std::cos(current.yaw_rad);
    current.y_m += vehicle.geometry.nominal_insertion_depth_m * std::sin(current.yaw_rad);
    Executor executor(vehicle, mission);
    ASSERT_TRUE(executor.activate(at_ms(1)));
    ASSERT_TRUE(executor.start(profile, goal, 40U, at_ms(2)));
    double measured_speed = 0.0;
    bool finished = false;
    for (int tick = 0; tick < 1000; ++tick) {
      const auto time = at_ms(3 + tick * 50);
      ASSERT_TRUE(executor.observe_owner_feedback(feedback(12U + tick, 40U, measured_speed), time));
      ASSERT_TRUE(executor.observe_safety_gate(safety(1U + tick), time));
      ASSERT_TRUE(executor.observe_localization_quality(localization(1U + tick), time));
      ASSERT_TRUE(executor.observe_tracked_pose(pose(current), time));
      const auto decision = executor.tick(time);
      ASSERT_NE(decision.state, State::kManualReviewHold);
      if (decision.state == State::kSucceeded) {
        finished = true;
        break;
      }
      measured_speed = decision.intent.kind == interfaces::msg::VehicleIntent::KIND_BASE_MOTION ?
        decision.intent.linear_x_mps : 0.0;
      EXPECT_GE(measured_speed, 0.0);
      current.x_m += measured_speed * 0.05 * std::cos(current.yaw_rad);
      current.y_m += measured_speed * 0.05 * std::sin(current.yaw_rad);
    }
    EXPECT_TRUE(finished);
  }
}

TEST(ConstrainedRetreatExecutor, EmitsStraightIntentThenNeedsNewStationaryProof)
{
  auto [vehicle, mission] = config();
  const auto goal = goal_for(vehicle, mission);
  const auto profile = docking::make_docking_task_profile(
    vehicle, mission, 1U, docking::TransferMode::kDropoff, 2U);
  Executor executor(vehicle, mission);

  ASSERT_TRUE(executor.activate(at_ms(1)));
  ASSERT_TRUE(executor.start(profile, goal, 40U, at_ms(2)));
  ASSERT_TRUE(executor.observe_owner_feedback(feedback(12U), at_ms(3)));
  ASSERT_TRUE(executor.observe_safety_gate(safety(1U), at_ms(3)));
  ASSERT_TRUE(executor.observe_localization_quality(localization(1U), at_ms(3)));
  ASSERT_TRUE(executor.observe_tracked_pose(
    pose(after_fork_clearance(profile)), at_ms(3)));

  const auto initial = executor.tick(at_ms(4));
  ASSERT_TRUE(initial.publish_intent);
  EXPECT_EQ(interfaces::msg::VehicleIntent::KIND_PARK, initial.intent.kind);

  const auto moving = executor.tick(at_ms(5));
  ASSERT_TRUE(moving.publish_intent);
  EXPECT_EQ(State::kMoving, moving.state);
  EXPECT_EQ(interfaces::msg::VehicleIntent::KIND_BASE_MOTION, moving.intent.kind);
  EXPECT_GT(moving.intent.linear_x_mps, 0.0);
  EXPECT_LE(std::abs(moving.intent.angular_z_rad_s), moving.intent.linear_x_mps *
    std::tan(vehicle.motion.docking_correction_steering_limit_deg *
    3.14159265358979323846 / 180.0) / vehicle.motion.effective_wheelbase_m);

  ASSERT_TRUE(executor.observe_tracked_pose(pose(profile.retreat_clear_pose), at_ms(6)));
  ASSERT_TRUE(executor.observe_owner_feedback(feedback(13U), at_ms(6)));
  const auto target_park = executor.tick(at_ms(7));
  EXPECT_EQ(State::kAwaitingStationaryProof, target_park.state);
  EXPECT_EQ(interfaces::msg::VehicleIntent::KIND_PARK, target_park.intent.kind);

  // 到达目标时用于判定位置的旧反馈不能同时证明新PARK已经生效。
  EXPECT_EQ(State::kAwaitingStationaryProof, executor.tick(at_ms(8)).state);
  ASSERT_TRUE(executor.observe_owner_feedback(feedback(14U), at_ms(9)));
  const auto done = executor.tick(at_ms(10));
  EXPECT_EQ(State::kSucceeded, done.state);
  EXPECT_TRUE(done.publish_intent);
  EXPECT_FALSE(done.process_should_exit);
  EXPECT_TRUE(executor.release_goal({8U, 21U}, at_ms(11)));
  EXPECT_EQ(State::kIdle, executor.snapshot().state);
}

TEST(ConstrainedRetreatExecutor, DropoffIngressUsesMapPoseAndReverseMotionWithoutCamera)
{
  auto [vehicle, mission] = config();
  const auto profile = docking::make_docking_task_profile(
    vehicle, mission, 1U, docking::TransferMode::kDropoff, 2U);
  Executor executor(vehicle, mission);

  ASSERT_TRUE(executor.activate(at_ms(1)));
  ASSERT_TRUE(executor.start_dropoff_ingress(profile, {8U, 21U}, 40U, at_ms(2)));
  ASSERT_TRUE(executor.observe_owner_feedback(feedback(12U), at_ms(3)));
  ASSERT_TRUE(executor.observe_safety_gate(safety(1U), at_ms(3)));
  ASSERT_TRUE(executor.observe_localization_quality(localization(1U), at_ms(3)));
  ASSERT_TRUE(executor.observe_tracked_pose(
    pose(profile.reviewed_alignment_pose), at_ms(3)));

  EXPECT_EQ(
    interfaces::msg::VehicleIntent::KIND_PARK,
    executor.tick(at_ms(4)).intent.kind);
  const auto moving = executor.tick(at_ms(5));
  ASSERT_EQ(State::kMoving, moving.state);
  EXPECT_LT(moving.intent.linear_x_mps, 0.0);
  EXPECT_NE(0.0, moving.intent.angular_z_rad_s);

  ASSERT_TRUE(executor.observe_tracked_pose(pose(profile.nominal_dock_pose), at_ms(6)));
  ASSERT_TRUE(executor.observe_owner_feedback(feedback(13U), at_ms(6)));
  EXPECT_EQ(State::kAwaitingStationaryProof, executor.tick(at_ms(7)).state);
  ASSERT_TRUE(executor.observe_owner_feedback(feedback(14U), at_ms(8)));
  EXPECT_EQ(State::kSucceeded, executor.tick(at_ms(9)).state);
  EXPECT_TRUE(executor.release_goal({8U, 21U}, at_ms(10)));
}

TEST(ConstrainedRetreatExecutor, PickupUsesMapOutsideApproachBeforeCamera)
{
  auto [vehicle, mission] = config();
  const auto profile = docking::make_docking_task_profile(
    vehicle, mission, 0U, docking::TransferMode::kPickup, 1U);
  Executor executor(vehicle, mission);

  ASSERT_TRUE(executor.activate(at_ms(1)));
  ASSERT_TRUE(executor.start_pickup_outside_approach(
      profile, {8U, 21U}, 40U, at_ms(2)));
  ASSERT_TRUE(executor.observe_owner_feedback(feedback(12U), at_ms(3)));
  ASSERT_TRUE(executor.observe_safety_gate(safety(1U), at_ms(3)));
  ASSERT_TRUE(executor.observe_localization_quality(localization(1U), at_ms(3)));

  // 复现现场Pivot后的约12 cm轴心漂移。它主要位于托盘外进场轴向，
  // 横向仍约1.3 cm，因此旧成功链允许从当前位置继续到pre-dock。
  auto pivot_exit = profile.navigation_alignment_pose;
  pivot_exit.x_m = 0.29;
  pivot_exit.y_m = 8.62;
  pivot_exit.yaw_rad = profile.nominal_dock_pose.yaw_rad + 0.030;
  ASSERT_TRUE(executor.observe_tracked_pose(pose(pivot_exit), at_ms(3)));

  EXPECT_EQ(
    interfaces::msg::VehicleIntent::KIND_PARK,
    executor.tick(at_ms(4)).intent.kind);
  const auto moving = executor.tick(at_ms(5));
  ASSERT_EQ(State::kMoving, moving.state);
  EXPECT_LT(moving.intent.linear_x_mps, 0.0);
  EXPECT_LE(
    std::abs(moving.intent.linear_x_mps),
    vehicle.motion.pickup_outside_speed_max_mps);
  EXPECT_TRUE(std::isfinite(moving.intent.angular_z_rad_s));

  ASSERT_TRUE(executor.observe_tracked_pose(
      pose(profile.reviewed_alignment_pose), at_ms(6)));
  ASSERT_TRUE(executor.observe_owner_feedback(feedback(13U), at_ms(6)));
  EXPECT_EQ(State::kAwaitingStationaryProof, executor.tick(at_ms(7)).state);
  ASSERT_TRUE(executor.observe_owner_feedback(feedback(14U), at_ms(8)));
  EXPECT_EQ(State::kSucceeded, executor.tick(at_ms(9)).state);
  EXPECT_TRUE(executor.release_goal({8U, 21U}, at_ms(10)));
}

TEST(ConstrainedRetreatExecutor, PickupOutsideApproachRejectsTrueGeometryOverrun)
{
  auto [vehicle, mission] = config();
  const auto profile = docking::make_docking_task_profile(
    vehicle, mission, 0U, docking::TransferMode::kPickup, 1U);
  Executor executor(vehicle, mission);

  ASSERT_TRUE(executor.activate(at_ms(1)));
  ASSERT_TRUE(executor.start_pickup_outside_approach(
      profile, {8U, 21U}, 40U, at_ms(2)));
  ASSERT_TRUE(executor.observe_owner_feedback(feedback(12U), at_ms(3)));
  ASSERT_TRUE(executor.observe_safety_gate(safety(1U), at_ms(3)));
  ASSERT_TRUE(executor.observe_localization_quality(localization(1U), at_ms(3)));
  auto outside = profile.navigation_alignment_pose;
  outside.y_m += mission.acceptance.pickup_correction_max_lateral_error_m + 0.05;
  outside.yaw_rad = profile.nominal_dock_pose.yaw_rad;
  ASSERT_TRUE(executor.observe_tracked_pose(pose(outside), at_ms(3)));

  static_cast<void>(executor.tick(at_ms(4)));
  const auto held = executor.tick(at_ms(5));
  EXPECT_EQ(State::kManualReviewHold, held.state);
  EXPECT_EQ(interfaces::msg::VehicleIntent::KIND_PARK, held.intent.kind);
}

TEST(ConstrainedRetreatExecutor, OutsideEndpointHandsResidualToVisionAndNeverRestartsAfterPark)
{
  auto [vehicle, mission] = config();
  const auto profile = docking::make_docking_task_profile(
    vehicle, mission, 0U, docking::TransferMode::kPickup, 1U);
  Executor executor(vehicle, mission);
  ASSERT_TRUE(executor.activate(at_ms(1)));
  ASSERT_TRUE(executor.start_pickup_outside_approach(
      profile, {8U, 21U}, 40U, at_ms(2)));
  ASSERT_TRUE(executor.observe_owner_feedback(feedback(12U), at_ms(3)));
  ASSERT_TRUE(executor.observe_safety_gate(safety(1U), at_ms(3)));
  ASSERT_TRUE(executor.observe_localization_quality(localization(1U), at_ms(3)));

  // Four centimetres of transverse error lies inside the existing camera
  // correction envelope. Driving past the endpoint cannot remove that error.
  auto endpoint = profile.reviewed_alignment_pose;
  const double yaw = endpoint.yaw_rad;
  endpoint.x_m -= std::sin(yaw) * 0.04;
  endpoint.y_m += std::cos(yaw) * 0.04;
  ASSERT_TRUE(executor.observe_tracked_pose(pose(endpoint), at_ms(3)));
  static_cast<void>(executor.tick(at_ms(4)));
  EXPECT_EQ(State::kAwaitingStationaryProof, executor.tick(at_ms(5)).state);

  // A settling pose briefly moves four centimetres away along the line after
  // PARK. The terminal stopping command must remain latched until evidence fits.
  auto settling = endpoint;
  settling.x_m += std::cos(yaw) * 0.04;
  settling.y_m += std::sin(yaw) * 0.04;
  ASSERT_TRUE(executor.observe_tracked_pose(pose(settling), at_ms(6)));
  ASSERT_TRUE(executor.observe_owner_feedback(feedback(13U), at_ms(6)));
  const auto parked = executor.tick(at_ms(7));
  EXPECT_EQ(State::kAwaitingStationaryProof, parked.state);
  EXPECT_EQ(interfaces::msg::VehicleIntent::KIND_PARK, parked.intent.kind);
  ASSERT_TRUE(executor.observe_tracked_pose(pose(endpoint), at_ms(8)));
  ASSERT_TRUE(executor.observe_owner_feedback(feedback(14U), at_ms(8)));
  EXPECT_EQ(State::kSucceeded, executor.tick(at_ms(9)).state);
}

TEST(ConstrainedRetreatExecutor, PickupHandsOffHeadingInsideCameraCorrectionEnvelope)
{
  auto [vehicle, mission] = config();
  const auto profile = docking::make_docking_task_profile(
    vehicle, mission, 0U, docking::TransferMode::kPickup, 1U);
  Executor executor(vehicle, mission);

  ASSERT_TRUE(executor.activate(at_ms(1)));
  ASSERT_TRUE(executor.start_pickup_outside_approach(
      profile, {8U, 21U}, 40U, at_ms(2)));
  ASSERT_TRUE(executor.observe_owner_feedback(feedback(12U), at_ms(3)));
  ASSERT_TRUE(executor.observe_safety_gate(safety(1U), at_ms(3)));
  ASSERT_TRUE(executor.observe_localization_quality(localization(1U), at_ms(3)));
  auto camera_handoff = profile.reviewed_alignment_pose;
  // 本次现场在pre-dock实测约6.9度残差，仍小于YAML批准的12度D435i
  // 托盘外主动纠偏范围。定位进场必须在此停车，不能继续驶过目标。
  camera_handoff.yaw_rad += 0.12;
  ASSERT_LT(
    std::abs(0.12), mission.acceptance.pickup_correction_max_heading_error_rad);
  ASSERT_TRUE(executor.observe_tracked_pose(pose(camera_handoff), at_ms(3)));

  EXPECT_EQ(
    interfaces::msg::VehicleIntent::KIND_PARK,
    executor.tick(at_ms(4)).intent.kind);
  const auto handoff = executor.tick(at_ms(5));
  EXPECT_EQ(State::kAwaitingStationaryProof, handoff.state);
  EXPECT_EQ(interfaces::msg::VehicleIntent::KIND_PARK, handoff.intent.kind);
  EXPECT_FALSE(handoff.intent.kind == interfaces::msg::VehicleIntent::KIND_BASE_MOTION);
}

TEST(ConstrainedRetreatExecutor, PickupOutsideApproachUsesExistingDistanceToAlignBeforeCamera)
{
  auto [vehicle, mission] = config();
  const auto profile = docking::make_docking_task_profile(
    vehicle, mission, 0U, docking::TransferMode::kPickup, 1U);
  Executor executor(vehicle, mission);

  ASSERT_TRUE(executor.activate(at_ms(1)));
  ASSERT_TRUE(executor.start_pickup_outside_approach(
      profile, {8U, 21U}, 40U, at_ms(2)));

  // 使用已经出现在现场的Pivot退出位姿，并模拟每秒3度的有限舵轮响应。
  // 正常路径必须用Pivot到pre-dock的现有1.4 m收敛，不得依赖D435i先外退。
  double x = 0.29;
  double y = 8.62;
  double yaw = profile.nominal_dock_pose.yaw_rad + 0.030;
  double measured_speed = 0.0;
  double measured_steering = 0.0;
  constexpr double dt_s = 0.05;
  constexpr double steering_rate_rad_s =
    3.0 * 3.14159265358979323846 / 180.0;
  bool reached = false;

  auto current_pose = pose({x, y, yaw});
  auto initial_feedback = feedback(2U, 40U, measured_speed);
  initial_feedback.steering_angle_rad = measured_steering;
  ASSERT_TRUE(executor.observe_owner_feedback(initial_feedback, at_ms(3)));
  ASSERT_TRUE(executor.observe_safety_gate(safety(1U), at_ms(3)));
  ASSERT_TRUE(executor.observe_localization_quality(localization(1U), at_ms(3)));
  ASSERT_TRUE(executor.observe_tracked_pose(current_pose, at_ms(3)));
  EXPECT_EQ(
    interfaces::msg::VehicleIntent::KIND_PARK,
    executor.tick(at_ms(4)).intent.kind);

  for (std::uint64_t step = 1U; step <= 600U; ++step) {
    const auto now = at_ms(10 + static_cast<std::int64_t>(step * 50U));
    auto current_feedback = feedback(step + 2U, 40U, measured_speed);
    current_feedback.steering_angle_rad = measured_steering;
    ASSERT_TRUE(executor.observe_owner_feedback(current_feedback, now));
    ASSERT_TRUE(executor.observe_safety_gate(safety(step + 1U), now));
    ASSERT_TRUE(executor.observe_localization_quality(localization(step + 1U), now));
    ASSERT_TRUE(executor.observe_tracked_pose(pose({x, y, yaw}), now));

    const auto decision = executor.tick(now);
    ASSERT_NE(State::kManualReviewHold, decision.state) << decision.detail;
    if (decision.state == State::kAwaitingStationaryProof) {
      reached = true;
      break;
    }

    double commanded_speed = 0.0;
    double target_steering = measured_steering;
    if (decision.publish_intent &&
      decision.intent.kind == interfaces::msg::VehicleIntent::KIND_BASE_MOTION)
    {
      commanded_speed = decision.intent.linear_x_mps;
      target_steering = std::atan(
        decision.intent.angular_z_rad_s * vehicle.motion.effective_wheelbase_m /
        decision.intent.linear_x_mps);
    }
    const double steering_step = steering_rate_rad_s * dt_s;
    measured_steering += std::clamp(
      target_steering - measured_steering, -steering_step, steering_step);
    measured_speed = commanded_speed;
    yaw += measured_speed * std::tan(measured_steering) /
      vehicle.motion.effective_wheelbase_m * dt_s;
    x += measured_speed * std::cos(yaw) * dt_s;
    y += measured_speed * std::sin(yaw) * dt_s;
  }

  EXPECT_TRUE(reached);
  EXPECT_LE(
    std::hypot(x - profile.reviewed_alignment_pose.x_m,
      y - profile.reviewed_alignment_pose.y_m),
    mission.navigation.nav2.goal_xy_tolerance_m);
  EXPECT_LT(
    std::abs(std::atan2(
      std::sin(yaw - profile.reviewed_alignment_pose.yaw_rad),
      std::cos(yaw - profile.reviewed_alignment_pose.yaw_rad))),
    mission.acceptance.pickup_heading_limit_rad);
}

TEST(ConstrainedRetreatExecutor, CameraHandoffLateralErrorStaysBelowCurveAdmission)
{
  auto [vehicle, mission] = config();
  const auto profile = docking::make_docking_task_profile(
    vehicle, mission, 0U, docking::TransferMode::kPickup, 1U);
  const auto & target = profile.reviewed_alignment_pose;
  const double axis = std::atan2(target.y_m - profile.navigation_alignment_pose.y_m,
    target.x_m - profile.navigation_alignment_pose.x_m);
  for (const double lateral : {-0.14, -0.10, 0.10, 0.14}) {
    auto current = profile.navigation_alignment_pose;
    current.x_m -= lateral * std::sin(axis);
    current.y_m += lateral * std::cos(axis);
    current.yaw_rad = profile.nominal_dock_pose.yaw_rad;
    Executor executor(vehicle, mission);
    ASSERT_TRUE(executor.activate(at_ms(1)));
    ASSERT_TRUE(executor.start_pickup_outside_approach(profile, {8U, 21U}, 40U, at_ms(2)));
    double speed = 0.0;
    double steering = 0.0;
    bool completed = false;
    for (int tick = 0; tick < 1000; ++tick) {
      const auto now = at_ms(3 + 50 * tick);
      auto hw = feedback(12U + tick, 40U, speed);
      hw.steering_angle_rad = steering;
      ASSERT_TRUE(executor.observe_owner_feedback(hw, now));
      ASSERT_TRUE(executor.observe_safety_gate(safety(1U + tick), now));
      ASSERT_TRUE(executor.observe_localization_quality(localization(1U + tick), now));
      ASSERT_TRUE(executor.observe_tracked_pose(pose(current), now));
      const auto result = executor.tick(now);
      ASSERT_NE(result.state, State::kManualReviewHold) << result.detail << " initial=" << lateral
        << " tick=" << tick << " lateral=" << result.lateral_error_m
        << " heading=" << result.heading_error_rad << " progress=" << result.progress_m;
      if (result.state == State::kSucceeded) {
        completed = true;
        const double dx = current.x_m - target.x_m;
        const double dy = current.y_m - target.y_m;
        EXPECT_LT(std::abs(-dx * std::sin(axis) + dy * std::cos(axis)),
          mission.acceptance.pickup_correction_curve_max_lateral_error_m);
        break;
      }
      double requested_steering = 0.0;
      speed = 0.0;
      if (result.intent.kind == interfaces::msg::VehicleIntent::KIND_BASE_MOTION) {
        speed = result.intent.linear_x_mps;
        requested_steering = std::atan(result.intent.angular_z_rad_s *
          vehicle.motion.effective_wheelbase_m / speed);
      }
      const double step = 3.0 * std::acos(-1.0) / 180.0 * 0.05;
      steering += std::clamp(requested_steering - steering, -step, step);
      current.x_m += speed * std::cos(current.yaw_rad) * 0.05;
      current.y_m += speed * std::sin(current.yaw_rad) * 0.05;
      current.yaw_rad += speed * std::tan(steering) /
        vehicle.motion.effective_wheelbase_m * 0.05;
    }
    EXPECT_TRUE(completed);
  }
}

TEST(ConstrainedRetreatExecutor, PlacementSlowsForRealSteeringAndRecoversWithoutStopping)
{
  auto [vehicle, mission] = config();
  const auto profile = docking::make_docking_task_profile(
    vehicle, mission, 1U, docking::TransferMode::kDropoff, 2U);
  Executor executor(vehicle, mission);
  ASSERT_TRUE(executor.activate(at_ms(1)));
  ASSERT_TRUE(executor.start_dropoff_ingress(profile, {8U, 21U}, 40U, at_ms(2)));
  auto misaligned = feedback(12U);
  misaligned.steering_angle_rad = 0.17;
  ASSERT_TRUE(executor.observe_owner_feedback(misaligned, at_ms(3)));
  ASSERT_TRUE(executor.observe_safety_gate(safety(1U), at_ms(3)));
  ASSERT_TRUE(executor.observe_localization_quality(localization(1U), at_ms(3)));
  ASSERT_TRUE(executor.observe_tracked_pose(pose(profile.reviewed_alignment_pose), at_ms(3)));
  executor.tick(at_ms(4));
  const auto catching_up = executor.tick(at_ms(5));
  ASSERT_EQ(catching_up.state, State::kMoving);
  EXPECT_DOUBLE_EQ(catching_up.intent.linear_x_mps, -vehicle.motion.precision_speed_min_mps);
  auto aligned = feedback(13U);
  aligned.steering_angle_rad = std::atan(catching_up.intent.angular_z_rad_s *
    vehicle.motion.effective_wheelbase_m / catching_up.intent.linear_x_mps);
  ASSERT_TRUE(executor.observe_owner_feedback(aligned, at_ms(6)));
  const auto recovered = executor.tick(at_ms(7));
  EXPECT_EQ(recovered.state, State::kMoving);
  EXPECT_DOUBLE_EQ(recovered.intent.linear_x_mps, -vehicle.motion.precision_speed_max_mps);
  EXPECT_EQ(recovered.intent.kind, interfaces::msg::VehicleIntent::KIND_BASE_MOTION);
}

TEST(ConstrainedRetreatExecutor, DropoffIngressRechecksTransportHeightAfterParking)
{
  auto [vehicle, mission] = config();
  const auto profile = docking::make_docking_task_profile(
    vehicle, mission, 1U, docking::TransferMode::kDropoff, 2U);
  for (const bool after_start : {false, true}) {
    Executor executor(vehicle, mission);
    ASSERT_TRUE(executor.activate(at_ms(1)));
    ASSERT_TRUE(executor.start_dropoff_ingress(profile, {8U, 21U}, 40U, at_ms(2)));
    auto hw = feedback(12U);
    hw.fork_height_m = after_start ? vehicle.fork.transport_height_m : 0.19;
    ASSERT_TRUE(executor.observe_owner_feedback(hw, at_ms(3)));
    ASSERT_TRUE(executor.observe_safety_gate(safety(1U), at_ms(3)));
    ASSERT_TRUE(executor.observe_localization_quality(localization(1U), at_ms(3)));
    ASSERT_TRUE(executor.observe_tracked_pose(pose(profile.reviewed_alignment_pose), at_ms(3)));
    executor.tick(at_ms(4));
    if (after_start) {
      ASSERT_EQ(executor.tick(at_ms(5)).state, State::kMoving);
      hw.feedback_revision++;
      hw.fork_height_m = 0.19;
      ASSERT_TRUE(executor.observe_owner_feedback(hw, at_ms(6)));
    }
    const auto held = executor.tick(at_ms(7));
    EXPECT_EQ(held.state, State::kManualReviewHold);
    EXPECT_EQ(held.intent.kind, interfaces::msg::VehicleIntent::KIND_PARK);
    EXPECT_TRUE(held.task_preserved);
    EXPECT_FALSE(held.process_should_exit);
  }
}

TEST(ConstrainedRetreatExecutor, DropoffIngressContinuesFromCurrentPointOnReviewedLine)
{
  auto [vehicle, mission] = config();
  const auto profile = docking::make_docking_task_profile(
    vehicle, mission, 1U, docking::TransferMode::kDropoff, 2U);
  Executor executor(vehicle, mission);

  ASSERT_TRUE(executor.activate(at_ms(1)));
  ASSERT_TRUE(executor.start_dropoff_ingress(profile, {8U, 21U}, 40U, at_ms(2)));
  ASSERT_TRUE(executor.observe_owner_feedback(feedback(12U), at_ms(3)));
  ASSERT_TRUE(executor.observe_safety_gate(safety(1U), at_ms(3)));
  ASSERT_TRUE(executor.observe_localization_quality(localization(1U), at_ms(3)));
  auto current = profile.reviewed_alignment_pose;
  current.x_m += 0.25 *
    (profile.nominal_dock_pose.x_m - profile.reviewed_alignment_pose.x_m);
  current.y_m += 0.25 *
    (profile.nominal_dock_pose.y_m - profile.reviewed_alignment_pose.y_m);
  ASSERT_TRUE(executor.observe_tracked_pose(pose(current), at_ms(3)));

  EXPECT_EQ(
    interfaces::msg::VehicleIntent::KIND_PARK,
    executor.tick(at_ms(4)).intent.kind);
  const auto moving = executor.tick(at_ms(5));
  EXPECT_EQ(State::kMoving, moving.state);
  EXPECT_LT(moving.intent.linear_x_mps, 0.0);
}

TEST(ConstrainedRetreatExecutor, DropoffIngressAcceptsReviewedPostPivotLongitudinalOffset)
{
  auto [vehicle, mission] = config();
  for (const auto station : {2U, 3U}) {
    for (const bool localization_settled : {false, true}) {
      const auto profile = docking::make_docking_task_profile(
        vehicle, mission, station == 2U ? 1U : 3U, docking::TransferMode::kDropoff, station);
      const auto & start = profile.reviewed_alignment_pose;
      const auto & target = profile.nominal_dock_pose;
      const double length = std::hypot(target.x_m - start.x_m, target.y_m - start.y_m);
      const double ux = (target.x_m - start.x_m) / length;
      const double uy = (target.y_m - start.y_m) / length;
      auto current = start;
      const double offset = localization_settled ? 0.17 : 0.13;
      current.x_m -= offset * ux + 0.017 * uy;
      current.y_m += -offset * uy + 0.017 * ux;
      current.yaw_rad = std::atan2(uy, ux) - std::acos(-1.0);
      if (station == 2U) {
        current = localization_settled ?
          tjy_forklift_config::Pose2d{5.818238038605754, 2.8047706701449693, -1.6465183769446512} :
          tjy_forklift_config::Pose2d{5.782100094901925, 2.840031420055377, -1.6467028294663797};
      }
      Executor executor(vehicle, mission);
      ASSERT_TRUE(executor.activate(at_ms(1)));
      ASSERT_TRUE(executor.start_dropoff_ingress(profile, {8U, 21U}, 40U, at_ms(2)));
      double speed = 0.0;
      bool completed = false;
      for (int tick = 0; tick < 800; ++tick) {
        const auto time = at_ms(3 + tick * 50);
        ASSERT_TRUE(executor.observe_owner_feedback(feedback(12U + tick, 40U, speed), time));
        ASSERT_TRUE(executor.observe_safety_gate(safety(1U + tick), time));
        ASSERT_TRUE(executor.observe_localization_quality(localization(1U + tick), time));
        ASSERT_TRUE(executor.observe_tracked_pose(pose(current), time));
        const auto decision = executor.tick(time);
        ASSERT_NE(decision.state, State::kManualReviewHold);
        ASSERT_NE(decision.state, State::kAlignmentRequired);
        if (decision.state == State::kSucceeded) {
          completed = true;
          EXPECT_DOUBLE_EQ(speed, 0.0);
          EXPECT_LE(std::hypot(current.x_m - target.x_m, current.y_m - target.y_m),
            mission.acceptance.placement_center_tolerance_m);
          break;
        }
        speed = decision.intent.kind == interfaces::msg::VehicleIntent::KIND_BASE_MOTION ?
          decision.intent.linear_x_mps : 0.0;
        EXPECT_LE(speed, 0.0);
        current.x_m += speed * std::cos(current.yaw_rad) * 0.05;
        current.y_m += speed * std::sin(current.yaw_rad) * 0.05;
        if (decision.intent.kind == interfaces::msg::VehicleIntent::KIND_BASE_MOTION) {
          current.yaw_rad += decision.intent.angular_z_rad_s * 0.05;
        }
      }
      EXPECT_TRUE(completed);
    }
  }
}


// Exercise the configured placement lane with steering lag and stale pose delivery.
TEST(ConstrainedRetreatExecutor, ReverseCorrectionConvergesWithSteeringLagAndDelayedPose)
{
  auto [vehicle, mission] = config();
  for (const auto station : {2U, 3U}) {
    for (const double lateral : {-0.02, -0.015, 0.0, 0.015, 0.02}) {
      for (const double yaw_error : {-0.015, 0.0, 0.015}) {
        for (const int delay_ticks : {0, 10}) {
          SCOPED_TRACE(::testing::Message() << station << ":" << lateral << ":" <<
            yaw_error << ":delay=" << delay_ticks);
          const auto profile = docking::make_docking_task_profile(
            vehicle, mission, station == 2U ? 1U : 3U,
            docking::TransferMode::kDropoff, station);
          const auto & start = profile.reviewed_alignment_pose;
          const auto & target = profile.nominal_dock_pose;
          const double axis = std::atan2(target.y_m - start.y_m, target.x_m - start.x_m);
          auto current = start;
          current.x_m -= 0.15 * std::cos(axis) + lateral * std::sin(axis);
          current.y_m += -0.15 * std::sin(axis) + lateral * std::cos(axis);
          current.yaw_rad = axis - std::acos(-1.0) + yaw_error;
          std::vector<tjy_forklift_config::Pose2d> history(delay_ticks + 1, current);
          Executor executor(vehicle, mission);
          ASSERT_TRUE(executor.activate(at_ms(1)));
          ASSERT_TRUE(executor.start_dropoff_ingress(profile, {8U, 21U}, 40U, at_ms(2)));
          double speed = 0.0, steering = 0.0;
          bool completed = false;
          for (int tick = 0; tick < 1000; ++tick) {
            const auto now = at_ms(3 + tick * 50);
            auto hw = feedback(12U + tick, 40U, speed);
            hw.steering_angle_rad = steering;
            ASSERT_TRUE(executor.observe_owner_feedback(hw, now));
            ASSERT_TRUE(executor.observe_safety_gate(safety(1U + tick), now));
            ASSERT_TRUE(executor.observe_localization_quality(localization(1U + tick), now));
            ASSERT_TRUE(executor.observe_tracked_pose(pose(history[history.size()-1-delay_ticks]), now));
            const auto decision = executor.tick(now);
            ASSERT_NE(decision.state, State::kManualReviewHold) << decision.detail << " tick=" << tick << " pose=" << current.x_m << "," << current.y_m << "," << current.yaw_rad;
            ASSERT_NE(decision.state, State::kAlignmentRequired) << decision.detail;
            if (decision.state == State::kSucceeded) {
              completed = true;
              EXPECT_LE(std::hypot(current.x_m-target.x_m, current.y_m-target.y_m),
                mission.acceptance.placement_center_tolerance_m);
              EXPECT_LE(std::abs(std::atan2(std::sin(current.yaw_rad-target.yaw_rad),
                std::cos(current.yaw_rad-target.yaw_rad))),
                mission.acceptance.placement_yaw_tolerance_rad);
              EXPECT_DOUBLE_EQ(speed, 0.0);
              break;
            }
            double target_steering = 0.0;
            speed = 0.0;
            if (decision.intent.kind == interfaces::msg::VehicleIntent::KIND_BASE_MOTION) {
              speed = decision.intent.linear_x_mps;
              target_steering = std::atan(decision.intent.angular_z_rad_s *
                vehicle.motion.effective_wheelbase_m / speed);
            }
            EXPECT_LE(speed, 0.0);
            EXPECT_LE(std::abs(speed), vehicle.motion.precision_speed_max_mps);
            EXPECT_LE(std::abs(target_steering),
              vehicle.motion.docking_correction_steering_limit_deg * std::acos(-1.0)/180.0 + 1e-12);
            const double step = 3.0 * std::acos(-1.0)/180.0 * 0.05;
            steering += std::clamp(target_steering-steering, -step, step);
            current.x_m += speed * std::cos(current.yaw_rad) * 0.05;
            current.y_m += speed * std::sin(current.yaw_rad) * 0.05;
            current.yaw_rad += speed * std::tan(steering) /
              vehicle.motion.effective_wheelbase_m * 0.05;
            history.push_back(current);
          }
          EXPECT_TRUE(completed);
        }
      }
    }
  }
}

TEST(ConstrainedRetreatExecutor, PostPivotIngressClosesFieldOffsetWithDelayedSteering)
{
  auto [vehicle, mission] = config();
  // The 2026-11-17 handoff stopped with 6.2 cm transverse error and
  // -0.0382 rad heading error. Check both signs at both placement stations.
  for (const auto station : {2U, 3U}) {
    for (const double lateral : {-0.071, -0.062, 0.062, 0.071}) {
      for (const double yaw_error : {-0.0382, 0.0, 0.0382}) {
        SCOPED_TRACE(::testing::Message() << station << ":" << lateral << ":" << yaw_error);
        const auto profile = docking::make_docking_task_profile(
          vehicle, mission, station == 2U ? 1U : 3U,
          docking::TransferMode::kDropoff, station);
        const auto & start = profile.reviewed_alignment_pose;
        const auto & target = profile.nominal_dock_pose;
        const double axis = std::atan2(target.y_m - start.y_m, target.x_m - start.x_m);
        auto current = start;
        current.x_m -= 0.025 * std::cos(axis) + lateral * std::sin(axis);
        current.y_m += -0.025 * std::sin(axis) + lateral * std::cos(axis);
        current.yaw_rad += yaw_error;
        std::vector<tjy_forklift_config::Pose2d> history(11, current);
        Executor executor(vehicle, mission);
        ASSERT_TRUE(executor.activate(at_ms(1)));
        ASSERT_TRUE(executor.start_dropoff_ingress(profile, {8U, 21U}, 40U, at_ms(2)));
        double speed = 0.0;
        double steering = 0.0;
        bool completed = false;
        for (int tick = 0; tick < 1600; ++tick) {
          const auto now = at_ms(3 + tick * 50);
          auto hw = feedback(12U + tick, 40U, speed);
          hw.steering_angle_rad = steering;
          ASSERT_TRUE(executor.observe_owner_feedback(hw, now));
          ASSERT_TRUE(executor.observe_safety_gate(safety(1U + tick), now));
          ASSERT_TRUE(executor.observe_localization_quality(localization(1U + tick), now));
          ASSERT_TRUE(executor.observe_tracked_pose(pose(history[history.size() - 11]), now));
          const auto decision = executor.tick(now);
          ASSERT_NE(decision.state, State::kManualReviewHold) << decision.detail;
          ASSERT_NE(decision.state, State::kAlignmentRequired)
            << "tick=" << tick << " lateral=" << decision.lateral_error_m
            << " heading=" << decision.heading_error_rad;
          if (decision.state == State::kSucceeded) {
            completed = true;
            EXPECT_DOUBLE_EQ(speed, 0.0);
            EXPECT_LE(std::hypot(current.x_m - target.x_m, current.y_m - target.y_m),
              mission.acceptance.placement_center_tolerance_m);
            EXPECT_LE(std::abs(std::atan2(std::sin(current.yaw_rad - target.yaw_rad),
              std::cos(current.yaw_rad - target.yaw_rad))),
              mission.acceptance.placement_yaw_tolerance_rad);
            break;
          }
          double target_steering = 0.0;
          speed = 0.0;
          if (decision.intent.kind == interfaces::msg::VehicleIntent::KIND_BASE_MOTION) {
            speed = decision.intent.linear_x_mps;
            target_steering = std::atan(decision.intent.angular_z_rad_s *
              vehicle.motion.effective_wheelbase_m / speed);
          }
          const double steering_step = 3.0 * std::acos(-1.0) / 180.0 * 0.05;
          steering += std::clamp(target_steering - steering, -steering_step, steering_step);
          current.x_m += speed * std::cos(current.yaw_rad) * 0.05;
          current.y_m += speed * std::sin(current.yaw_rad) * 0.05;
          current.yaw_rad += speed * std::tan(steering) /
            vehicle.motion.effective_wheelbase_m * 0.05;
          history.push_back(current);
        }
        EXPECT_TRUE(completed);
      }
    }
  }
}

TEST(ConstrainedRetreatExecutor, DropoffUsesConfiguredPlacementTolerance)
{
  auto [vehicle, mission] = config();
  const auto profile = docking::make_docking_task_profile(
    vehicle, mission, 1U, docking::TransferMode::kDropoff, 2U);
  for (const bool outside_corridor : {false, true}) {
    Executor executor(vehicle, mission);
    ASSERT_TRUE(executor.activate(at_ms(1)));
    ASSERT_TRUE(executor.start_dropoff_ingress(profile, {8U, 21U}, 40U, at_ms(2)));
    ASSERT_TRUE(executor.observe_owner_feedback(feedback(12U), at_ms(3)));
    ASSERT_TRUE(executor.observe_safety_gate(safety(1U), at_ms(3)));
    ASSERT_TRUE(executor.observe_localization_quality(localization(1U), at_ms(3)));
    const double axis = std::atan2(profile.nominal_dock_pose.y_m-profile.reviewed_alignment_pose.y_m,
      profile.nominal_dock_pose.x_m-profile.reviewed_alignment_pose.x_m);
    auto current = profile.nominal_dock_pose;
    const double lateral = mission.acceptance.placement_center_tolerance_m +
      (outside_corridor ? 0.001 : -0.001);
    current.x_m -= lateral * std::sin(axis);
    current.y_m += lateral * std::cos(axis);
    ASSERT_TRUE(executor.observe_tracked_pose(pose(current), at_ms(3)));
    executor.tick(at_ms(4));
    const auto result = executor.tick(at_ms(5));
    EXPECT_NE(result.state, State::kSucceeded);
    if (outside_corridor) {
      EXPECT_NE(result.state, State::kAwaitingStationaryProof);
      EXPECT_EQ(result.state, State::kAlignmentRequired);
      EXPECT_EQ(result.intent.kind, interfaces::msg::VehicleIntent::KIND_PARK);
    } else {
      EXPECT_EQ(result.state, State::kAwaitingStationaryProof);
      ASSERT_TRUE(executor.observe_owner_feedback(feedback(13U), at_ms(6)));
      EXPECT_EQ(executor.tick(at_ms(7)).state, State::kSucceeded);
    }
  }
}

TEST(ConstrainedRetreatExecutor, PlacementLaneContractsToConfiguredFinalTolerance)
{
  auto [vehicle, mission] = config();
  for (const auto station : {2U, 3U}) {
    const auto profile = docking::make_docking_task_profile(
      vehicle, mission, station == 2U ? 1U : 3U,
      docking::TransferMode::kDropoff, station);
    const auto & start = profile.reviewed_alignment_pose;
    const auto & target = profile.nominal_dock_pose;
    const double length = std::hypot(target.x_m - start.x_m, target.y_m - start.y_m);
    const double axis = std::atan2(target.y_m - start.y_m, target.x_m - start.x_m);
    for (const double fraction : {0.0, 0.5, 1.0}) {
      for (const bool outside : {false, true}) {
        SCOPED_TRACE(::testing::Message() << station << ":" << fraction << ":" << outside);
        const double bound = mission.acceptance.placement_center_tolerance_m +
          (1.0 - fraction) * (mission.acceptance.pickup_initial_pivot_axis_admission_m -
          mission.acceptance.placement_center_tolerance_m);
        const double lateral = bound + (outside ? 0.001 : -0.001);
        auto current = start;
        current.x_m += fraction * length * std::cos(axis) - lateral * std::sin(axis);
        current.y_m += fraction * length * std::sin(axis) + lateral * std::cos(axis);
        Executor executor(vehicle, mission);
        ASSERT_TRUE(executor.activate(at_ms(1)));
        ASSERT_TRUE(executor.start_dropoff_ingress(profile, {8U, 21U}, 40U, at_ms(2)));
        ASSERT_TRUE(executor.observe_owner_feedback(feedback(12U), at_ms(3)));
        ASSERT_TRUE(executor.observe_safety_gate(safety(1U), at_ms(3)));
        ASSERT_TRUE(executor.observe_localization_quality(localization(1U), at_ms(3)));
        ASSERT_TRUE(executor.observe_tracked_pose(pose(current), at_ms(3)));
        executor.tick(at_ms(4));
        const auto decision = executor.tick(at_ms(5));
        if (outside) {
          EXPECT_EQ(State::kAlignmentRequired, decision.state);
          EXPECT_EQ(interfaces::msg::VehicleIntent::KIND_PARK, decision.intent.kind);
        } else {
          EXPECT_EQ(fraction == 1.0 ? State::kAwaitingStationaryProof : State::kMoving,
            decision.state);
        }
      }
    }
  }
}

TEST(ConstrainedRetreatExecutor, EmptyReverseDoesNotSteerFurtherOutNearHeadingBoundary)
{
  auto [vehicle, mission] = config();
  const double pi = std::acos(-1.0);
  for (const double sign : {-1.0, 1.0}) {
    Executor executor(vehicle, mission);
    ASSERT_TRUE(executor.activate(at_ms(1)));
    ASSERT_TRUE(executor.start_reverse_positioning(
        {0.0, 0.0, pi}, {1.0, 0.0, pi}, {8U, 21U}, 40U, at_ms(2)));
    ASSERT_TRUE(executor.observe_owner_feedback(feedback(12U), at_ms(3)));
    ASSERT_TRUE(executor.observe_safety_gate(safety(1U), at_ms(3)));
    ASSERT_TRUE(executor.observe_localization_quality(localization(1U), at_ms(3)));
    // Field tail: 18cm left, ~1cm transverse error, yaw approaching 3 degrees.
    ASSERT_TRUE(executor.observe_tracked_pose(
        pose({0.82, -sign * 0.01, pi + sign * 0.049}), at_ms(3)));
    EXPECT_EQ(executor.tick(at_ms(4)).intent.kind,
      interfaces::msg::VehicleIntent::KIND_PARK);
    const auto moving = executor.tick(at_ms(5));
    ASSERT_EQ(moving.state, State::kMoving);
    EXPECT_LT(moving.intent.linear_x_mps, 0.0);
    EXPECT_LE(moving.intent.angular_z_rad_s * sign, 0.0);
    EXPECT_DOUBLE_EQ(mission.acceptance.placement_yaw_tolerance_rad,
      0.05235987755982989);
  }
}

TEST(ConstrainedRetreatExecutor, ReviewedReverseNearLimitPreparesOppositeWheelBeforeMotion)
{
  auto [vehicle, mission] = config();
  const double pi = std::acos(-1.0);
  Executor executor(vehicle, mission);
  ASSERT_TRUE(executor.activate(at_ms(1)));
  ASSERT_TRUE(executor.start_reverse_positioning(
      {0.0, 0.0, pi}, {1.0, 0.0, pi}, {8U, 21U}, 40U, at_ms(2)));
  auto hw = feedback(12U);
  hw.steering_angle_rad = -0.17;
  ASSERT_TRUE(executor.observe_owner_feedback(hw, at_ms(3)));
  ASSERT_TRUE(executor.observe_safety_gate(safety(1U), at_ms(3)));
  ASSERT_TRUE(executor.observe_localization_quality(localization(1U), at_ms(3)));
  ASSERT_TRUE(executor.observe_tracked_pose(pose({0.82, -0.01, pi + 0.049}), at_ms(3)));
  EXPECT_EQ(executor.tick(at_ms(4)).intent.kind, interfaces::msg::VehicleIntent::KIND_PARK);
  // Healthy zero wheel speed alone does not replace Safety's continuous-stop
  // evidence. Remain parked until that independent confirmation is current.
  EXPECT_EQ(executor.tick(at_ms(5)).intent.kind, interfaces::msg::VehicleIntent::KIND_PARK);
  auto gate = safety(2U);
  gate.stationary = true;
  ASSERT_TRUE(executor.observe_safety_gate(gate, at_ms(6)));
  const auto preparing = executor.tick(at_ms(7));
  ASSERT_EQ(preparing.intent.kind, interfaces::msg::VehicleIntent::KIND_STEERING_PREPARATION);
  EXPECT_DOUBLE_EQ(preparing.intent.linear_x_mps, 0.0);
  EXPECT_DOUBLE_EQ(preparing.intent.angular_z_rad_s, 0.0);
  EXPECT_TRUE(preparing.task_preserved);
  hw.feedback_revision++;
  hw.steering_angle_rad = 0.0;
  ASSERT_TRUE(executor.observe_owner_feedback(hw, at_ms(8)));
  const auto moving = executor.tick(at_ms(9));
  EXPECT_EQ(moving.state, State::kMoving);
  EXPECT_LT(moving.intent.linear_x_mps, 0.0);
}

TEST(ConstrainedRetreatExecutor, FieldParkingTailCompletesWithOppositeWheelAndDelayedPose)
{
  auto [vehicle, mission] = config();
  const double pi = std::acos(-1.0);
  // Reproduce the final 18 cm with a wheel left at 10 degrees, 2.8 degree
  // lane-heading error and 250 ms localization delay; mirror the geometry to
  // reject a sign-specific fix. The original 3 cm / 3 degree limits remain.
  for (const double sign : {-1.0, 1.0}) {
    Executor executor(vehicle, mission);
    ASSERT_TRUE(executor.activate(at_ms(1)));
    ASSERT_TRUE(executor.start_reverse_positioning(
        {0.0, 0.0, pi}, {1.0, 0.0, pi}, {8U, 21U}, 40U, at_ms(2)));
    tjy_forklift_config::Pose2d current{0.82, -sign * 0.01, pi + sign * 0.0505};
    std::vector<tjy_forklift_config::Pose2d> history(5U, current);
    double steering = -sign * 0.174;
    double speed = 0.0;
    double moving_elapsed_s = 0.0;
    bool completed = false;
    for (int tick = 0; tick < 1000; ++tick) {
      const auto now = at_ms(3 + 50 * tick);
      auto hw = feedback(12U + tick, 40U, speed);
      hw.steering_angle_rad = steering;
      auto gate = safety(1U + tick);
      gate.stationary = speed == 0.0;
      ASSERT_TRUE(executor.observe_owner_feedback(hw, now));
      ASSERT_TRUE(executor.observe_safety_gate(gate, now));
      ASSERT_TRUE(executor.observe_localization_quality(localization(1U + tick), now));
      auto reported = current;
      // The second field tail stayed almost straight while localization yaw
      // converged another ~0.1 degree. Merely zeroing adverse steering leaves
      // no margin; the controller must actively restore lane heading.
      reported.yaw_rad += sign * std::min(0.004, moving_elapsed_s * 0.001);
      history.push_back(reported);
      ASSERT_TRUE(executor.observe_tracked_pose(pose(history[history.size() - 6U]), now));
      const auto result = executor.tick(now);
      ASSERT_NE(result.state, State::kManualReviewHold) << result.detail << " tick=" << tick <<
        " yaw_error=" << result.heading_error_rad << " remaining=" << result.distance_remaining_m;
      if (result.state == State::kSucceeded) {
        completed = true;
        EXPECT_LE(std::hypot(current.x_m - 1.0, current.y_m),
          mission.navigation.nav2.goal_xy_tolerance_m);
        break;
      }
      double requested_steering = 0.0;
      speed = 0.0;
      if (result.intent.kind == interfaces::msg::VehicleIntent::KIND_BASE_MOTION) {
        moving_elapsed_s += 0.05;
        speed = result.intent.linear_x_mps;
        requested_steering = std::atan(result.intent.angular_z_rad_s *
          vehicle.motion.effective_wheelbase_m / speed);
      } else if (result.intent.kind ==
        interfaces::msg::VehicleIntent::KIND_STEERING_PREPARATION)
      {
        requested_steering = result.intent.steering_target_rad;
      }
      const double steering_step = 3.0 * pi / 180.0 * 0.05;
      steering += std::clamp(requested_steering - steering, -steering_step, steering_step);
      current.x_m += speed * std::cos(current.yaw_rad) * 0.05;
      current.y_m += speed * std::sin(current.yaw_rad) * 0.05;
      current.yaw_rad += speed * std::tan(steering) /
        vehicle.motion.effective_wheelbase_m * 0.05;
    }
    EXPECT_TRUE(completed);
  }
}

TEST(ConstrainedRetreatExecutor, FinalParkingUsesSameReviewedReversePrimitive)
{
  auto [vehicle, mission] = config();
  const auto & approach = mission.station_4.return_approach_pose;
  const auto & final_pose = mission.station_4.navigation_pose;
  const double reverse_yaw = std::atan2(
    approach.y_m - final_pose.y_m, approach.x_m - final_pose.x_m);
  const tjy_forklift_config::Pose2d start{
    approach.x_m, approach.y_m, reverse_yaw};
  const tjy_forklift_config::Pose2d target{
    final_pose.x_m, final_pose.y_m, reverse_yaw};
  Executor executor(vehicle, mission);

  ASSERT_TRUE(executor.activate(at_ms(1)));
  ASSERT_TRUE(executor.start_reverse_positioning(
      start, target, {8U, 21U}, 40U, at_ms(2)));
  ASSERT_TRUE(executor.observe_owner_feedback(feedback(12U), at_ms(3)));
  ASSERT_TRUE(executor.observe_safety_gate(safety(1U), at_ms(3)));
  ASSERT_TRUE(executor.observe_localization_quality(localization(1U), at_ms(3)));
  ASSERT_TRUE(executor.observe_tracked_pose(pose(start), at_ms(3)));

  EXPECT_EQ(
    interfaces::msg::VehicleIntent::KIND_PARK,
    executor.tick(at_ms(4)).intent.kind);
  const auto moving = executor.tick(at_ms(5));
  ASSERT_EQ(State::kMoving, moving.state);
  EXPECT_LT(moving.intent.linear_x_mps, 0.0);

  ASSERT_TRUE(executor.observe_tracked_pose(pose(target), at_ms(6)));
  ASSERT_TRUE(executor.observe_owner_feedback(feedback(13U), at_ms(6)));
  EXPECT_EQ(State::kAwaitingStationaryProof, executor.tick(at_ms(7)).state);
  ASSERT_TRUE(executor.observe_owner_feedback(feedback(14U), at_ms(8)));
  EXPECT_EQ(State::kSucceeded, executor.tick(at_ms(9)).state);
  EXPECT_TRUE(executor.release_goal({8U, 21U}, at_ms(10)));
}

TEST(ConstrainedRetreatExecutor, FinalParkingCorrectsAdmittedHeadingWithoutOpenLoopProjection)
{
  auto [vehicle, mission] = config();
  for (const double heading_error : {-0.04, 0.04}) {
    tjy_forklift_config::Pose2d start{0.051, 10.695, 0.0};
    auto target = mission.station_4.navigation_pose;
    const double distance = std::hypot(start.x_m - target.x_m, start.y_m - target.y_m);
    start.yaw_rad = std::atan2(start.y_m - target.y_m, start.x_m - target.x_m);
    target.yaw_rad = start.yaw_rad;
    auto current = start;
    current.yaw_rad += heading_error;
    EXPECT_GT(std::abs(distance * std::sin(heading_error)),
      mission.acceptance.pickup_lateral_tolerance_m);
    EXPECT_LT(std::abs(heading_error), mission.acceptance.placement_yaw_tolerance_rad);
    Executor executor(vehicle, mission);
    ASSERT_TRUE(executor.activate(at_ms(1)));
    ASSERT_TRUE(executor.start_reverse_positioning(start, target, {8U, 21U}, 40U, at_ms(2)));
    double speed = 0.0;
    double steering = 0.0;
    bool completed = false;
    for (int tick = 0; tick < 1000; ++tick) {
      const auto now = at_ms(3 + 50 * tick);
      auto hw = feedback(12U + tick, 40U, speed);
      hw.steering_angle_rad = steering;
      ASSERT_TRUE(executor.observe_owner_feedback(hw, now));
      ASSERT_TRUE(executor.observe_safety_gate(safety(1U + tick), now));
      ASSERT_TRUE(executor.observe_localization_quality(localization(1U + tick), now));
      ASSERT_TRUE(executor.observe_tracked_pose(pose(current), now));
      const auto result = executor.tick(now);
      ASSERT_NE(result.state, State::kManualReviewHold) << result.detail;
      if (result.state == State::kSucceeded) {
        completed = true;
        EXPECT_DOUBLE_EQ(speed, 0.0);
        break;
      }
      double requested_steering = 0.0;
      speed = 0.0;
      if (result.intent.kind == interfaces::msg::VehicleIntent::KIND_BASE_MOTION) {
        speed = result.intent.linear_x_mps;
        requested_steering = std::atan(result.intent.angular_z_rad_s *
          vehicle.motion.effective_wheelbase_m / speed);
      }
      const double steering_step = 3.0 * std::acos(-1.0) / 180.0 * 0.05;
      steering += std::clamp(requested_steering - steering, -steering_step, steering_step);
      current.x_m += speed * std::cos(current.yaw_rad) * 0.05;
      current.y_m += speed * std::sin(current.yaw_rad) * 0.05;
      current.yaw_rad += speed * std::tan(steering) /
        vehicle.motion.effective_wheelbase_m * 0.05;
    }
    EXPECT_TRUE(completed);
  }
}

TEST(ConstrainedRetreatExecutor, AlreadyReachedEmptyParkingRequiresFreshStopWithoutTraction)
{
  auto [vehicle, mission] = config();
  const auto target = mission.station_4.navigation_pose;
  Executor executor(vehicle, mission);
  ASSERT_TRUE(executor.activate(at_ms(1)));
  ASSERT_TRUE(executor.start_reverse_positioning(
      target, target, {8U, 21U}, 40U, at_ms(2)));
  ASSERT_TRUE(executor.observe_owner_feedback(feedback(12U), at_ms(3)));
  ASSERT_TRUE(executor.observe_safety_gate(safety(1U), at_ms(3)));
  ASSERT_TRUE(executor.observe_localization_quality(localization(1U), at_ms(3)));
  ASSERT_TRUE(executor.observe_tracked_pose(pose(target), at_ms(3)));
  EXPECT_EQ(executor.tick(at_ms(4)).intent.kind, interfaces::msg::VehicleIntent::KIND_PARK);
  EXPECT_EQ(executor.tick(at_ms(5)).state, State::kAwaitingStationaryProof);
  ASSERT_TRUE(executor.observe_owner_feedback(feedback(13U), at_ms(6)));
  const auto stopped = executor.tick(at_ms(7));
  EXPECT_EQ(stopped.state, State::kSucceeded);
  EXPECT_EQ(stopped.intent.kind, interfaces::msg::VehicleIntent::KIND_PARK);
}

TEST(ConstrainedRetreatExecutor, SafetyHoldPreservesDesiredDirectionForSoleOwnerGate)
{
  auto [vehicle, mission] = config();
  const auto goal = goal_for(vehicle, mission);
  const auto profile = docking::make_docking_task_profile(
    vehicle, mission, 1U, docking::TransferMode::kDropoff, 2U);
  Executor executor(vehicle, mission);
  ASSERT_TRUE(executor.activate(at_ms(1)));
  ASSERT_TRUE(executor.start(profile, goal, 40U, at_ms(2)));
  ASSERT_TRUE(executor.observe_owner_feedback(feedback(12U), at_ms(3)));
  ASSERT_TRUE(executor.observe_safety_gate(safety(1U, false), at_ms(3)));
  ASSERT_TRUE(executor.observe_localization_quality(localization(1U), at_ms(3)));
  ASSERT_TRUE(executor.observe_tracked_pose(
    pose(after_fork_clearance(profile)), at_ms(3)));

  executor.tick(at_ms(4));
  const auto held = executor.tick(at_ms(5));
  EXPECT_EQ(State::kOperationalHold, held.state);
  EXPECT_TRUE(held.publish_intent);
  EXPECT_EQ(interfaces::msg::VehicleIntent::KIND_BASE_MOTION, held.intent.kind);
  EXPECT_GT(held.intent.linear_x_mps, 0.0);
  EXPECT_TRUE(held.task_preserved);
  EXPECT_FALSE(held.process_should_exit);

  ASSERT_TRUE(executor.observe_safety_gate(safety(2U, true), at_ms(6)));
  EXPECT_EQ(State::kMoving, executor.tick(at_ms(7)).state);
}

TEST(ConstrainedRetreatExecutor, SafetyHoldDoesNotConsumeActionWatchdog)
{
  auto [vehicle, mission] = config();
  mission.docking_runtime.precision_action_timeout_s = 0.10;
  const auto goal = goal_for(vehicle, mission);
  const auto profile = docking::make_docking_task_profile(
    vehicle, mission, 1U, docking::TransferMode::kDropoff, 2U);
  Executor executor(vehicle, mission);
  ASSERT_TRUE(executor.activate(at_ms(1)));
  ASSERT_TRUE(executor.start(profile, goal, 40U, at_ms(2)));
  ASSERT_TRUE(executor.observe_owner_feedback(feedback(12U), at_ms(3)));
  ASSERT_TRUE(executor.observe_safety_gate(safety(1U, false), at_ms(3)));
  ASSERT_TRUE(executor.observe_localization_quality(localization(1U), at_ms(3)));
  ASSERT_TRUE(executor.observe_tracked_pose(
    pose(after_fork_clearance(profile)), at_ms(3)));
  static_cast<void>(executor.tick(at_ms(4)));
  EXPECT_EQ(State::kOperationalHold, executor.tick(at_ms(150)).state);

  ASSERT_TRUE(executor.observe_owner_feedback(feedback(13U), at_ms(151)));
  ASSERT_TRUE(executor.observe_safety_gate(safety(2U, true), at_ms(151)));
  ASSERT_TRUE(executor.observe_localization_quality(localization(2U), at_ms(151)));
  ASSERT_TRUE(executor.observe_tracked_pose(
    pose(after_fork_clearance(profile)), at_ms(151)));
  EXPECT_EQ(State::kMoving, executor.tick(at_ms(152)).state);
}

TEST(ConstrainedRetreatExecutor, FeedbackGapAfterMotionParksThenResumesFromCurrentPose)
{
  auto [vehicle, mission] = config();
  const auto goal = goal_for(vehicle, mission);
  const auto profile = docking::make_docking_task_profile(
    vehicle, mission, 1U, docking::TransferMode::kDropoff, 2U);
  Executor executor(vehicle, mission);
  ASSERT_TRUE(executor.activate(at_ms(1)));
  ASSERT_TRUE(executor.start(profile, goal, 40U, at_ms(2)));
  ASSERT_TRUE(executor.observe_owner_feedback(feedback(12U), at_ms(3)));
  ASSERT_TRUE(executor.observe_safety_gate(safety(1U), at_ms(3)));
  ASSERT_TRUE(executor.observe_localization_quality(localization(1U), at_ms(3)));
  ASSERT_TRUE(executor.observe_tracked_pose(
    pose(after_fork_clearance(profile)), at_ms(3)));
  static_cast<void>(executor.tick(at_ms(4)));
  ASSERT_EQ(State::kMoving, executor.tick(at_ms(5)).state);

  const auto stale = executor.tick(at_ms(800));
  EXPECT_EQ(State::kOperationalHold, stale.state);
  EXPECT_EQ(interfaces::msg::VehicleIntent::KIND_PARK, stale.intent.kind);

  auto current = after_fork_clearance(profile);
  current.x_m += 0.25 *
    (profile.retreat_clear_pose.x_m - current.x_m);
  current.y_m += 0.25 *
    (profile.retreat_clear_pose.y_m - current.y_m);
  ASSERT_TRUE(executor.observe_owner_feedback(feedback(13U), at_ms(801)));
  ASSERT_TRUE(executor.observe_safety_gate(safety(2U), at_ms(801)));
  ASSERT_TRUE(executor.observe_localization_quality(localization(2U), at_ms(801)));
  ASSERT_TRUE(executor.observe_tracked_pose(pose(current), at_ms(801)));
  EXPECT_EQ(State::kMoving, executor.tick(at_ms(802)).state);
}

TEST(ConstrainedRetreatExecutor, TransientOwnerHealthAfterMotionParksAndRecovers)
{
  auto [vehicle, mission] = config();
  const auto goal = goal_for(vehicle, mission);
  const auto profile = docking::make_docking_task_profile(
    vehicle, mission, 1U, docking::TransferMode::kDropoff, 2U);
  Executor executor(vehicle, mission);
  ASSERT_TRUE(executor.activate(at_ms(1)));
  ASSERT_TRUE(executor.start(profile, goal, 40U, at_ms(2)));
  ASSERT_TRUE(executor.observe_owner_feedback(feedback(12U), at_ms(3)));
  ASSERT_TRUE(executor.observe_safety_gate(safety(1U), at_ms(3)));
  ASSERT_TRUE(executor.observe_localization_quality(localization(1U), at_ms(3)));
  ASSERT_TRUE(executor.observe_tracked_pose(
    pose(after_fork_clearance(profile)), at_ms(3)));
  static_cast<void>(executor.tick(at_ms(4)));
  ASSERT_EQ(State::kMoving, executor.tick(at_ms(5)).state);

  auto transient = feedback(13U);
  transient.transient_health_reasons = 1U;
  EXPECT_FALSE(executor.observe_owner_feedback(transient, at_ms(6)));
  const auto held = executor.tick(at_ms(7));
  EXPECT_EQ(State::kOperationalHold, held.state);
  EXPECT_EQ(interfaces::msg::VehicleIntent::KIND_PARK, held.intent.kind);

  ASSERT_TRUE(executor.observe_owner_feedback(feedback(14U), at_ms(8)));
  ASSERT_TRUE(executor.observe_safety_gate(safety(2U), at_ms(8)));
  ASSERT_TRUE(executor.observe_localization_quality(localization(2U), at_ms(8)));
  ASSERT_TRUE(executor.observe_tracked_pose(
    pose(after_fork_clearance(profile)), at_ms(8)));
  EXPECT_EQ(State::kMoving, executor.tick(at_ms(9)).state);
}

TEST(ConstrainedRetreatExecutor, NonFiniteValidOwnerFeedbackCannotContinueMotion)
{
  auto [vehicle, mission] = config();
  const auto goal = goal_for(vehicle, mission);
  const auto profile = docking::make_docking_task_profile(
    vehicle, mission, 1U, docking::TransferMode::kDropoff, 2U);
  Executor executor(vehicle, mission);
  ASSERT_TRUE(executor.activate(at_ms(1)));
  ASSERT_TRUE(executor.start(profile, goal, 40U, at_ms(2)));
  ASSERT_TRUE(executor.observe_owner_feedback(feedback(12U), at_ms(3)));
  ASSERT_TRUE(executor.observe_safety_gate(safety(1U), at_ms(3)));
  ASSERT_TRUE(executor.observe_localization_quality(localization(1U), at_ms(3)));
  ASSERT_TRUE(executor.observe_tracked_pose(
    pose(after_fork_clearance(profile)), at_ms(3)));
  static_cast<void>(executor.tick(at_ms(4)));
  ASSERT_EQ(State::kMoving, executor.tick(at_ms(5)).state);

  // valid位与数值相互矛盾时，已开始的动作只PARK等待新鲜有限反馈；
  // 不把NaN当成可用轮速继续发运动意图，也不因一帧矛盾退出进程。
  auto invalid = feedback(13U);
  invalid.traction_speed_mps = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(executor.observe_owner_feedback(invalid, at_ms(6)));
  const auto held = executor.tick(at_ms(7));
  EXPECT_EQ(State::kOperationalHold, held.state);
  EXPECT_EQ(interfaces::msg::VehicleIntent::KIND_PARK, held.intent.kind);
  EXPECT_TRUE(held.task_preserved);
  EXPECT_FALSE(held.process_should_exit);

  ASSERT_TRUE(executor.observe_owner_feedback(feedback(14U), at_ms(8)));
  ASSERT_TRUE(executor.observe_safety_gate(safety(2U), at_ms(8)));
  ASSERT_TRUE(executor.observe_localization_quality(localization(2U), at_ms(8)));
  ASSERT_TRUE(executor.observe_tracked_pose(
    pose(after_fork_clearance(profile)), at_ms(8)));
  EXPECT_EQ(State::kMoving, executor.tick(at_ms(9)).state);
}

TEST(ConstrainedRetreatExecutor, RejectsWrongGoalAndLatchesOffCorridorReview)
{
  auto [vehicle, mission] = config();
  const auto profile = docking::make_docking_task_profile(
    vehicle, mission, 1U, docking::TransferMode::kDropoff, 2U);
  auto invalid_goal = goal_for(vehicle, mission);
  invalid_goal.clear_pose.pose.position.x += 0.1;
  Executor executor(vehicle, mission);
  ASSERT_TRUE(executor.activate(at_ms(1)));
  EXPECT_FALSE(executor.start(profile, invalid_goal, 40U, at_ms(2)));
  EXPECT_EQ(State::kIdle, executor.snapshot().state);

  const auto goal = goal_for(vehicle, mission);
  ASSERT_TRUE(executor.start(profile, goal, 40U, at_ms(3)));
  ASSERT_TRUE(executor.observe_owner_feedback(feedback(12U), at_ms(4)));
  ASSERT_TRUE(executor.observe_safety_gate(safety(1U), at_ms(4)));
  ASSERT_TRUE(executor.observe_localization_quality(localization(1U), at_ms(4)));
  auto off_axis = profile.reviewed_alignment_pose;
  off_axis.x_m += 0.10;
  ASSERT_TRUE(executor.observe_tracked_pose(pose(off_axis), at_ms(4)));
  executor.tick(at_ms(5));
  const auto held = executor.tick(at_ms(6));
  EXPECT_EQ(State::kManualReviewHold, held.state);
  EXPECT_TRUE(held.publish_intent);
  EXPECT_EQ(interfaces::msg::VehicleIntent::KIND_PARK, held.intent.kind);
  EXPECT_FALSE(executor.start(profile, goal, 41U, at_ms(7)));
}

TEST(ConstrainedRetreatExecutor, ReusesOneModuleAcrossReviewedStations)
{
  auto [vehicle, mission] = config();
  Executor executor(vehicle, mission);
  ASSERT_TRUE(executor.activate(at_ms(1)));

  const auto first_goal = goal_for(vehicle, mission, 8U, 21U, 1U, 2U);
  const auto first_profile = docking::make_docking_task_profile(
    vehicle, mission, 1U, docking::TransferMode::kDropoff, 2U);
  ASSERT_TRUE(executor.start(first_profile, first_goal, 40U, at_ms(2)));
  ASSERT_TRUE(executor.observe_owner_feedback(feedback(12U), at_ms(3)));
  ASSERT_TRUE(executor.observe_safety_gate(safety(1U), at_ms(3)));
  ASSERT_TRUE(executor.observe_localization_quality(localization(1U), at_ms(3)));
  ASSERT_TRUE(executor.observe_tracked_pose(pose(first_profile.retreat_clear_pose), at_ms(3)));
  executor.tick(at_ms(4));
  executor.tick(at_ms(5));
  ASSERT_TRUE(executor.observe_owner_feedback(feedback(13U), at_ms(6)));
  ASSERT_EQ(State::kSucceeded, executor.tick(at_ms(7)).state);
  ASSERT_TRUE(executor.release_goal({8U, 21U}, at_ms(8)));

  const auto next_goal = goal_for(vehicle, mission, 9U, 22U, 2U, 1U);
  const auto next_profile = docking::make_docking_task_profile(
    vehicle, mission, 2U, docking::TransferMode::kPickup, 1U);
  EXPECT_TRUE(executor.start(next_profile, next_goal, 41U, at_ms(9)));
  EXPECT_EQ(State::kAwaitingOwner, executor.snapshot().state);
}

}  // namespace

TEST(ConstrainedRetreatExecutor, RejectedIngressBeforeMotionReleasesForNav2Realignment)
{
  auto [vehicle, mission] = config();
  const auto profile = docking::make_docking_task_profile(
    vehicle, mission, 3U, docking::TransferMode::kDropoff, 3U);
  Executor executor(vehicle, mission);
  ASSERT_TRUE(executor.activate(at_ms(1)));
  ASSERT_TRUE(executor.start_dropoff_ingress(profile, {8U, 21U}, 40U, at_ms(2)));
  ASSERT_TRUE(executor.observe_owner_feedback(feedback(12U), at_ms(3)));
  ASSERT_TRUE(executor.observe_safety_gate(safety(1U), at_ms(3)));
  ASSERT_TRUE(executor.observe_localization_quality(localization(1U), at_ms(3)));
  auto current = profile.reviewed_alignment_pose;
  current.x_m += mission.acceptance.pickup_initial_pivot_axis_admission_m + 0.02;
  ASSERT_TRUE(executor.observe_tracked_pose(pose(current), at_ms(3)));
  static_cast<void>(executor.tick(at_ms(4)));
  EXPECT_EQ(executor.tick(at_ms(5)).state, State::kAlignmentRequired);
  EXPECT_FALSE(executor.release_goal({8U, 21U}, at_ms(6)));
  EXPECT_FALSE(executor.release_goal({8U, 22U}, at_ms(6)));
  EXPECT_FALSE(executor.release_goal({8U, 21U}, at_ms(700)));
  auto low = feedback(13U);
  low.fork_height_m = 0.18;
  ASSERT_TRUE(executor.observe_owner_feedback(low, at_ms(701)));
  EXPECT_FALSE(executor.release_goal({8U, 21U}, at_ms(702)));
  ASSERT_TRUE(executor.observe_owner_feedback(feedback(14U, 40U, 0.03), at_ms(703)));
  EXPECT_FALSE(executor.release_goal({8U, 21U}, at_ms(704)));
  ASSERT_TRUE(executor.observe_owner_feedback(feedback(15U), at_ms(705)));
  ASSERT_TRUE(executor.observe_safety_gate(safety(2U), at_ms(705)));
  ASSERT_TRUE(executor.observe_localization_quality(localization(2U), at_ms(705)));
  ASSERT_TRUE(executor.observe_tracked_pose(pose(current), at_ms(705)));
  EXPECT_TRUE(executor.release_goal({8U, 21U}, at_ms(706)));
  // Nav2 alignment supplies a new identity and fresh physical evidence.
  ASSERT_TRUE(executor.start_dropoff_ingress(profile, {8U, 22U}, 41U, at_ms(707)));
  ASSERT_TRUE(executor.observe_owner_feedback(feedback(16U, 41U), at_ms(708)));
  ASSERT_TRUE(executor.observe_safety_gate(safety(2U), at_ms(708)));
  ASSERT_TRUE(executor.observe_localization_quality(localization(2U), at_ms(708)));
  ASSERT_TRUE(executor.observe_tracked_pose(pose(profile.reviewed_alignment_pose), at_ms(708)));
  static_cast<void>(executor.tick(at_ms(709)));
  EXPECT_EQ(State::kMoving, executor.tick(at_ms(710)).state);
}

TEST(ConstrainedRetreatExecutor, PartialLoadedIngressParksBeforeReturningToNav2)
{
  auto [vehicle, mission] = config();
  // Recorded poses belong to the 2026-11-13 station geometry. Preserve that
  // geometry when testing its measured drift after later station calibration.
  mission.station_3.pre_dock_pose = {16.974783, 1.986444, -1.634812};
  mission.station_3.dock_pose = {17.053830, 3.065023, -1.630529};
  mission.station_3.retreat_clear_pose = {16.925481, 0.918857, -1.630529};
  const auto profile = docking::make_docking_task_profile(
    vehicle, mission, 3U, docking::TransferMode::kDropoff, 3U);
  Executor executor(vehicle, mission);
  ASSERT_TRUE(executor.activate(at_ms(1)));
  ASSERT_TRUE(executor.start_dropoff_ingress(profile, {8U, 21U}, 40U, at_ms(2)));
  ASSERT_TRUE(executor.observe_owner_feedback(feedback(12U), at_ms(3)));
  ASSERT_TRUE(executor.observe_safety_gate(safety(1U), at_ms(3)));
  ASSERT_TRUE(executor.observe_localization_quality(localization(1U), at_ms(3)));
  // Same-time map->odom->base composition from the 2026-11-13 station-3 hold.
  ASSERT_TRUE(executor.observe_tracked_pose(
      pose({16.94301, 1.90769, -1.65866}), at_ms(3)));
  executor.tick(at_ms(4));
  ASSERT_EQ(State::kMoving, executor.tick(at_ms(5)).state);
  ASSERT_TRUE(executor.observe_owner_feedback(feedback(13U, 40U, -0.07539), at_ms(6)));
  ASSERT_TRUE(executor.observe_tracked_pose(
      pose({16.95515, 2.14878, -1.67716}), at_ms(6)));
  // The actual 3.1 cm sample is inside the configured 5 cm placement lane.
  const auto continued = executor.tick(at_ms(7));
  EXPECT_EQ(State::kMoving, continued.state);
  auto outside = profile.reviewed_alignment_pose;
  const double axis = std::atan2(
    profile.nominal_dock_pose.y_m - outside.y_m,
    profile.nominal_dock_pose.x_m - outside.x_m);
  const double length = std::hypot(profile.nominal_dock_pose.x_m - outside.x_m,
    profile.nominal_dock_pose.y_m - outside.y_m);
  const double lateral = 0.5 * (mission.acceptance.placement_center_tolerance_m +
    mission.acceptance.pickup_initial_pivot_axis_admission_m) + 0.001;
  outside.x_m += 0.5 * length * std::cos(axis) - lateral * std::sin(axis);
  outside.y_m += 0.5 * length * std::sin(axis) + lateral * std::cos(axis);
  ASSERT_TRUE(executor.observe_tracked_pose(pose(outside), at_ms(8)));
  const auto held = executor.tick(at_ms(9));
  ASSERT_EQ(State::kAlignmentRequired, held.state);
  EXPECT_GT(held.lateral_error_m, mission.acceptance.placement_center_tolerance_m);
  EXPECT_EQ(held.intent.kind, interfaces::msg::VehicleIntent::KIND_PARK);
  EXPECT_TRUE(held.task_preserved);
  EXPECT_FALSE(executor.release_goal({8U, 21U}, at_ms(10)));
  // Pose settling back inside the lane cannot restart traction before Nav2.
  ASSERT_TRUE(executor.observe_tracked_pose(pose(profile.reviewed_alignment_pose), at_ms(11)));
  EXPECT_EQ(executor.tick(at_ms(12)).intent.kind, interfaces::msg::VehicleIntent::KIND_PARK);
  ASSERT_TRUE(executor.observe_owner_feedback(feedback(14U), at_ms(13)));
  EXPECT_FALSE(executor.release_goal({8U, 22U}, at_ms(14)));
  ASSERT_TRUE(executor.release_goal({8U, 21U}, at_ms(15)));
  ASSERT_TRUE(executor.start_dropoff_ingress(profile, {8U, 22U}, 41U, at_ms(16)));
  ASSERT_TRUE(executor.observe_owner_feedback(feedback(15U, 41U), at_ms(17)));
  ASSERT_TRUE(executor.observe_tracked_pose(pose(profile.reviewed_alignment_pose), at_ms(17)));
  executor.tick(at_ms(18));
  EXPECT_EQ(State::kMoving, executor.tick(at_ms(19)).state);
}

TEST(ConstrainedRetreatExecutor, EmptyRetreatCorrectsMeasuredStationThreeErrorWithSlowSteering)
{
  auto [vehicle, mission] = config();
  // Recorded poses belong to the 2026-11-13 station geometry. Preserve that
  // geometry when testing its measured drift after later station calibration.
  mission.station_3.pre_dock_pose = {16.974783, 1.986444, -1.634812};
  mission.station_3.dock_pose = {17.053830, 3.065023, -1.630529};
  mission.station_3.retreat_clear_pose = {16.925481, 0.918857, -1.630529};
  const auto profile = docking::make_docking_task_profile(
    vehicle, mission, 3U, docking::TransferMode::kDropoff, 3U);
  for (const double extra_lateral : {0.0, 0.014}) {
    Executor executor(vehicle, mission);
    ASSERT_TRUE(executor.activate(at_ms(1)));
    ASSERT_TRUE(executor.start(profile, goal_for(vehicle, mission, 8U, 21U, 3U, 3U),
      40U, at_ms(2)));
    tjy_forklift_config::Pose2d current{17.005903280529303 + extra_lateral,
      1.7633423544266795, -1.6136654869578766};
    double speed = 0.0;
    double steering = 0.0;
    bool succeeded = false;
    constexpr double dt = 0.05;
    constexpr double steering_step = 3.0 * 3.14159265358979323846 / 180.0 * dt;
    for (int tick = 0; tick < 1400; ++tick) {
      const auto time = at_ms(3 + tick * 50);
      auto owner = feedback(12U + tick, 40U, speed);
      owner.fork_height_m = vehicle.fork.pickup_and_dropoff_height_m;
      owner.steering_angle_rad = steering;
      ASSERT_TRUE(executor.observe_owner_feedback(owner, time));
      ASSERT_TRUE(executor.observe_safety_gate(safety(1U + tick), time));
      ASSERT_TRUE(executor.observe_localization_quality(localization(1U + tick), time));
      ASSERT_TRUE(executor.observe_tracked_pose(pose(current), time));
      const auto result = executor.tick(time);
      ASSERT_NE(result.state, State::kManualReviewHold) << result.detail << " tick=" << tick
        << " lateral=" << result.lateral_error_m << " heading=" << result.heading_error_rad
        << " remaining=" << result.distance_remaining_m << " extra=" << extra_lateral;
      EXPECT_LE(std::abs(result.lateral_error_m),
        mission.docking_runtime.insertion_evidence.consistency_tolerance_m);
      if (result.state == State::kSucceeded) {
        succeeded = true;
        EXPECT_LE(std::hypot(current.x_m - profile.retreat_clear_pose.x_m,
          current.y_m - profile.retreat_clear_pose.y_m), mission.navigation.nav2.goal_xy_tolerance_m);
        break;
      }
      double target_steering = steering;
      speed = 0.0;
      if (result.publish_intent && result.intent.kind == interfaces::msg::VehicleIntent::KIND_BASE_MOTION) {
        speed = result.intent.linear_x_mps;
        EXPECT_GT(speed, 0.0);
        target_steering = std::atan(result.intent.angular_z_rad_s *
          vehicle.motion.effective_wheelbase_m / speed);
      }
      steering += std::clamp(target_steering - steering, -steering_step, steering_step);
      current.x_m += speed * std::cos(current.yaw_rad) * dt;
      current.y_m += speed * std::sin(current.yaw_rad) * dt;
      current.yaw_rad += speed * std::tan(steering) / vehicle.motion.effective_wheelbase_m * dt;
    }
    EXPECT_TRUE(succeeded);
  }
}

TEST(ConstrainedRetreatExecutor, IndependentRetreatSpeedRampsForEmptyAndLoadedTravel)
{
  for (const bool loaded : {false, true}) {
    auto [vehicle, mission] = config();
    const auto profile = docking::make_docking_task_profile(vehicle, mission,
      loaded ? 0U : 1U, loaded ? docking::TransferMode::kPickup : docking::TransferMode::kDropoff,
      loaded ? 1U : 2U);
    const auto goal = goal_for(vehicle, mission, 8U, 21U, loaded ? 0U : 1U, loaded ? 1U : 2U);
    std::optional<docking::ObservedRetreatSegment> observed;
    auto current = profile.reviewed_alignment_pose;
    if (loaded) {
      const auto & entry = profile.reviewed_alignment_pose;
      current = {entry.x_m - std::cos(entry.yaw_rad) * 0.88,
        entry.y_m - std::sin(entry.yaw_rad) * 0.88, entry.yaw_rad};
      observed = docking::ObservedRetreatSegment{{8U, 19U}, entry, current};
    }
    if (!loaded) {
      const auto & start = profile.nominal_dock_pose;
      const auto & end = profile.retreat_clear_pose;
      current = {(start.x_m + end.x_m) * 0.5, (start.y_m + end.y_m) * 0.5,
        std::atan2(end.y_m - start.y_m, end.x_m - start.x_m)};
    }
    Executor executor(vehicle, mission);
    ASSERT_TRUE(executor.activate(at_ms(1)));
    ASSERT_TRUE(executor.start(profile, goal, 40U, at_ms(2), observed));
    double previous = 0.0;
    for (std::uint64_t i = 0; i <= 30; ++i) {
      const auto time = at_ms(3 + i * 50);
      auto gate = safety(i + 1);
      gate.stationary = i <= 1;
      ASSERT_TRUE(executor.observe_owner_feedback(feedback(i + 12, 40U, previous), time));
      ASSERT_TRUE(executor.observe_safety_gate(gate, time));
      ASSERT_TRUE(executor.observe_localization_quality(localization(i + 1), time));
      ASSERT_TRUE(executor.observe_tracked_pose(pose(current), time));
      const auto decision = executor.tick(time);
      if (i == 0) {continue;}
      ASSERT_EQ(decision.state, State::kMoving) << decision.detail;
      const double speed = decision.intent.linear_x_mps;
      EXPECT_GT(speed, 0.0);
      EXPECT_LE(speed, vehicle.motion.retreat_speed_max_mps);
      if (i > 1) {EXPECT_LE(speed - previous, 0.005 + 1e-9);}
      previous = speed;
    }
    EXPECT_NEAR(previous, 0.15, 1e-9);
    EXPECT_DOUBLE_EQ(vehicle.motion.precision_speed_max_mps, 0.08);
  }
}
