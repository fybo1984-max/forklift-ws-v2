// Pure C++ closed-loop fixture: simulated measurements -> fusion -> Safety ->
// precision intents -> simulated travel. No ROS graph, CAN or real sensor I/O.
#include <gtest/gtest.h>
#include <chrono>
#include <cmath>
#include <deque>
#include <array>
#include <limits>
#include "tjy_forklift_docking/insertion_evidence_fusion.hpp"
#include "tjy_forklift_docking/precision_dock_motion_controller.hpp"
#include "tjy_forklift_safety/target_pallet_filter.hpp"
#include "tjy_forklift_safety/olei_scan_adapter.hpp"
#include "tjy_forklift_hardware/safety_context_adapter.hpp"
#include "tjy_forklift_hardware/ros_owner_adapter.hpp"
#include "tjy_forklift_docking/station_pivot_controller.hpp"
#include "tjy_forklift_bringup/simple_task_plan.hpp"

namespace
{
using namespace std::chrono_literals;
namespace d = tjy_forklift_docking;
namespace s = tjy_forklift_safety;
namespace msg = tjy_forklift_interfaces::msg;
using Goal = tjy_forklift_interfaces::action::PrecisionDock::Goal;
using Time = d::InsertionEvidenceFusion::TimePoint;

builtin_interfaces::msg::Time stamp(Time time)
{
  const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(time.time_since_epoch()).count();
  builtin_interfaces::msg::Time out;
  out.sec = ns / 1000000000;
  out.nanosec = ns % 1000000000;
  return out;
}

struct Pipeline
{
  tjy_forklift_config::RuntimeConfiguration cfg = tjy_forklift_config::load_runtime_configuration(
    TJY_VEHICLE_CONFIG_PATH, TJY_MISSION_CONFIG_PATH);
  tjy_forklift_sensors::SensorConfiguration sensors =
    tjy_forklift_sensors::parse_sensor_configuration_file(TJY_SENSOR_CONFIG_PATH);
  d::InsertionEvidenceFusion fusion{d::make_insertion_evidence_config(cfg.vehicle, cfg.mission, sensors)};
  s::TargetPalletFilter target{s::make_target_pallet_filter_config(cfg.vehicle, sensors, cfg.mission)};
  s::OleiScanAdapter scans{sensors, cfg.vehicle};
  Time time{100s};

  // Two synthetic beams use the calibrated planar extrinsics; all other rays are clear.
  sensor_msgs::msg::LaserScan scan(std::size_t sensor, double face_x, bool obstacle)
  {
    const auto & spec = sensors.olei_near_field.sensors.at(sensor);
    sensor_msgs::msg::LaserScan out;
    out.header.frame_id = spec.frame_id;
    out.header.stamp = stamp(time);
    out.range_min = 0.20;
    out.range_max = 10.0;
    out.angle_increment = 0.01;
    out.ranges = {std::numeric_limits<float>::infinity()};
    if (spec.name == "front_right") {
      const auto ray = [&spec](double x, double y) {
          const double dx = x - spec.extrinsic.xyz_m[0], dy = y - spec.extrinsic.xyz_m[1];
          return std::array<double, 2>{
            std::atan2(dy, dx) - spec.extrinsic.rpy_rad[2], std::hypot(dx, dy)};
        };
      const auto pallet = ray(face_x - 0.85, -0.29);
      const auto other = ray(-0.80, -0.90);
      out.angle_min = pallet[0];
      out.angle_max = other[0];
      out.angle_increment = other[0] - pallet[0];
      out.ranges = {static_cast<float>(pallet[1]), obstacle ? static_cast<float>(other[1]) :
        std::numeric_limits<float>::infinity()};
    }
    return out;
  }

  void run(bool withdrawing)
  {
    const std::uint64_t token = withdrawing ? 12 : 11;
    const std::uint64_t authority = withdrawing ? 32 : 31;
    const std::uint64_t mission_revision = withdrawing ? 192 : 191;
    Goal goal;
    goal.mission_epoch = 7;
    goal.action_token = token;
    goal.station_id = withdrawing ? "station_2" : "station_1";
    goal.maneuver = withdrawing ? goal.MANEUVER_WITHDRAW : goal.MANEUVER_INSERT;
    goal.target_pose.header.frame_id = "map";
    goal.target_pose.pose.orientation.w = 1.0;
    const d::PrecisionDockAuthorityBinding binding{7, token, authority, authority};
    d::PrecisionDockMotionController control{d::make_precision_dock_motion_config(
        cfg.vehicle, cfg.mission, sensors)};
    time += 1s;
    ASSERT_TRUE(control.activate(time));
    ASSERT_TRUE(control.bind_goal(goal, binding, time));
    ASSERT_TRUE(fusion.bind_goal(goal, authority, withdrawing, time));
    double progress = 0.0, previous_speed = 0.0, commanded_speed = 0.0;
    double peak_speed = 0.0;
    bool terminal_crawl_seen = false;
    std::deque<double> pose_history;
    const double initial_face = withdrawing ? final_face : -0.555;
    bool obstacle_used = false, resumed = false, moving_before_obstacle = false;
    int obstacle_ticks = 0, held_ticks = 0;
    for (std::uint64_t i = 1; i < 1600; ++i) {
      time += 50ms;
      const double measured_speed = commanded_speed;
      progress += 0.5 * (std::abs(previous_speed) + std::abs(measured_speed)) * 0.05;
      previous_speed = measured_speed;
      const double face_x = initial_face + (withdrawing ? -progress : progress);
      if (!obstacle_used && progress >= 0.39) {obstacle_ticks = 30; obstacle_used = true;}
      const bool obstacle = obstacle_ticks > 0;
      if (obstacle) {--obstacle_ticks;}
      msg::MissionLoadState mission;
      mission.header.frame_id = "base_footprint";
      mission.header.stamp = stamp(time);
      mission.task_epoch = 7;
      mission.mission_revision = mission_revision;
      mission.station_id = withdrawing ? 2 : 1;
      mission.operation = withdrawing ? mission.OPERATION_DROPOFF : mission.OPERATION_PICKUP;
      ASSERT_TRUE(target.observe_mission(mission, stamp(time), time));
      // Realistic occlusion: no camera at all at withdrawal start; only reappears near exit.
      const bool camera = withdrawing ? progress > 0.60 : progress <= 0.32;
      msg::PalletFaceObservation face;
      face.header = mission.header;
      face.observation_revision = i + (withdrawing ? 2000 : 0);
      face.longitudinal_m = face_x;
      face.valid = camera;
      static_cast<void>(target.observe_observation(face, stamp(time), time));
      if (camera) {
        msg::BoundPrecisionGeometry vision;
        vision.header = face.header;
        vision.mission_epoch = 7;
        vision.action_token = token;
        vision.binding_revision = i;
        vision.source_observation_revision = face.observation_revision;
        vision.longitudinal_error_m = face_x + 0.555;
        vision.valid = true;
        static_cast<void>(fusion.observe_geometry(vision, time));
      }
      msg::HardwareFeedback feedback;
      feedback.header = mission.header;
      feedback.authority_ack_valid = true;
      feedback.accepted_authority = feedback.AUTHORITY_DOCKING;
      feedback.accepted_authority_epoch = authority;
      feedback.traction_valid = feedback.steering_valid = feedback.fork_height_valid = true;
      feedback.traction_speed_mps = measured_speed;
      feedback.fork_height_m = cfg.vehicle.fork.pickup_and_dropoff_height_m;
      feedback.controller_fault_valid = true;
      feedback.drive_lift_link_state = feedback.steering_link_state = feedback.LINK_ERROR_ACTIVE;
      feedback.feedback_revision = feedback.health_revision = i;
      static_cast<void>(fusion.observe_owner_feedback(feedback, time));
      ASSERT_TRUE(control.observe_owner_feedback(feedback, time));
      nav_msgs::msg::Odometry odom;
      odom.header = mission.header;
      odom.header.frame_id = "odom";
      odom.child_frame_id = "base_footprint";
      // Transport changes both position and heading, while carried pallet geometry is body-fixed.
      const double yaw = withdrawing ? std::acos(-1.0) / 2 : 0.0;
      odom.pose.pose.orientation.z = std::sin(yaw / 2);
      odom.pose.pose.orientation.w = std::cos(yaw / 2);
      pose_history.push_back(progress);
      double pose_progress = progress;
      if (delayed_pose) {
        pose_progress = pose_history.size() > 10 ? pose_history.front() : 0.0;
        if (pose_history.size() > 10) {pose_history.pop_front();}
        odom.header.stamp = stamp(time - 500ms);
      }
      odom.pose.pose.position.x = withdrawing ? 3.0 : -pose_progress;
      odom.pose.pose.position.y = withdrawing ? 4.0 + pose_progress : 0.0;
      static_cast<void>(fusion.observe_control_odometry(odom, time));
      msg::DockingTransferStatus physical;
      physical.header = mission.header;
      physical.mission_epoch = 7;
      physical.action_token = token;
      physical.feedback_revision = i;
      physical.lift_moving_known = physical.feedback_consistent = true;
      static_cast<void>(fusion.observe_owner_physical(physical, time));
      const auto evidence = fusion.tick(time);
      ASSERT_NE(evidence.state, d::InsertionEvidenceState::kManualReviewHold) << evidence.detail;
      ASSERT_NE(evidence.state, d::InsertionEvidenceState::kFault) << evidence.detail;
      const auto estimate = fusion.pallet_target(time);
      if (estimate.has_value()) {
        auto tracked = *estimate;
        tracked.mission_revision = mission_revision;
        static_cast<void>(target.observe_tracking(tracked, stamp(time), time));
      }
      const auto exclusion = target.exclusion(time);
      if (progress > 0.32) {ASSERT_TRUE(exclusion.has_value()) << progress;}
      for (std::size_t sensor = 0; sensor < 3; ++sensor) {
        ASSERT_TRUE(scans.update(static_cast<s::SensorIndex>(sensor), scan(sensor, face_x, obstacle),
          stamp(time), time, exclusion).accepted);
      }
      const auto near = scans.evaluate(time, s::TravelDirection::kStationary, s::LoadState::kLoaded);
      msg::SafetyGate gate;
      gate.header = mission.header;
      gate.motion_permitted = near.motion_permitted;
      gate.hard_hold_mask = near.hard_hold_mask;
      gate.gate_revision = near.gate_revision;
      gate.stationary_feedback_fresh = true;
      gate.stationary = measured_speed == 0.0;
      ASSERT_TRUE(control.observe_safety_gate(gate, time));
      if (evidence.transfer_status.has_value()) {
        static_cast<void>(control.observe_physical(*evidence.transfer_status, time));
      }
      const bool ready = evidence.state == d::InsertionEvidenceState::kTracking ||
        evidence.state == d::InsertionEvidenceState::kComplete;
      const auto remaining = fusion.remaining_travel_m(time);
      const auto decision = control.tick(time, ready, remaining);
      commanded_speed = decision.publish_intent && decision.intent.kind == decision.intent.KIND_BASE_MOTION ?
        decision.intent.linear_x_mps : 0.0;
      peak_speed = std::max(peak_speed, std::abs(commanded_speed));
      if (!withdrawing && remaining.has_value() && *remaining < 0.04 && commanded_speed != 0.0) {
        terminal_crawl_seen = true;
        EXPECT_DOUBLE_EQ(std::abs(commanded_speed), cfg.vehicle.motion.precision_speed_min_mps);
      }
      if (obstacle) {
        EXPECT_FALSE(near.motion_permitted);
        EXPECT_EQ(commanded_speed, 0.0);
      }
      if (obstacle_used && !near.motion_permitted) {++held_ticks;}
      if (!obstacle_used && commanded_speed != 0.0) {moving_before_obstacle = true;}
      if (obstacle_used && !obstacle && commanded_speed != 0.0) {resumed = true;}
      // 与真实tick_fork_motion相同的交接条件，不能由测试额外等待零速掩盖提前完成。
      if (evidence.state == d::InsertionEvidenceState::kComplete && decision.completion_candidate) {
        ASSERT_EQ(measured_speed, 0.0) << "production would release a still-moving fork action";
        EXPECT_TRUE(moving_before_obstacle);
        EXPECT_TRUE(resumed);
        if (!withdrawing) {
          EXPECT_DOUBLE_EQ(peak_speed, cfg.vehicle.motion.insertion_speed_max_mps);
          EXPECT_TRUE(terminal_crawl_seen);
        }
        EXPECT_GE(held_ticks, 30);
        EXPECT_NEAR(evidence.traction_progress_m, progress, 1e-6);
        EXPECT_EQ(commanded_speed, 0.0);
        final_face = face_x;
        ASSERT_TRUE(fusion.release_goal(7, token, time));
        return;
      }
    }
    FAIL() << "bounded offline transfer failed to complete, progress=" << progress;
  }
  double final_face{};
  bool delayed_pose{};
};

TEST(TransferSafetyPipeline, OccludedPickupAndDropoffPauseForObstacleAndResumeSameTravel)
{
  Pipeline p;
  ASSERT_TRUE(p.fusion.set_lifecycle_active(true, p.time));
  p.run(false);
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  p.run(true);
}
TEST(TransferSafetyPipeline, HalfSecondPoseDelayAtCurrentLowSpeedRemainsBounded)
{
  Pipeline p;
  p.delayed_pose = true;
  ASSERT_TRUE(p.fusion.set_lifecycle_active(true, p.time));
  p.run(false);
  ASSERT_FALSE(::testing::Test::HasFatalFailure());
  p.run(true);
}
}  // namespace

TEST(TransferSafetyPipeline, DesiredDirectionClearsRearHoldWhileOwnerBlocksFrontHazard)
{
  namespace hw = tjy_forklift_hardware;
  namespace safety = tjy_forklift_safety;
  const hw::MonotonicTime start{};
  hw::CommandArbiter owner({250ms});
  hw::SafetyContextAdapter context("base_footprint", 250ms);
  ASSERT_TRUE(owner.set_authority(hw::ControlAuthority::kDocking, 40U));
  ASSERT_TRUE(context.observe_authority(hw::ControlAuthority::kDocking, 40U, true, start));
  hw::GateSnapshot gate{true, true, true, true, 0U, 1U, true};
  static_cast<void>(owner.evaluate(gate, start));
  static_cast<void>(owner.evaluate(gate, start + 1ms));
  safety::NearFieldConfig config;
  config.source_timeout = 300ms;
  config.resume_clear_duration = 1s;
  config.front_stop_m = config.rear_stop_m = 0.5;
  config.front_resume_m = config.rear_resume_m = 0.6;
  config.lateral_stop_m = 0.4;
  config.lateral_resume_m = 0.5;
  config.self_filter_margin_m = 0.05;
  config.sensor_names = {"front_left", "front_right", "fork"};
  config.empty_footprint = {{-1.0, -0.5}, {-1.0, 0.5}, {1.0, 0.5}, {1.0, -0.5}};
  config.loaded_footprint = config.empty_footprint;
  safety::NearFieldGuard guard(config);
  bool resumed = false;
  for (std::uint64_t tick = 1U; tick <= 26U; ++tick) {
    const auto time = start + 50ms * tick;
    ASSERT_TRUE(guard.update_sensor(safety::SensorIndex::kFrontLeft, time, {{-1.1, 0.0}}));
    ASSERT_TRUE(guard.update_sensor(safety::SensorIndex::kFrontRight, time, {}));
    ASSERT_TRUE(guard.update_sensor(safety::SensorIndex::kFork, time, {}));
    if (tick == 1U) {
      EXPECT_TRUE(guard.evaluate(time, safety::TravelDirection::kStationary,
        safety::LoadState::kLoaded).hold_required);
    }
    const hw::IntentEnvelope request{hw::IntentSource::kDocking, 40U, tick,
      hw::BaseMotionIntent{0.03, 0.0}};
    const auto accepted = owner.submit(request, time);
    ASSERT_TRUE(context.observe_intent(request, accepted, time));
    EXPECT_EQ(context.message(time).direction,
      tjy_forklift_interfaces::msg::SafetyContext::DIRECTION_FORWARD);
    const auto decision = guard.evaluate(time, safety::TravelDirection::kForward,
      safety::LoadState::kLoaded);
    gate.safety_permit_fresh = !decision.hold_required;
    gate.hard_hold_mask = decision.hold_mask;
    gate.gate_sequence = decision.revision + 1U;
    const auto output = owner.evaluate(gate, time);
    if (decision.hold_required) {
      EXPECT_EQ(output.kind, hw::DecisionKind::kPark);
    } else if (output.kind == hw::DecisionKind::kBaseMotion) {
      resumed = true;
    }
  }
  EXPECT_TRUE(resumed);
  const auto time = start + 1350ms;
  ASSERT_TRUE(guard.update_sensor(safety::SensorIndex::kFrontLeft, time, {{-1.1, 0.0}}));
  ASSERT_TRUE(guard.update_sensor(safety::SensorIndex::kFrontRight, time, {{1.1, 0.0}}));
  ASSERT_TRUE(guard.update_sensor(safety::SensorIndex::kFork, time, {}));
  const auto hazard = guard.evaluate(time, safety::TravelDirection::kForward,
    safety::LoadState::kLoaded);
  ASSERT_TRUE(hazard.hold_required);
  gate.safety_permit_fresh = false;
  gate.hard_hold_mask = hazard.hold_mask;
  gate.gate_sequence = hazard.revision + 1U;
  const hw::IntentEnvelope request{hw::IntentSource::kDocking, 40U, 27U,
    hw::BaseMotionIntent{0.03, 0.0}};
  ASSERT_EQ(owner.submit(request, time), hw::SubmitResult::kAccepted);
  EXPECT_EQ(owner.evaluate(gate, time).kind, hw::DecisionKind::kPark);
}

namespace
{

struct ParkingPivotFixture
{
  using Controller = tjy_forklift_docking::StationPivotController;
  tjy_forklift_config::RuntimeConfiguration cfg =
    tjy_forklift_config::load_runtime_configuration(TJY_VEHICLE_CONFIG_PATH, TJY_MISSION_CONFIG_PATH);
  Controller control{tjy_forklift_docking::make_station_pivot_config(cfg.vehicle, cfg.mission)};
  Controller::TimePoint time{100s};
  std::uint64_t revision{0U};

  void observe(double x, double y, double yaw, double steering, std::uint64_t epoch)
  {
    ++revision;
    tjy_forklift_interfaces::msg::HardwareFeedback feedback;
    feedback.authority_ack_valid = true;
    feedback.accepted_authority = feedback.AUTHORITY_DOCKING;
    feedback.accepted_authority_epoch = epoch;
    feedback.traction_valid = true;
    feedback.traction_speed_mps = 0.0;
    feedback.steering_valid = true;
    feedback.steering_angle_rad = steering;
    feedback.controller_fault_valid = true;
    feedback.feedback_revision = revision;
    feedback.health_revision = revision;
    ASSERT_TRUE(control.observe_owner_feedback(feedback, time));
    tjy_forklift_interfaces::msg::SafetyGate gate;
    gate.gate_revision = revision;
    gate.motion_permitted = true;
    gate.stationary_feedback_fresh = true;
    gate.stationary = true;
    ASSERT_TRUE(control.observe_safety_gate(gate, time));
    tjy_forklift_interfaces::msg::LocalizationQuality quality;
    quality.revision = revision;
    quality.motion_permitted = true;
    ASSERT_TRUE(control.observe_localization(quality, time));
    geometry_msgs::msg::PoseStamped measured;
    measured.header.frame_id = cfg.mission.frame_id;
    measured.pose.position.x = x;
    measured.pose.position.y = y;
    measured.pose.orientation.z = std::sin(yaw / 2.0);
    measured.pose.orientation.w = std::cos(yaw / 2.0);
    ASSERT_TRUE(control.observe_pose(measured, time));
  }
};

}  // namespace

TEST(TransferSafetyPipeline, ParkingBearingRefreshStartsNewSequenceInNewOwnerEpoch)
{
  namespace hw = tjy_forklift_hardware;
  using State = tjy_forklift_docking::StationPivotState;
  const double endpoint = -std::acos(-1.0) / 2.0;
  ParkingPivotFixture fixture;
  hw::CommandArbiter owner({300ms});
  hw::GateSnapshot gates{true, true, true, true, 0U, 1U, true};
  ASSERT_TRUE(owner.set_authority(hw::ControlAuthority::kDocking, 40U));
  static_cast<void>(owner.evaluate(gates, fixture.time));
  static_cast<void>(owner.evaluate(gates, fixture.time + 1ms));
  fixture.time += 2ms;
  ASSERT_TRUE(fixture.control.set_lifecycle_active(true, fixture.time));
  const tjy_forklift_docking::StationPivotGoal goal{1U, 12U, 40U, "station_4", 0.0, 0.0, 0.0};
  ASSERT_TRUE(fixture.control.start(goal, fixture.time));
  const auto submit = [&owner, &fixture](const auto & state) {
      EXPECT_TRUE(state.intent.has_value());
      const auto request = hw::decode_vehicle_intent(*state.intent);
      EXPECT_TRUE(request.has_value());
      return owner.submit(*request, fixture.time);
    };
  fixture.observe(0.0, 0.0, 0.20, endpoint, 40U);
  EXPECT_EQ(submit(fixture.control.tick(fixture.time)), hw::SubmitResult::kAccepted);
  fixture.time += 10ms;
  auto state = fixture.control.tick(fixture.time);
  ASSERT_EQ(state.state, State::kPivoting);
  EXPECT_EQ(submit(state), hw::SubmitResult::kAccepted);
  fixture.time += 10ms;
  fixture.observe(0.0, 0.0, 0.0, endpoint, 40U);
  EXPECT_EQ(submit(fixture.control.tick(fixture.time)), hw::SubmitResult::kAccepted);
  fixture.time += 10ms;
  EXPECT_EQ(submit(fixture.control.tick(fixture.time)), hw::SubmitResult::kAccepted);
  fixture.time += 10ms;
  fixture.observe(0.0, 0.0, 0.0, 0.0, 40U);
  state = fixture.control.tick(fixture.time);
  ASSERT_EQ(state.state, State::kSucceeded);
  EXPECT_EQ(submit(state), hw::SubmitResult::kAccepted);
  ASSERT_TRUE(fixture.control.release_goal(1U, 12U, fixture.time));

  auto repeated_epoch = fixture.control;
  auto old_owner = owner;
  auto correction = goal;
  correction.target_yaw_rad = 0.20;
  fixture.time += 10ms;
  ASSERT_TRUE(repeated_epoch.start(correction, fixture.time));
  const auto restarted = repeated_epoch.tick(fixture.time);
  ASSERT_TRUE(restarted.intent.has_value());
  ASSERT_EQ(restarted.intent->sequence, 1U);
  const auto repeated_request = hw::decode_vehicle_intent(*restarted.intent);
  ASSERT_TRUE(repeated_request.has_value());
  EXPECT_EQ(old_owner.submit(*repeated_request, fixture.time), hw::SubmitResult::kRejectedReplay);
  EXPECT_TRUE(old_owner.conflict_latched());

  // The task's existing handoff obtains a new epoch before start() reuses seq=1.
  correction.owner_authority_epoch = 41U;
  ASSERT_TRUE(owner.set_authority(hw::ControlAuthority::kDocking, 41U));
  static_cast<void>(owner.evaluate(gates, fixture.time));
  fixture.time += 1ms;
  static_cast<void>(owner.evaluate(gates, fixture.time));
  fixture.time += 1ms;
  ASSERT_TRUE(fixture.control.start(correction, fixture.time));
  fixture.observe(0.0, 0.0, 0.0, 0.0, 41U);
  state = fixture.control.tick(fixture.time);
  ASSERT_TRUE(state.intent.has_value());
  EXPECT_EQ(state.intent->sequence, 1U);
  EXPECT_EQ(submit(state), hw::SubmitResult::kAccepted);
  EXPECT_FALSE(owner.conflict_latched());
  EXPECT_EQ(owner.evaluate(gates, fixture.time).kind, hw::DecisionKind::kSteeringPreparation);
}

TEST(TransferSafetyPipeline, FinalPivotSuccessStillRequiresFinalParkingPosition)
{
  ParkingPivotFixture fixture;
  const auto target = fixture.cfg.mission.station_4.navigation_pose;
  const double endpoint = -std::acos(-1.0) / 2.0;
  ASSERT_TRUE(fixture.control.set_lifecycle_active(true, fixture.time));
  const tjy_forklift_docking::StationPivotGoal goal{
    1U, 12U, 40U, "station_4", target.x_m, target.y_m, target.yaw_rad};
  ASSERT_TRUE(fixture.control.start(goal, fixture.time));
  fixture.observe(target.x_m + 0.13, target.y_m, target.yaw_rad + 0.20, endpoint, 40U);
  static_cast<void>(fixture.control.tick(fixture.time));
  fixture.time += 10ms;
  ASSERT_EQ(fixture.control.tick(fixture.time).state, tjy_forklift_docking::StationPivotState::kPivoting);
  fixture.time += 10ms;
  fixture.observe(target.x_m + 0.27, target.y_m, target.yaw_rad, endpoint, 40U);
  static_cast<void>(fixture.control.tick(fixture.time));
  fixture.time += 10ms;
  static_cast<void>(fixture.control.tick(fixture.time));
  fixture.time += 10ms;
  fixture.observe(target.x_m + 0.27, target.y_m, target.yaw_rad, 0.0, 40U);
  const auto stopped = fixture.control.tick(fixture.time);
  ASSERT_TRUE(stopped.success);
  EXPECT_GT(stopped.axis_displacement_m, fixture.cfg.mission.acceptance.station4_x_tolerance_m);
  const tjy_forklift_config::Pose2d measured{target.x_m + 0.27, target.y_m, target.yaw_rad};
  EXPECT_FALSE(tjy_forklift_bringup::final_parking_pose_accepted(fixture.cfg.mission, measured));
  EXPECT_TRUE(tjy_forklift_bringup::final_parking_pose_accepted(fixture.cfg.mission, target));
}
