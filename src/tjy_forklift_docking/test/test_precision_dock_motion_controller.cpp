#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_docking/precision_dock_motion_controller.hpp"
#include "tjy_forklift_sensors/sensor_config.hpp"

namespace
{

using Controller = tjy_forklift_docking::PrecisionDockMotionController;
using State = tjy_forklift_docking::PrecisionMotionState;
using Goal = tjy_forklift_interfaces::action::PrecisionDock::Goal;
using Feedback = tjy_forklift_interfaces::msg::HardwareFeedback;
using Physical = tjy_forklift_interfaces::msg::DockingTransferStatus;
using Geometry = tjy_forklift_interfaces::msg::BoundPrecisionGeometry;
using Safety = tjy_forklift_interfaces::msg::SafetyGate;

Controller::TimePoint at_ms(std::int64_t value)
{
  return Controller::TimePoint{} + std::chrono::milliseconds(value);
}

struct Fixture
{
  tjy_forklift_config::RuntimeConfiguration runtime{
    tjy_forklift_config::load_runtime_configuration(
      TJY_VEHICLE_CONFIG_PATH, TJY_MISSION_CONFIG_PATH)};
  tjy_forklift_sensors::SensorConfiguration sensors{
    tjy_forklift_sensors::parse_sensor_configuration_file(TJY_SENSOR_CONFIG_PATH)};
  Controller controller{tjy_forklift_docking::make_precision_dock_motion_config(
      runtime.vehicle, runtime.mission, sensors)};
};

Goal goal(std::uint8_t maneuver, const char * station = "station_1")
{
  Goal output;
  output.mission_epoch = 12U;
  output.action_token = 5U;
  output.station_id = station;
  output.maneuver = maneuver;
  return output;
}

tjy_forklift_docking::PrecisionDockAuthorityBinding binding()
{
  return {12U, 5U, 41U, 9U};
}

Feedback owner(
  std::uint64_t revision = 2U, double steering_angle_rad = 0.0,
  double traction_speed_mps = 0.0)
{
  Feedback output;
  output.header.frame_id = "base_footprint";
  output.authority_ack_valid = true;
  output.accepted_authority = Feedback::AUTHORITY_DOCKING;
  output.accepted_authority_epoch = 41U;
  output.traction_valid = true;
  output.traction_speed_mps = traction_speed_mps;
  output.steering_valid = true;
  output.steering_angle_rad = steering_angle_rad;
  output.fork_height_valid = true;
  output.fork_height_m = 0.095721;
  output.controller_fault_valid = true;
  output.controller_fault_code = 0U;
  output.drive_lift_link_state = Feedback::LINK_ERROR_ACTIVE;
  output.steering_link_state = Feedback::LINK_ERROR_ACTIVE;
  output.feedback_revision = revision;
  output.health_revision = revision;
  return output;
}

Safety safe(std::uint64_t revision = 1U, bool stationary = true)
{
  Safety output;
  output.header.frame_id = "base_footprint";
  output.motion_permitted = true;
  output.stationary_feedback_fresh = true;
  output.stationary = stationary;
  output.gate_revision = revision;
  return output;
}

Physical physical(bool contact, bool inserted, std::uint64_t revision = 1U)
{
  Physical output;
  output.mission_epoch = 12U;
  output.action_token = 5U;
  output.feedback_revision = revision;
  output.fork_contact_known = true;
  output.fork_contact = contact;
  output.fork_inserted_known = true;
  output.fork_inserted = inserted;
  output.lift_moving_known = true;
  output.lift_moving = false;
  output.target_height_reached_known = true;
  output.target_height_reached = true;
  output.feedback_consistent = true;
  return output;
}

Geometry geometry(
  double longitudinal, double lateral = 0.0, double heading = 0.0,
  std::uint64_t revision = 1U)
{
  Geometry output;
  output.header.frame_id = "base_footprint";
  output.mission_epoch = 12U;
  output.action_token = 5U;
  output.binding_revision = revision;
  output.source_observation_revision = revision;
  output.longitudinal_error_m = longitudinal;
  output.lateral_error_m = lateral;
  output.heading_error_rad = heading;
  output.valid = true;
  return output;
}

void bind_and_grant(Fixture & fixture, const Goal & active_goal)
{
  ASSERT_TRUE(fixture.controller.activate(at_ms(1)));
  ASSERT_TRUE(fixture.controller.bind_goal(active_goal, binding(), at_ms(2)));
  ASSERT_TRUE(fixture.controller.observe_owner_feedback(owner(), at_ms(3)));
  ASSERT_TRUE(fixture.controller.observe_safety_gate(safe(), at_ms(4)));
}

void acquire_straight_tail(Fixture & fixture, double longitudinal, double lateral, double heading)
{
  ASSERT_TRUE(fixture.controller.observe_geometry(
    geometry(longitudinal, lateral, heading), at_ms(6)));
  static_cast<void>(fixture.controller.tick(at_ms(7)));
  static_cast<void>(fixture.controller.tick(at_ms(57)));
  for (std::uint32_t revision = 2U;
    revision <= fixture.runtime.mission.acceptance.stable_observations; ++revision)
  {
    const auto now = at_ms(57 + revision);
    ASSERT_TRUE(fixture.controller.observe_geometry(
      geometry(longitudinal, lateral, heading, revision), now));
    ASSERT_EQ(State::kMoving, fixture.controller.tick(now).state);
  }
}

TEST(PrecisionDockMotionController, RequiresExactOwnerAckBeforePublishing)
{
  Fixture fixture;
  ASSERT_TRUE(fixture.controller.activate(at_ms(1)));
  ASSERT_TRUE(fixture.controller.bind_goal(
    goal(Goal::MANEUVER_APPROACH), binding(), at_ms(2)));
  const auto waiting = fixture.controller.tick(at_ms(3));
  EXPECT_EQ(State::kAwaitingAuthority, waiting.state);
  EXPECT_FALSE(waiting.publish_intent);
}

TEST(PrecisionDockMotionController, ApproachIsStraightAndYamlSpeedBounded)
{
  Fixture fixture;
  const auto active_goal = goal(Goal::MANEUVER_APPROACH);
  bind_and_grant(fixture, active_goal);
  ASSERT_TRUE(fixture.controller.observe_physical(
    physical(false, false), at_ms(5)));
  ASSERT_TRUE(fixture.controller.observe_geometry(geometry(-0.90), at_ms(6)));

  const auto first = fixture.controller.tick(at_ms(7));
  ASSERT_TRUE(first.publish_intent);
  EXPECT_EQ(first.intent.KIND_PARK, first.intent.kind);
  const auto moving = fixture.controller.tick(at_ms(57));
  ASSERT_TRUE(moving.publish_intent);
  EXPECT_EQ(moving.intent.KIND_BASE_MOTION, moving.intent.kind);
  EXPECT_DOUBLE_EQ(
    -fixture.runtime.vehicle.motion.pickup_outside_speed_max_mps,
    moving.intent.linear_x_mps);
  EXPECT_DOUBLE_EQ(0.0, moving.intent.angular_z_rad_s);
}

TEST(PrecisionDockMotionController, FeasibleSmallHeadingCorrectionDoesNotRetreatToMinimumRecoveryDistance)
{
  Fixture fixture;
  bind_and_grant(fixture, goal(Goal::MANEUVER_APPROACH));
  ASSERT_TRUE(fixture.controller.observe_physical(physical(false, false), at_ms(5)));
  const double longitudinal = -0.7;
  const double heading = 0.019;
  const double lateral = (longitudinal +
    *fixture.sensors.d435i.precision_observation.desired_face_longitudinal_m) *
    std::tan(heading);
  ASSERT_LT(std::abs(lateral), fixture.runtime.mission.acceptance.pickup_lateral_tolerance_m);
  ASSERT_GT(std::abs(heading), fixture.runtime.mission.acceptance.pickup_heading_limit_rad);
  ASSERT_TRUE(fixture.controller.observe_geometry(geometry(longitudinal, lateral, heading), at_ms(6)));
  static_cast<void>(fixture.controller.tick(at_ms(7)));
  const auto result = fixture.controller.tick(at_ms(57));
  EXPECT_EQ(result.state, State::kMoving);
  EXPECT_LT(result.intent.linear_x_mps, 0.0);
  EXPECT_FALSE(result.alignment_retry_required);
}

TEST(PrecisionDockMotionController, ConfiguredPointThreeApproachSlowsAtTarget)
{
  Fixture fixture;
  fixture.runtime.vehicle.motion.cruise_speed_mps = 1.0;
  fixture.runtime.vehicle.motion.precision_speed_max_mps = 0.3;
  fixture.runtime.vehicle.motion.pickup_outside_speed_max_mps = 0.3;
  fixture.controller = Controller(tjy_forklift_docking::make_precision_dock_motion_config(
      fixture.runtime.vehicle, fixture.runtime.mission, fixture.sensors));
  bind_and_grant(fixture, goal(Goal::MANEUVER_APPROACH));
  acquire_straight_tail(fixture, -0.9, 0.0, 0.0);
  const auto fast = fixture.controller.tick(at_ms(63));
  ASSERT_EQ(fast.intent.KIND_BASE_MOTION, fast.intent.kind);
  EXPECT_DOUBLE_EQ(fast.intent.linear_x_mps, -0.3);
  ASSERT_TRUE(fixture.controller.observe_geometry(geometry(-0.1, 0, 0, 6U), at_ms(100)));
  const auto slow = fixture.controller.tick(at_ms(101));
  ASSERT_EQ(slow.intent.KIND_BASE_MOTION, slow.intent.kind);
  EXPECT_NEAR(slow.intent.linear_x_mps, -0.05, 1e-12);
  ASSERT_TRUE(fixture.controller.observe_geometry(geometry(0, 0, 0, 7U), at_ms(110)));
  const auto stop = fixture.controller.tick(at_ms(111));
  EXPECT_EQ(stop.intent.KIND_PARK, stop.intent.kind);
  EXPECT_TRUE(stop.completion_candidate);
}

TEST(PrecisionDockMotionController, ReachesPreContactApproachWithoutTokenPhysicalState)
{
  Fixture fixture;
  const auto active_goal = goal(Goal::MANEUVER_APPROACH);
  bind_and_grant(fixture, active_goal);
  ASSERT_TRUE(fixture.controller.observe_geometry(geometry(0.0), at_ms(5)));

  const auto initial_park = fixture.controller.tick(at_ms(6));
  ASSERT_TRUE(initial_park.publish_intent);
  const auto reached = fixture.controller.tick(at_ms(56));
  EXPECT_EQ(State::kAtTarget, reached.state);
  EXPECT_TRUE(reached.completion_candidate);
  EXPECT_TRUE(reached.publish_intent);
  EXPECT_EQ(reached.intent.KIND_PARK, reached.intent.kind);
}

TEST(PrecisionDockMotionController, OutsideCorrectionEnvelopeRequiresAlignmentRetry)
{
  Fixture fixture;
  bind_and_grant(fixture, goal(Goal::MANEUVER_APPROACH));
  ASSERT_TRUE(fixture.controller.observe_physical(
    physical(false, false), at_ms(5)));
  ASSERT_TRUE(fixture.controller.observe_geometry(geometry(-0.4, 0.151), at_ms(6)));
  static_cast<void>(fixture.controller.tick(at_ms(7)));
  auto decision = fixture.controller.tick(at_ms(57));
  for (std::uint32_t observation = 2U;
    observation <= fixture.runtime.mission.acceptance.stable_observations;
    ++observation)
  {
    const auto now = at_ms(57 + static_cast<std::int64_t>(observation));
    ASSERT_TRUE(fixture.controller.observe_owner_feedback(
      owner(observation + 2U), now));
    ASSERT_TRUE(fixture.controller.observe_safety_gate(safe(observation + 1U), now));
    ASSERT_TRUE(fixture.controller.observe_physical(
      physical(false, false, observation + 1U), now));
    ASSERT_TRUE(fixture.controller.observe_geometry(
      geometry(-0.4, 0.151, 0.0, observation + 1U), now));
    decision = fixture.controller.tick(now);
  }
  EXPECT_EQ(State::kAlignmentRetryRequired, decision.state);
  EXPECT_TRUE(decision.publish_intent);
  EXPECT_EQ(decision.intent.KIND_PARK, decision.intent.kind);
  EXPECT_TRUE(decision.alignment_retry_required);
}

TEST(PrecisionDockMotionController, SingleD435iEnvelopeSpikeParksThenRecovers)
{
  Fixture fixture;
  bind_and_grant(fixture, goal(Goal::MANEUVER_APPROACH));
  ASSERT_TRUE(fixture.controller.observe_physical(
    physical(false, false), at_ms(5)));
  ASSERT_TRUE(fixture.controller.observe_geometry(
    geometry(-1.34, -0.116, 0.149), at_ms(6)));
  static_cast<void>(fixture.controller.tick(at_ms(7)));
  const auto spike = fixture.controller.tick(at_ms(57));
  EXPECT_EQ(State::kAwaitingInputs, spike.state);
  EXPECT_EQ(spike.intent.KIND_PARK, spike.intent.kind);
  EXPECT_FALSE(spike.alignment_retry_required);

  ASSERT_TRUE(fixture.controller.observe_owner_feedback(owner(3U), at_ms(60)));
  ASSERT_TRUE(fixture.controller.observe_safety_gate(safe(2U), at_ms(60)));
  ASSERT_TRUE(fixture.controller.observe_physical(
    physical(false, false, 2U), at_ms(60)));
  ASSERT_TRUE(fixture.controller.observe_geometry(
    geometry(-1.38, -0.13, 0.06, 2U), at_ms(60)));
  const auto recovered = fixture.controller.tick(at_ms(61));
  EXPECT_EQ(State::kMoving, recovered.state);
  EXPECT_EQ(recovered.intent.KIND_BASE_MOTION, recovered.intent.kind);
  EXPECT_FALSE(recovered.alignment_retry_required);
}

TEST(PrecisionDockMotionController, PalletExteriorErrorUsesBoundedActiveCorrection)
{
  Fixture fixture;
  bind_and_grant(fixture, goal(Goal::MANEUVER_APPROACH));
  ASSERT_TRUE(fixture.controller.observe_physical(
    physical(false, false), at_ms(5)));
  ASSERT_TRUE(fixture.controller.observe_geometry(
    geometry(-0.90, 0.05, 0.02), at_ms(6)));
  static_cast<void>(fixture.controller.tick(at_ms(7)));
  const auto decision = fixture.controller.tick(at_ms(57));
  ASSERT_EQ(State::kMoving, decision.state);
  ASSERT_TRUE(decision.publish_intent);
  EXPECT_EQ(decision.intent.KIND_BASE_MOTION, decision.intent.kind);
  EXPECT_NE(0.0, decision.intent.angular_z_rad_s);
  const double steering = std::atan(
    decision.intent.angular_z_rad_s * fixture.runtime.vehicle.motion.effective_wheelbase_m /
    decision.intent.linear_x_mps);
  EXPECT_LE(
    std::abs(steering),
    fixture.runtime.vehicle.motion.docking_correction_steering_limit_deg *
    3.14159265358979323846 / 180.0 + 1.0e-12);
  EXPECT_FALSE(decision.alignment_retry_required);
}

TEST(PrecisionDockMotionController, StraightTailRequiresStableDriftBeforeReenteringCorrection)
{
  Fixture fixture;
  bind_and_grant(fixture, goal(Goal::MANEUVER_APPROACH));
  ASSERT_TRUE(fixture.controller.observe_physical(
    physical(false, false), at_ms(5)));
  acquire_straight_tail(fixture, -0.820, 0.014, 0.016);

  // 复现本轮现场帧：仍在托盘外约0.8 m，仅航向抖到约1.09°。
  ASSERT_TRUE(fixture.controller.observe_owner_feedback(
    owner(3U, 0.0, 0.0), at_ms(100)));
  ASSERT_TRUE(fixture.controller.observe_safety_gate(safe(2U), at_ms(100)));
  ASSERT_TRUE(fixture.controller.observe_physical(
    physical(false, false, 2U), at_ms(100)));
  ASSERT_TRUE(fixture.controller.observe_geometry(
    geometry(-0.813, 0.014, -0.019, 6U), at_ms(100)));
  const auto first_drift = fixture.controller.tick(at_ms(101));
  EXPECT_EQ(State::kMoving, first_drift.state);
  EXPECT_EQ(first_drift.intent.KIND_BASE_MOTION, first_drift.intent.kind);
  EXPECT_DOUBLE_EQ(0.0, first_drift.intent.angular_z_rad_s);

  auto decision = first_drift;
  for (std::uint32_t observation = 2U;
    observation <= fixture.runtime.mission.acceptance.stable_observations;
    ++observation)
  {
    const auto now = at_ms(100 + static_cast<std::int64_t>(observation * 50U));
    ASSERT_TRUE(fixture.controller.observe_owner_feedback(
      owner(observation + 2U, 0.0, 0.0), now));
    ASSERT_TRUE(fixture.controller.observe_safety_gate(
      safe(observation + 1U), now));
    ASSERT_TRUE(fixture.controller.observe_physical(
      physical(false, false, observation + 1U), now));
    ASSERT_TRUE(fixture.controller.observe_geometry(
      geometry(-0.813, 0.014, -0.019, observation + 5U), now));
    decision = fixture.controller.tick(now + std::chrono::milliseconds(1));
  }
  EXPECT_EQ(State::kAwaitingInputs, decision.state);
  EXPECT_EQ(decision.intent.KIND_PARK, decision.intent.kind);
  EXPECT_FALSE(decision.alignment_retry_required);
}

TEST(PrecisionDockMotionController, FarAlignmentWithTurnedSteeringContinuesThePickupCurve)
{
  Fixture fixture;
  bind_and_grant(fixture, goal(Goal::MANEUVER_APPROACH));
  ASSERT_TRUE(fixture.controller.observe_physical(physical(false, false), at_ms(5)));
  ASSERT_TRUE(fixture.controller.observe_geometry(geometry(-1.0, 0.01, 0.005), at_ms(6)));
  static_cast<void>(fixture.controller.tick(at_ms(7)));
  for (std::uint64_t revision = 2U;
    revision <= fixture.runtime.mission.acceptance.stable_observations + 1U; ++revision)
  {
    const auto time = at_ms(static_cast<std::int64_t>(revision * 50U));
    ASSERT_TRUE(fixture.controller.observe_owner_feedback(owner(revision + 2U, 0.20, -0.05), time));
    ASSERT_TRUE(fixture.controller.observe_safety_gate(safe(revision, false), time));
    ASSERT_TRUE(fixture.controller.observe_physical(physical(false, false, revision), time));
    ASSERT_TRUE(fixture.controller.observe_geometry(geometry(-1.0, 0.01, 0.005, revision), time));
    const auto moving = fixture.controller.tick(time + std::chrono::milliseconds(1));
    EXPECT_EQ(moving.state, State::kMoving);
    EXPECT_EQ(moving.intent.kind, moving.intent.KIND_BASE_MOTION);
    EXPECT_LT(moving.intent.linear_x_mps, 0.0);
    EXPECT_NE(moving.intent.angular_z_rad_s, 0.0);
  }
}

TEST(PrecisionDockMotionController, OneCameraFrameCannotBecomeFiveDriftObservations)
{
  Fixture fixture;
  bind_and_grant(fixture, goal(Goal::MANEUVER_APPROACH));
  acquire_straight_tail(fixture, -0.82, 0.014, 0.016);
  ASSERT_TRUE(fixture.controller.observe_geometry(
    geometry(-0.81, 0.014, -0.019, 6U), at_ms(100)));
  // Same fresh camera frame, many controller ticks: still only one observation.
  for (int tick = 101; tick < 112; ++tick) {
    EXPECT_EQ(State::kMoving, fixture.controller.tick(at_ms(tick)).state);
  }
  // A queued old frame neither renews the lease nor invalidates the newer one.
  EXPECT_FALSE(fixture.controller.observe_geometry(
    geometry(-0.82, 0.014, 0.016), at_ms(112)));
  EXPECT_EQ(State::kMoving, fixture.controller.tick(at_ms(113)).state);
}

TEST(PrecisionDockMotionController, OneEnvelopeSpikeCannotTriggerAlignmentReplay)
{
  Fixture fixture;
  bind_and_grant(fixture, goal(Goal::MANEUVER_APPROACH));
  ASSERT_TRUE(fixture.controller.observe_geometry(geometry(-0.4, 0.151), at_ms(6)));
  static_cast<void>(fixture.controller.tick(at_ms(7)));
  for (int tick = 57; tick < 68; ++tick) {
    const auto waiting = fixture.controller.tick(at_ms(tick));
    EXPECT_EQ(waiting.intent.KIND_PARK, waiting.intent.kind);
    EXPECT_FALSE(waiting.alignment_retry_required);
  }
}

TEST(PrecisionDockMotionController, AlternatingStraightTailJitterDoesNotChatter)
{
  Fixture fixture;
  bind_and_grant(fixture, goal(Goal::MANEUVER_APPROACH));
  ASSERT_TRUE(fixture.controller.observe_physical(
    physical(false, false), at_ms(5)));
  acquire_straight_tail(fixture, -0.40, 0.016, 0.006);

  for (std::uint32_t observation = 2U; observation <= 12U; ++observation) {
    const auto now = at_ms(60 + static_cast<std::int64_t>(observation * 50U));
    ASSERT_TRUE(fixture.controller.observe_owner_feedback(
      owner(observation + 2U, 0.0, 0.0), now));
    ASSERT_TRUE(fixture.controller.observe_safety_gate(
      safe(observation + 1U), now));
    ASSERT_TRUE(fixture.controller.observe_physical(
      physical(false, false, observation + 1U), now));
    const double heading = observation % 2U == 0U ? 0.028 : 0.006;
    ASSERT_TRUE(fixture.controller.observe_geometry(
      geometry(-0.40, -0.016, heading, observation + 5U), now));
    const auto decision = fixture.controller.tick(now + std::chrono::milliseconds(1));
    EXPECT_EQ(State::kMoving, decision.state) << "observation=" << observation;
    EXPECT_EQ(decision.intent.KIND_BASE_MOTION, decision.intent.kind);
    EXPECT_DOUBLE_EQ(0.0, decision.intent.angular_z_rad_s);
  }
}

TEST(PrecisionDockMotionController, NearTargetHeadingResidualUsesBoundedOutwardCorrection)
{
  Fixture fixture;
  bind_and_grant(fixture, goal(Goal::MANEUVER_APPROACH));
  ASSERT_TRUE(fixture.controller.observe_physical(
    physical(false, false), at_ms(5)));
  // 复现现场数据：纵向已进入±2 cm容差带，但1.72°航向仍未达到严格的1°标准。
  // 此时车辆尚未插叉，应沿+x离开托盘建立一次纠偏空间，而不是永久PARK。
  ASSERT_TRUE(fixture.controller.observe_geometry(
    geometry(-0.015, 0.004, 0.030), at_ms(6)));
  static_cast<void>(fixture.controller.tick(at_ms(7)));
  const auto decision = fixture.controller.tick(at_ms(57));
  ASSERT_EQ(State::kMoving, decision.state);
  ASSERT_TRUE(decision.publish_intent);
  EXPECT_EQ(decision.intent.KIND_BASE_MOTION, decision.intent.kind);
  EXPECT_GT(decision.intent.linear_x_mps, 0.0);
  EXPECT_FALSE(decision.alignment_retry_required);
}

TEST(PrecisionDockMotionController, FieldOvershootBeforeForkTipAllowsBoundedOutwardCorrection)
{
  Fixture fixture;
  bind_and_grant(fixture, goal(Goal::MANEUVER_APPROACH));
  ASSERT_TRUE(fixture.controller.observe_physical(
    physical(false, false), at_ms(5)));
  // 复现现场交接：目标位越过4.5 cm，但托盘面x=-0.510 m，仍在
  // vehicle.yaml叉尖x=-0.455 m外约5.5 cm，必须允许向外退让纠偏。
  ASSERT_TRUE(fixture.controller.observe_geometry(
    geometry(0.045, 0.060, 0.023), at_ms(6)));
  static_cast<void>(fixture.controller.tick(at_ms(7)));
  const auto decision = fixture.controller.tick(at_ms(57));
  ASSERT_EQ(State::kMoving, decision.state);
  ASSERT_TRUE(decision.publish_intent);
  EXPECT_EQ(decision.intent.KIND_BASE_MOTION, decision.intent.kind);
  EXPECT_GT(decision.intent.linear_x_mps, 0.0);
  EXPECT_FALSE(decision.alignment_retry_required);
}

TEST(PrecisionDockMotionController, AlignedPreContactOvershootNeverContinuesIntoPallet)
{
  Fixture fixture;
  bind_and_grant(fixture, goal(Goal::MANEUVER_APPROACH));
  ASSERT_TRUE(fixture.controller.observe_physical(physical(false, false), at_ms(5)));
  // 2026-11-07停止后的几何：已越过100 mm安全位约27 mm，但叉尖仍在托盘外。
  // 横向/航向合格不能掩盖纵向越界，更不能继续输出负速度。
  ASSERT_TRUE(fixture.controller.observe_geometry(geometry(0.027, 0.023, -0.008), at_ms(6)));
  ASSERT_TRUE(fixture.controller.observe_owner_feedback(owner(3U, 0.0, -0.03), at_ms(7)));
  static_cast<void>(fixture.controller.tick(at_ms(8)));
  const auto braking = fixture.controller.tick(at_ms(58));
  EXPECT_EQ(braking.intent.KIND_PARK, braking.intent.kind);
  ASSERT_TRUE(fixture.controller.observe_owner_feedback(owner(4U), at_ms(60)));
  ASSERT_TRUE(fixture.controller.observe_safety_gate(safe(2U), at_ms(60)));
  const auto outward = fixture.controller.tick(at_ms(108));
  EXPECT_EQ(outward.intent.KIND_BASE_MOTION, outward.intent.kind);
  EXPECT_GT(outward.intent.linear_x_mps, 0.0);
  EXPECT_FALSE(outward.completion_candidate);
}

TEST(PrecisionDockMotionController, PalletAtForkTipRejectsAutomaticCorrection)
{
  Fixture fixture;
  bind_and_grant(fixture, goal(Goal::MANEUVER_APPROACH));
  ASSERT_TRUE(fixture.controller.observe_physical(
    physical(false, false), at_ms(5)));
  const double at_fork_tip = fixture.runtime.vehicle.geometry.fork_tip_x_m -
    fixture.sensors.d435i.precision_observation.desired_face_longitudinal_m.value();
  ASSERT_TRUE(fixture.controller.observe_geometry(
    geometry(at_fork_tip, 0.060, 0.023), at_ms(6)));
  static_cast<void>(fixture.controller.tick(at_ms(7)));
  const auto decision = fixture.controller.tick(at_ms(57));
  EXPECT_EQ(State::kManualReviewHold, decision.state);
  EXPECT_TRUE(decision.publish_intent);
  EXPECT_EQ(decision.intent.KIND_PARK, decision.intent.kind);
  EXPECT_FALSE(decision.alignment_retry_required);
}

TEST(PrecisionDockMotionController, OutwardRecoveryUsesAcceptedAxisEnvelope)
{
  Fixture fixture;
  bind_and_grant(fixture, goal(Goal::MANEUVER_APPROACH));
  ASSERT_TRUE(fixture.controller.observe_physical(
    physical(false, false), at_ms(5)));
  ASSERT_TRUE(fixture.controller.observe_geometry(
    geometry(-0.015, 0.004, 0.030), at_ms(6)));
  static_cast<void>(fixture.controller.tick(at_ms(7)));
  ASSERT_EQ(State::kMoving, fixture.controller.tick(at_ms(57)).state);

  // 现场外退帧：相机y值短暂超过15 cm，但按托盘面原始x投影到目标轴
  // 仍在旧工程整循环已验收的165 mm外退包络内，不能把自身纠偏误判为故障。
  ASSERT_TRUE(fixture.controller.observe_owner_feedback(
    owner(3U, 0.209, 0.08), at_ms(100)));
  ASSERT_TRUE(fixture.controller.observe_safety_gate(safe(2U, false), at_ms(100)));
  ASSERT_TRUE(fixture.controller.observe_physical(
    physical(false, false, 2U), at_ms(100)));
  ASSERT_TRUE(fixture.controller.observe_geometry(
    geometry(-1.204, 0.154, 0.006, 2U), at_ms(100)));
  const auto stopping = fixture.controller.tick(at_ms(101));
  EXPECT_EQ(State::kAwaitingInputs, stopping.state);
  EXPECT_FALSE(stopping.alignment_retry_required);

  ASSERT_TRUE(fixture.controller.observe_owner_feedback(
    owner(4U, 0.209, 0.0), at_ms(150)));
  ASSERT_TRUE(fixture.controller.observe_safety_gate(safe(3U, true), at_ms(150)));
  ASSERT_TRUE(fixture.controller.observe_physical(
    physical(false, false, 3U), at_ms(150)));
  ASSERT_TRUE(fixture.controller.observe_geometry(
    geometry(-1.220, 0.149, -0.072, 3U), at_ms(150)));
  const auto returning = fixture.controller.tick(at_ms(151));
  EXPECT_EQ(State::kMoving, returning.state);
  EXPECT_LT(returning.intent.linear_x_mps, 0.0);
  EXPECT_FALSE(returning.alignment_retry_required);
}

TEST(PrecisionDockMotionController, FieldEntryErrorConvergesBeforePickup)
{
  for (const auto & entry : {std::array<double, 3>{-0.958, 0.146, -6.5 * 3.14159265358979323846 / 180.0},
      std::array<double, 3>{0.0249822317, 0.0522405348, -0.0547160230}})
  {
    Fixture fixture;
    ASSERT_TRUE(fixture.controller.activate(at_ms(1)));
    ASSERT_TRUE(fixture.controller.bind_goal(
      goal(Goal::MANEUVER_APPROACH), binding(), at_ms(2)));

    // 复现现场pre-dock停车交接：目标在车后约0.96 m，横向14.6 cm，
    // 航向残差约-6.5°；第二组为11月11日当前停车实测。回放含3°/s舵轮响应。
    double longitudinal = entry[0];
    double lateral = entry[1];
    double heading = entry[2];
    double measured_speed = 0.0;
    double measured_steering = 0.0;
    bool moved_outward = false;
    bool moved_inward = false;
    bool completed = false;
    constexpr double dt_s = 0.05;
    constexpr double steering_rate_rad_s = 3.0 * 3.14159265358979323846 / 180.0;

    for (std::uint64_t step = 1U; step <= 1500U; ++step) {
      const auto now = at_ms(10 + static_cast<std::int64_t>(step * 50U));
      ASSERT_TRUE(fixture.controller.observe_owner_feedback(
        owner(step + 1U, measured_steering, measured_speed), now));
      ASSERT_TRUE(fixture.controller.observe_safety_gate(
        safe(step, std::abs(measured_speed) < 1.0e-9), now));
      ASSERT_TRUE(fixture.controller.observe_physical(
        physical(false, false, step), now));
      ASSERT_TRUE(fixture.controller.observe_geometry(
        geometry(longitudinal, lateral, heading, step), now));

      const auto decision = fixture.controller.tick(now);
      ASSERT_NE(State::kAlignmentRetryRequired, decision.state)
        << decision.detail << " at step " << step;
      if (decision.completion_candidate) {
        completed = true;
        break;
      }

      double commanded_speed = 0.0;
      double target_steering = measured_steering;
      if (decision.publish_intent &&
        decision.intent.kind == decision.intent.KIND_BASE_MOTION)
      {
        commanded_speed = decision.intent.linear_x_mps;
        target_steering = std::atan(
          decision.intent.angular_z_rad_s *
          fixture.runtime.vehicle.motion.effective_wheelbase_m /
          decision.intent.linear_x_mps);
        moved_outward = moved_outward || commanded_speed > 0.0;
        moved_inward = moved_inward || commanded_speed < 0.0;
      } else if (decision.publish_intent &&
        decision.intent.kind == decision.intent.KIND_STEERING_PREPARATION)
      {
        target_steering = decision.intent.steering_target_rad;
      }

      const double steering_step = steering_rate_rad_s * dt_s;
      measured_steering += std::clamp(
        target_steering - measured_steering, -steering_step, steering_step);
      measured_speed = commanded_speed;
      const double angular = measured_speed * std::tan(measured_steering) /
        fixture.runtime.vehicle.motion.effective_wheelbase_m;
      const double yaw_step = angular * dt_s;
      const double c = std::cos(yaw_step);
      const double s = std::sin(yaw_step);
      // Rotate the measured pallet face, then subtract the fixed desired face.
      // Rotating the error alone drops the camera/fork lever arm during steering.
      const auto & desired = fixture.sensors.d435i.precision_observation;
      const double desired_x = desired.desired_face_longitudinal_m.value();
      const double desired_y = desired.desired_face_lateral_m.value();
      const double translated = longitudinal + desired_x - measured_speed * dt_s;
      const double face_lateral = lateral + desired_y;
      longitudinal = c * translated + s * face_lateral - desired_x;
      lateral = -s * translated + c * face_lateral - desired_y;
      heading -= yaw_step;
    }

    EXPECT_TRUE(completed);
    EXPECT_TRUE(moved_outward);
    EXPECT_TRUE(moved_inward);
    EXPECT_LE(std::abs(longitudinal),
      fixture.runtime.mission.docking_runtime.precision_longitudinal_tolerance_m);
    EXPECT_LE(std::abs(lateral),
      fixture.runtime.mission.acceptance.pickup_lateral_tolerance_m);
    EXPECT_LT(std::abs(heading),
      fixture.runtime.mission.acceptance.pickup_heading_limit_rad);
  }
}

TEST(PrecisionDockMotionController, OneFarCameraAxisSpikeDoesNotStartRecenterPivot)
{
  Fixture fixture;
  bind_and_grant(fixture, goal(Goal::MANEUVER_APPROACH));
  // 本次静止车实测，约2.1m托盘面距离处的4.83°单帧角误差制造约13cm轴偏。
  ASSERT_TRUE(fixture.controller.observe_geometry(
    geometry(-1.56, -0.048, 0.0842994), at_ms(6)));
  static_cast<void>(fixture.controller.tick(at_ms(7)));
  const auto first = fixture.controller.tick(at_ms(57));
  EXPECT_EQ(first.intent.KIND_BASE_MOTION, first.intent.kind);
  // 重复控制周期消费同一帧不能凑成连续相机证据。
  for (const auto time : {at_ms(107), at_ms(157), at_ms(207)}) {
    EXPECT_EQ(first.intent.KIND_BASE_MOTION, fixture.controller.tick(time).intent.kind);
  }
  ASSERT_TRUE(fixture.controller.observe_owner_feedback(owner(3U), at_ms(210)));
  ASSERT_TRUE(fixture.controller.observe_safety_gate(safe(2U), at_ms(210)));
  ASSERT_TRUE(fixture.controller.observe_geometry(
    geometry(-1.55, -0.052, 0.0298451, 2U), at_ms(210)));
  const auto normal = fixture.controller.tick(at_ms(211));
  EXPECT_EQ(first.intent.KIND_BASE_MOTION, normal.intent.kind);
  EXPECT_FALSE(normal.alignment_retry_required);
}

TEST(PrecisionDockMotionController, NoOpFarRecoveryDoesNotConsumeNearCorrection)
{
  Fixture fixture;
  bind_and_grant(fixture, goal(Goal::MANEUVER_APPROACH));
  const auto sample = [&](double longitudinal, double heading, std::uint64_t revision) {
      const double raw_x = longitudinal +
        fixture.sensors.d435i.precision_observation.desired_face_longitudinal_m.value();
      const double lateral = (0.02 + raw_x * std::sin(heading)) / std::cos(heading);
      return geometry(longitudinal, lateral, heading, revision);
    };
  ASSERT_TRUE(fixture.controller.observe_geometry(sample(-1.60, 0.10, 1U), at_ms(6)));
  static_cast<void>(fixture.controller.tick(at_ms(7)));
  const auto far = fixture.controller.tick(at_ms(57));
  // 车辆已在1.55m最大外退目标之外，此时没有可执行的外退行程。
  EXPECT_EQ(far.intent.KIND_BASE_MOTION, far.intent.kind);
  EXPECT_LT(far.intent.linear_x_mps, 0.0);
  static_cast<void>(fixture.controller.tick(at_ms(58)));

  ASSERT_TRUE(fixture.controller.observe_owner_feedback(owner(3U), at_ms(100)));
  ASSERT_TRUE(fixture.controller.observe_safety_gate(safe(2U), at_ms(100)));
  ASSERT_TRUE(fixture.controller.observe_geometry(sample(-0.29, 0.06, 2U), at_ms(100)));
  const auto near = fixture.controller.tick(at_ms(101));
  EXPECT_EQ(near.intent.KIND_BASE_MOTION, near.intent.kind);
  EXPECT_GT(near.intent.linear_x_mps, 0.0);
  EXPECT_FALSE(near.alignment_retry_required);
}

TEST(PrecisionDockMotionController, OppositeAxisSpikesCannotAccumulateRecenterConfirmation)
{
  Fixture fixture;
  bind_and_grant(fixture, goal(Goal::MANEUVER_APPROACH));
  ASSERT_TRUE(fixture.controller.observe_geometry(geometry(-1.55), at_ms(6)));
  static_cast<void>(fixture.controller.tick(at_ms(7)));
  for (std::uint32_t index = 0; index < 12U; ++index) {
    const auto now = at_ms(57 + index * 50);
    ASSERT_TRUE(fixture.controller.observe_owner_feedback(owner(index + 3U), now));
    ASSERT_TRUE(fixture.controller.observe_safety_gate(safe(index + 2U), now));
    const double axis = index % 2U == 0U ? -0.12 : 0.12;
    ASSERT_TRUE(fixture.controller.observe_geometry(
      geometry(-1.55, axis, 0.0, index + 2U), now));
    const auto decision = fixture.controller.tick(now);
    EXPECT_EQ(decision.intent.KIND_BASE_MOTION, decision.intent.kind);
    EXPECT_FALSE(decision.alignment_retry_required);
  }
}

TEST(PrecisionDockMotionController, NegativeAxisUsesReviewedPivotStraightPivotRecenter)
{
  Fixture fixture;
  bind_and_grant(fixture, goal(Goal::MANEUVER_APPROACH));
  ASSERT_TRUE(fixture.controller.observe_owner_feedback(
    owner(3U, 0.0, -0.02), at_ms(5)));
  ASSERT_TRUE(fixture.controller.observe_physical(
    physical(false, false), at_ms(5)));

  // 托盘面原始x=-1.855 m（误差-1.30 m加目标-0.555 m），轴心横偏-12 cm。
  // 该偏差超过10 cm滚动曲线上限、但仍在旧实车验证的15 cm复位包络内。
  ASSERT_TRUE(fixture.controller.observe_geometry(
    geometry(-1.30, -0.12, 0.0), at_ms(6)));
  static_cast<void>(fixture.controller.tick(at_ms(7)));
  static_cast<void>(fixture.controller.tick(at_ms(8)));
  for (std::uint32_t revision = 2U;
    revision <= fixture.runtime.mission.acceptance.stable_observations; ++revision)
  {
    const auto now = at_ms(8 + revision);
    ASSERT_TRUE(fixture.controller.observe_geometry(
      geometry(-1.30, -0.12, 0.0, revision), now));
    static_cast<void>(fixture.controller.tick(now));
  }
  ASSERT_TRUE(fixture.controller.observe_owner_feedback(
    owner(4U, 0.0, -0.02), at_ms(50)));
  ASSERT_TRUE(fixture.controller.observe_safety_gate(safe(2U, false), at_ms(50)));
  const auto stop_before_pivot = fixture.controller.tick(at_ms(57));
  ASSERT_EQ(stop_before_pivot.intent.KIND_PARK, stop_before_pivot.intent.kind);

  ASSERT_TRUE(fixture.controller.observe_owner_feedback(
    owner(5U, 0.0, 0.0), at_ms(60)));
  ASSERT_TRUE(fixture.controller.observe_safety_gate(safe(3U), at_ms(60)));
  const auto pivot_out = fixture.controller.tick(at_ms(61));
  ASSERT_EQ(pivot_out.intent.KIND_DOCKING_PIVOT, pivot_out.intent.kind);
  // 负的“托盘相对车体”目标航向需要车体正向旋转。
  EXPECT_GT(pivot_out.intent.angular_z_rad_s, 0.0);
  EXPECT_GT(pivot_out.intent.steering_target_rad, 0.0);

  // Pivot rotates about the fixed-wheel axis using a nonzero driven-wheel
  // speed. Once admitted, that expected feedback must not re-arm entry PARK.
  ASSERT_TRUE(fixture.controller.observe_owner_feedback(
    owner(6U, 1.5707963267948966, 0.17), at_ms(75)));
  ASSERT_TRUE(fixture.controller.observe_safety_gate(safe(4U, false), at_ms(75)));
  const auto continuing_out = fixture.controller.tick(at_ms(76));
  EXPECT_EQ(continuing_out.intent.KIND_DOCKING_PIVOT, continuing_out.intent.kind);

  constexpr double recenter_heading = -0.17453292519943295;
  // 选择满足同一-12 cm轴偏的观测，模拟首个Pivot已到约-10°。
  const double raw_x_at_heading = -1.75;
  const double lateral_at_heading =
    (-0.12 + raw_x_at_heading * std::sin(recenter_heading)) /
    std::cos(recenter_heading);
  ASSERT_TRUE(fixture.controller.observe_owner_feedback(
    owner(7U, 1.5707963267948966, 0.0), at_ms(100)));
  ASSERT_TRUE(fixture.controller.observe_safety_gate(safe(4U), at_ms(100)));
  ASSERT_TRUE(fixture.controller.observe_physical(
    physical(false, false, 2U), at_ms(100)));
  ASSERT_TRUE(fixture.controller.observe_geometry(
    geometry(
      raw_x_at_heading - fixture.sensors.d435i.precision_observation.
      desired_face_longitudinal_m.value(),
      lateral_at_heading, recenter_heading, 6U),
    at_ms(100)));
  EXPECT_EQ(
    pivot_out.intent.KIND_PARK, fixture.controller.tick(at_ms(101)).intent.kind);
  const auto center_for_translation = fixture.controller.tick(at_ms(151));
  ASSERT_EQ(
    center_for_translation.intent.KIND_STEERING_PREPARATION,
    center_for_translation.intent.kind);
  EXPECT_DOUBLE_EQ(0.0, center_for_translation.intent.steering_target_rad);

  ASSERT_TRUE(fixture.controller.observe_owner_feedback(
    owner(8U, 0.0, 0.0), at_ms(200)));
  ASSERT_TRUE(fixture.controller.observe_safety_gate(safe(5U), at_ms(200)));
  ASSERT_TRUE(fixture.controller.observe_physical(
    physical(false, false, 3U), at_ms(200)));
  ASSERT_TRUE(fixture.controller.observe_geometry(
    geometry(
      raw_x_at_heading - fixture.sensors.d435i.precision_observation.
      desired_face_longitudinal_m.value(),
      lateral_at_heading, recenter_heading, 7U),
    at_ms(200)));
  const auto translate = fixture.controller.tick(at_ms(201));
  ASSERT_EQ(translate.intent.KIND_BASE_MOTION, translate.intent.kind);
  EXPECT_LT(translate.intent.linear_x_mps, 0.0);
  EXPECT_DOUBLE_EQ(0.0, translate.intent.angular_z_rad_s);

  // 直移已把轴偏收敛到8 mm，控制器必须先PARK，再反向Pivot回到插叉轴。
  const double centered_raw_x = -1.30;
  const double centered_lateral =
    (0.008 + centered_raw_x * std::sin(recenter_heading)) /
    std::cos(recenter_heading);
  ASSERT_TRUE(fixture.controller.observe_owner_feedback(
    owner(9U, 0.0, 0.0), at_ms(250)));
  ASSERT_TRUE(fixture.controller.observe_safety_gate(safe(6U), at_ms(250)));
  ASSERT_TRUE(fixture.controller.observe_physical(
    physical(false, false, 4U), at_ms(250)));
  ASSERT_TRUE(fixture.controller.observe_geometry(
    geometry(
      centered_raw_x - fixture.sensors.d435i.precision_observation.
      desired_face_longitudinal_m.value(),
      centered_lateral, recenter_heading, 8U),
    at_ms(250)));
  EXPECT_EQ(
    translate.intent.KIND_PARK, fixture.controller.tick(at_ms(251)).intent.kind);
  const auto pivot_home = fixture.controller.tick(at_ms(301));
  ASSERT_EQ(pivot_home.intent.KIND_DOCKING_PIVOT, pivot_home.intent.kind);
  EXPECT_LT(pivot_home.intent.angular_z_rad_s, 0.0);
  EXPECT_LT(pivot_home.intent.steering_target_rad, 0.0);

  ASSERT_TRUE(fixture.controller.observe_owner_feedback(
    owner(10U, -1.5707963267948966, -0.17), at_ms(325)));
  ASSERT_TRUE(fixture.controller.observe_safety_gate(safe(7U, false), at_ms(325)));
  const auto continuing_home = fixture.controller.tick(at_ms(326));
  EXPECT_EQ(continuing_home.intent.KIND_DOCKING_PIVOT, continuing_home.intent.kind);

  // A real hold interrupts rotation. Its removal still needs a zero-speed
  // entry before the same bound pivot can start again.
  auto held = safe(8U, false);
  held.motion_permitted = false;
  held.hard_hold_mask = 1U;
  ASSERT_TRUE(fixture.controller.observe_safety_gate(held, at_ms(350)));
  EXPECT_EQ(pivot_home.intent.KIND_PARK, fixture.controller.tick(at_ms(351)).intent.kind);
  ASSERT_TRUE(fixture.controller.observe_safety_gate(safe(9U, false), at_ms(375)));
  EXPECT_EQ(pivot_home.intent.KIND_PARK, fixture.controller.tick(at_ms(376)).intent.kind);
  ASSERT_TRUE(fixture.controller.observe_owner_feedback(owner(11U), at_ms(400)));
  ASSERT_TRUE(fixture.controller.observe_safety_gate(safe(10U), at_ms(400)));
  EXPECT_EQ(pivot_home.intent.KIND_DOCKING_PIVOT,
    fixture.controller.tick(at_ms(401)).intent.kind);
}

TEST(PrecisionDockMotionController, FinalPoseCentersSteeringBeforeCompletion)
{
  Fixture fixture;
  ASSERT_TRUE(fixture.controller.activate(at_ms(1)));
  ASSERT_TRUE(fixture.controller.bind_goal(
    goal(Goal::MANEUVER_APPROACH), binding(), at_ms(2)));
  ASSERT_TRUE(fixture.controller.observe_owner_feedback(
    owner(2U, 0.05), at_ms(3)));
  ASSERT_TRUE(fixture.controller.observe_safety_gate(safe(), at_ms(4)));
  ASSERT_TRUE(fixture.controller.observe_physical(
    physical(false, false), at_ms(5)));
  ASSERT_TRUE(fixture.controller.observe_geometry(geometry(0.01), at_ms(6)));

  static_cast<void>(fixture.controller.tick(at_ms(7)));
  const auto centering = fixture.controller.tick(at_ms(57));
  ASSERT_TRUE(centering.publish_intent);
  EXPECT_EQ(centering.intent.KIND_STEERING_PREPARATION, centering.intent.kind);
  EXPECT_DOUBLE_EQ(0.0, centering.intent.steering_target_rad);
  EXPECT_FALSE(centering.completion_candidate);
}

TEST(PrecisionDockMotionController, PickupApproachPermitsUnknownNonPositiveFacts)
{
  Fixture fixture;
  bind_and_grant(fixture, goal(Goal::MANEUVER_APPROACH));
  auto unknown = physical(false, false);
  unknown.fork_contact_known = false;
  unknown.fork_inserted_known = false;
  EXPECT_TRUE(fixture.controller.observe_physical(unknown, at_ms(5)));
  ASSERT_TRUE(fixture.controller.observe_geometry(geometry(-0.4), at_ms(6)));
  static_cast<void>(fixture.controller.tick(at_ms(7)));
  const auto held = fixture.controller.tick(at_ms(57));
  EXPECT_EQ(State::kMoving, held.state);
  EXPECT_TRUE(held.publish_intent);
  EXPECT_EQ(held.intent.KIND_BASE_MOTION, held.intent.kind);
}

TEST(PrecisionDockMotionController, InsertionRequiresFreshEvidenceAndObstacleCanResume)
{
  Fixture fixture;
  bind_and_grant(fixture, goal(Goal::MANEUVER_INSERT));
  ASSERT_TRUE(fixture.controller.observe_physical(
    physical(false, false), at_ms(5)));
  static_cast<void>(fixture.controller.tick(at_ms(6)));
  const auto evidence_hold = fixture.controller.tick(at_ms(56));
  EXPECT_EQ(State::kOperationalHold, evidence_hold.state);
  EXPECT_EQ(evidence_hold.intent.KIND_PARK, evidence_hold.intent.kind);

  const auto moving = fixture.controller.tick(at_ms(57), true);
  ASSERT_EQ(State::kMoving, moving.state);

  auto held_gate = safe(2U);
  held_gate.motion_permitted = false;
  ASSERT_TRUE(fixture.controller.observe_safety_gate(held_gate, at_ms(58)));
  const auto held = fixture.controller.tick(at_ms(59), true);
  EXPECT_EQ(State::kOperationalHold, held.state);
  EXPECT_TRUE(held.publish_intent);
  EXPECT_EQ(held.intent.KIND_PARK, held.intent.kind);
  EXPECT_FALSE(held.process_should_exit);

  ASSERT_TRUE(fixture.controller.observe_owner_feedback(owner(3U), at_ms(60)));
  ASSERT_TRUE(fixture.controller.observe_safety_gate(safe(3U), at_ms(60)));
  ASSERT_TRUE(fixture.controller.observe_physical(
    physical(false, false, 2U), at_ms(60)));
  EXPECT_EQ(State::kMoving, fixture.controller.tick(at_ms(61), true).state);

  // 发过运动意图但三源尚未证明越过不可重放边界时，Owner租约短缺
  // 只撤销运动许可；实际是否需要人工复核由三源融合器决定。
  const auto owner_gap = fixture.controller.tick(at_ms(400), true);
  EXPECT_EQ(State::kOperationalHold, owner_gap.state);
  EXPECT_EQ(owner_gap.intent.KIND_PARK, owner_gap.intent.kind);
}

TEST(PrecisionDockMotionController, InsertionAcceleratesAndSlowsUsingVerifiedRemainingTravel)
{
  Fixture fixture;
  bind_and_grant(fixture, goal(Goal::MANEUVER_INSERT));
  ASSERT_TRUE(fixture.controller.observe_physical(physical(false, false), at_ms(5)));
  static_cast<void>(fixture.controller.tick(at_ms(6), true, 0.98));
  double peak = 0.0;
  for (std::uint64_t revision = 3U; revision <= 22U; ++revision) {
    const auto time = at_ms(static_cast<std::int64_t>(revision * 50U));
    ASSERT_TRUE(fixture.controller.observe_owner_feedback(owner(revision), time));
    ASSERT_TRUE(fixture.controller.observe_safety_gate(safe(revision), time));
    ASSERT_TRUE(fixture.controller.observe_physical(physical(false, false, revision), time));
    const auto moving = fixture.controller.tick(time + std::chrono::milliseconds(1), true, 0.80);
    ASSERT_EQ(moving.intent.kind, moving.intent.KIND_BASE_MOTION);
    EXPECT_LT(moving.intent.linear_x_mps, 0.0);
    EXPECT_DOUBLE_EQ(moving.intent.angular_z_rad_s, 0.0);
    peak = std::max(peak, std::abs(moving.intent.linear_x_mps));
  }
  EXPECT_DOUBLE_EQ(peak, fixture.runtime.vehicle.motion.insertion_speed_max_mps);
  EXPECT_LE(peak, fixture.runtime.vehicle.motion.insertion_speed_max_mps);
  const auto near_end = fixture.controller.tick(at_ms(1102), true, 0.04);
  ASSERT_EQ(near_end.intent.kind, near_end.intent.KIND_BASE_MOTION);
  EXPECT_DOUBLE_EQ(near_end.intent.linear_x_mps,
    -fixture.runtime.vehicle.motion.precision_speed_min_mps);

  auto held_gate = safe(23U);
  held_gate.motion_permitted = false;
  ASSERT_TRUE(fixture.controller.observe_safety_gate(held_gate, at_ms(1103)));
  EXPECT_EQ(fixture.controller.tick(at_ms(1104), true, 0.40).intent.kind,
    tjy_forklift_interfaces::msg::VehicleIntent::KIND_PARK);
  ASSERT_TRUE(fixture.controller.observe_safety_gate(safe(24U), at_ms(1105)));
  const auto resumed = fixture.controller.tick(at_ms(1106), true, 0.40);
  EXPECT_DOUBLE_EQ(resumed.intent.linear_x_mps,
    -fixture.runtime.vehicle.motion.precision_speed_min_mps);
}

TEST(PrecisionDockMotionController, ForkTravelCompletionWaitsForFreshZeroTraction)
{
  for (const bool insert : {true, false}) {
    Fixture fixture;
    bind_and_grant(fixture, goal(insert ? Goal::MANEUVER_INSERT : Goal::MANEUVER_WITHDRAW,
      insert ? "station_1" : "station_2"));
    ASSERT_TRUE(fixture.controller.observe_owner_feedback(
      owner(3U, 0.0, insert ? -0.03 : 0.03), at_ms(5)));
    ASSERT_TRUE(fixture.controller.observe_safety_gate(safe(2U, false), at_ms(5)));
    ASSERT_TRUE(fixture.controller.observe_physical(physical(insert, insert), at_ms(5)));
    static_cast<void>(fixture.controller.tick(at_ms(6), true));
    const auto braking = fixture.controller.tick(at_ms(7), true);
    EXPECT_EQ(braking.intent.kind, braking.intent.KIND_PARK);
    EXPECT_FALSE(braking.completion_candidate);
    EXPECT_FALSE(braking.process_should_exit);
    EXPECT_EQ(braking.state, State::kAwaitingInputs);
    // 不能拿过期零速放行，等三类当前输入更新后才完成。
    const auto expired = fixture.controller.tick(at_ms(1000), true);
    EXPECT_FALSE(expired.completion_candidate);
    ASSERT_TRUE(fixture.controller.observe_owner_feedback(owner(4U), at_ms(1001)));
    ASSERT_TRUE(fixture.controller.observe_safety_gate(safe(3U), at_ms(1001)));
    ASSERT_TRUE(fixture.controller.observe_physical(physical(insert, insert, 2U), at_ms(1001)));
    const auto stopped = fixture.controller.tick(at_ms(1002), true);
    EXPECT_EQ(stopped.intent.kind, stopped.intent.KIND_PARK);
    EXPECT_TRUE(stopped.completion_candidate) << stopped.detail;
  }
}

TEST(PrecisionDockMotionController, PreContactSafetyHoldPausesActionWatchdog)
{
  auto runtime = tjy_forklift_config::load_runtime_configuration(
    TJY_VEHICLE_CONFIG_PATH, TJY_MISSION_CONFIG_PATH);
  runtime.mission.docking_runtime.precision_action_timeout_s = 0.10;
  const auto sensors = tjy_forklift_sensors::parse_sensor_configuration_file(
    TJY_SENSOR_CONFIG_PATH);
  Controller controller(tjy_forklift_docking::make_precision_dock_motion_config(
      runtime.vehicle, runtime.mission, sensors));

  ASSERT_TRUE(controller.activate(at_ms(1)));
  ASSERT_TRUE(controller.bind_goal(
    goal(Goal::MANEUVER_APPROACH), binding(), at_ms(2)));
  ASSERT_TRUE(controller.observe_owner_feedback(owner(), at_ms(3)));
  auto held_gate = safe();
  held_gate.motion_permitted = false;
  ASSERT_TRUE(controller.observe_safety_gate(held_gate, at_ms(4)));
  static_cast<void>(controller.tick(at_ms(5)));  // 新权限代先发送PARK。
  EXPECT_EQ(State::kOperationalHold, controller.tick(at_ms(200)).state);

  ASSERT_TRUE(controller.observe_owner_feedback(owner(3U), at_ms(201)));
  ASSERT_TRUE(controller.observe_safety_gate(safe(2U), at_ms(201)));
  ASSERT_TRUE(controller.observe_geometry(geometry(-0.90), at_ms(201)));
  const auto resumed = controller.tick(at_ms(202));
  EXPECT_EQ(State::kMoving, resumed.state);
  EXPECT_TRUE(resumed.publish_intent);
  EXPECT_EQ(resumed.intent.KIND_BASE_MOTION, resumed.intent.kind);
}

}  // namespace

TEST(PrecisionDockMotionController, OneFavorableFieldFrameDoesNotInterruptPickupCurve)
{
  Fixture fixture;
  bind_and_grant(fixture, goal(Goal::MANEUVER_APPROACH));
  ASSERT_TRUE(fixture.controller.observe_owner_feedback(owner(3U, 0.12), at_ms(5)));
  // Recorded round3 frames at 1794565136.533 and 1794565136.644.
  ASSERT_TRUE(fixture.controller.observe_geometry(
    geometry(-0.97752, 0.02097, -0.00430), at_ms(6)));
  static_cast<void>(fixture.controller.tick(at_ms(7)));
  for (int tick = 57; tick < 68; ++tick) {
    const auto decision = fixture.controller.tick(at_ms(tick));
    EXPECT_EQ(decision.intent.KIND_BASE_MOTION, decision.intent.kind);
    EXPECT_NE(decision.intent.angular_z_rad_s, 0.0);
  }
  ASSERT_TRUE(fixture.controller.observe_geometry(
    geometry(-0.97549, 0.01853, -0.02093, 2U), at_ms(70)));
  const auto misaligned = fixture.controller.tick(at_ms(71));
  EXPECT_EQ(misaligned.intent.KIND_BASE_MOTION, misaligned.intent.kind);
  for (std::uint32_t frame = 1U;
    frame <= fixture.runtime.mission.acceptance.stable_observations; ++frame)
  {
    const auto now = at_ms(75 + frame);
    ASSERT_TRUE(fixture.controller.observe_geometry(
      geometry(-0.97752, 0.02097, -0.00430, frame + 2U), now));
    const auto decision = fixture.controller.tick(now);
    // 仍距托盘约1 m且实测舵轮未回中，多帧对齐也继续曲线，避免提前停车。
    EXPECT_EQ(decision.intent.KIND_BASE_MOTION, decision.intent.kind);
    EXPECT_FALSE(decision.alignment_retry_required);
  }
  ASSERT_TRUE(fixture.controller.observe_owner_feedback(owner(4U, 0.0), at_ms(90)));
  const auto centered = fixture.controller.tick(at_ms(91));
  EXPECT_EQ(centered.intent.KIND_BASE_MOTION, centered.intent.kind);
  EXPECT_DOUBLE_EQ(centered.intent.angular_z_rad_s, 0.0);
}

TEST(PrecisionDockMotionController, TailBoundaryWaitsForDistinctAlignedFramesWithoutRetry)
{
  Fixture fixture;
  bind_and_grant(fixture, goal(Goal::MANEUVER_APPROACH));
  ASSERT_TRUE(fixture.controller.observe_geometry(geometry(-0.29, 0.003, 0.01), at_ms(6)));
  static_cast<void>(fixture.controller.tick(at_ms(7)));
  auto decision = fixture.controller.tick(at_ms(57));
  EXPECT_EQ(State::kAwaitingInputs, decision.state);
  EXPECT_FALSE(decision.alignment_retry_required);
  for (std::uint32_t frame = 2U;
    frame <= fixture.runtime.mission.acceptance.stable_observations; ++frame)
  {
    const auto now = at_ms(60 + frame);
    ASSERT_TRUE(fixture.controller.observe_geometry(geometry(-0.29, 0.003, 0.01, frame), now));
    decision = fixture.controller.tick(now);
    EXPECT_FALSE(decision.alignment_retry_required);
  }
  EXPECT_EQ(State::kMoving, decision.state);
  EXPECT_DOUBLE_EQ(0.0, decision.intent.angular_z_rad_s);
  EXPECT_LT(decision.intent.linear_x_mps, 0.0);
}

TEST(PrecisionDockMotionController, GeometryLeaseGapRestartsStraightTailConfirmation)
{
  Fixture fixture;
  bind_and_grant(fixture, goal(Goal::MANEUVER_APPROACH));
  ASSERT_TRUE(fixture.controller.observe_owner_feedback(owner(3U, 0.12), at_ms(5)));
  ASSERT_TRUE(fixture.controller.observe_geometry(geometry(-0.9, 0.01, 0.005), at_ms(6)));
  static_cast<void>(fixture.controller.tick(at_ms(7)));
  static_cast<void>(fixture.controller.tick(at_ms(57)));
  for (std::uint32_t frame = 2U;
    frame < fixture.runtime.mission.acceptance.stable_observations; ++frame)
  {
    const auto now = at_ms(60 + frame);
    ASSERT_TRUE(fixture.controller.observe_geometry(geometry(-0.9, 0.01, 0.005, frame), now));
    static_cast<void>(fixture.controller.tick(now));
  }
  ASSERT_TRUE(fixture.controller.observe_owner_feedback(owner(4U, 0.12), at_ms(800)));
  ASSERT_TRUE(fixture.controller.observe_safety_gate(safe(2U), at_ms(800)));
  EXPECT_EQ(State::kAwaitingInputs, fixture.controller.tick(at_ms(801)).state);
  ASSERT_TRUE(fixture.controller.observe_geometry(geometry(-0.9, 0.01, 0.005, 5U), at_ms(805)));
  const auto result = fixture.controller.tick(at_ms(806));
  EXPECT_EQ(result.intent.KIND_BASE_MOTION, result.intent.kind);
  EXPECT_NE(result.intent.angular_z_rad_s, 0.0);
}

TEST(PrecisionDockMotionController, WithdrawalRampsToConfiguredSpeedWithoutIntermediateParking)
{
  Fixture fixture;
  bind_and_grant(fixture, goal(Goal::MANEUVER_WITHDRAW, "station_2"));
  static_cast<void>(fixture.controller.tick(at_ms(5), true));
  double previous = 0.0;
  for (std::uint64_t i = 1; i <= 30; ++i) {
    const auto time = at_ms(5 + 50 * i);
    ASSERT_TRUE(fixture.controller.observe_owner_feedback(owner(i + 2), time));
    ASSERT_TRUE(fixture.controller.observe_safety_gate(safe(i + 1), time));
    ASSERT_TRUE(fixture.controller.observe_physical(physical(true, true, i), time));
    const auto decision = fixture.controller.tick(time, true);
    ASSERT_EQ(decision.state, State::kMoving) << decision.detail;
    ASSERT_EQ(decision.intent.kind, decision.intent.KIND_BASE_MOTION);
    const double speed = decision.intent.linear_x_mps;
    EXPECT_GE(speed, fixture.runtime.vehicle.motion.precision_speed_min_mps);
    EXPECT_LE(speed, fixture.runtime.vehicle.motion.withdrawal_speed_max_mps);
    if (i == 1) {EXPECT_DOUBLE_EQ(speed, 0.03);}
    if (i > 1) {
      EXPECT_GE(speed, previous);
      EXPECT_LE(speed - previous, 0.005 + 1e-9);
    }
    if (i == 26) {EXPECT_NEAR(speed, 0.15, 1e-9);}
    previous = speed;
  }
  EXPECT_DOUBLE_EQ(previous, 0.15);
  auto blocked = safe(40U);
  blocked.motion_permitted = false;
  ASSERT_TRUE(fixture.controller.observe_safety_gate(blocked, at_ms(1510)));
  EXPECT_EQ(fixture.controller.tick(at_ms(1510), true).intent.kind,
    tjy_forklift_interfaces::msg::VehicleIntent::KIND_PARK);
  ASSERT_TRUE(fixture.controller.observe_safety_gate(safe(41U), at_ms(1560)));
  EXPECT_DOUBLE_EQ(fixture.controller.tick(at_ms(1560), true).intent.linear_x_mps, 0.03);
}


TEST(PrecisionDockMotionController, RecordedPivotExitStartsCurveBeforeNearPalletRecovery)
{
  Fixture fixture;
  bind_and_grant(fixture, goal(Goal::MANEUVER_APPROACH));
  ASSERT_TRUE(fixture.controller.observe_geometry(geometry(-1.531, -0.0522, -0.00312), at_ms(5)));
  static_cast<void>(fixture.controller.tick(at_ms(6)));
  for (std::uint64_t i = 1; i <= 6; ++i) {
    const auto time = at_ms(6 + 50 * i);
    ASSERT_TRUE(fixture.controller.observe_owner_feedback(owner(i + 2), time));
    ASSERT_TRUE(fixture.controller.observe_safety_gate(safe(i + 1), time));
    ASSERT_TRUE(fixture.controller.observe_geometry(
      geometry(-1.531 + i * 0.004, -0.0522 + i * 0.001, -0.00312, i + 1), time));
    const auto decision = fixture.controller.tick(time);
    ASSERT_EQ(decision.state, State::kMoving) << decision.detail;
    EXPECT_EQ(decision.intent.kind, decision.intent.KIND_BASE_MOTION);
    EXPECT_LT(decision.intent.linear_x_mps, 0.0);
    EXPECT_NE(decision.intent.angular_z_rad_s, 0.0);
    EXPECT_FALSE(decision.alignment_retry_required);
  }
}
