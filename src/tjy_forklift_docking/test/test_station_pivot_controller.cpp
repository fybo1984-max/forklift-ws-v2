#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_docking/station_pivot_controller.hpp"

namespace docking = tjy_forklift_docking;
namespace config = tjy_forklift_config;
using namespace std::chrono_literals;

namespace
{

constexpr double kPi = 3.14159265358979323846;
const docking::StationPivotController::TimePoint kStart{};

config::RuntimeConfiguration runtime_config()
{
  return config::load_runtime_configuration(
    TJY_VEHICLE_CONFIG_PATH, TJY_MISSION_CONFIG_PATH);
}

tjy_forklift_interfaces::msg::HardwareFeedback owner(
  std::uint64_t revision, double traction, double steering)
{
  using Message = tjy_forklift_interfaces::msg::HardwareFeedback;
  Message value;
  value.authority_ack_valid = true;
  value.accepted_authority = Message::AUTHORITY_DOCKING;
  value.accepted_authority_epoch = 7U;
  value.traction_valid = true;
  value.traction_speed_mps = traction;
  value.steering_valid = true;
  value.steering_angle_rad = steering;
  value.controller_fault_valid = true;
  value.controller_fault_code = 0U;
  value.feedback_revision = revision;
  value.health_revision = revision;
  return value;
}

tjy_forklift_interfaces::msg::SafetyGate safety(
  std::uint64_t revision, bool permitted = true)
{
  tjy_forklift_interfaces::msg::SafetyGate value;
  value.gate_revision = revision;
  value.motion_permitted = permitted;
  value.stationary_feedback_fresh = true;
  return value;
}

tjy_forklift_interfaces::msg::LocalizationQuality localization(
  std::uint64_t revision, bool permitted = true)
{
  tjy_forklift_interfaces::msg::LocalizationQuality value;
  value.revision = revision;
  value.motion_permitted = permitted;
  return value;
}

geometry_msgs::msg::PoseStamped pose(double x, double y, double yaw)
{
  geometry_msgs::msg::PoseStamped value;
  value.header.frame_id = "map";
  value.pose.position.x = x;
  value.pose.position.y = y;
  value.pose.orientation.z = std::sin(yaw / 2.0);
  value.pose.orientation.w = std::cos(yaw / 2.0);
  return value;
}

docking::StationPivotGoal goal()
{
  return {1U, 2U, 7U, "station_1", 1.0, 2.0, 0.0};
}

void observe_ready(
  docking::StationPivotController & controller,
  std::uint64_t revision, double yaw,
  double traction = 0.0, double steering = 0.0,
  docking::StationPivotController::TimePoint now = kStart)
{
  ASSERT_TRUE(controller.observe_owner_feedback(
      owner(revision, traction, steering), now));
  ASSERT_TRUE(controller.observe_safety_gate(safety(revision), now));
  ASSERT_TRUE(controller.observe_localization(localization(revision), now));
  ASSERT_TRUE(controller.observe_pose(pose(1.0, 2.0, yaw), now));
}

}  // namespace

TEST(StationPivotController, UsesOnlyExistingAuthoritativeYamlValues)
{
  const auto runtime = runtime_config();
  const auto value = docking::make_station_pivot_config(
    runtime.vehicle, runtime.mission);
  EXPECT_EQ(value.map_frame, runtime.mission.frame_id);
  EXPECT_NEAR(value.steering_endpoint_rad, kPi / 2.0, 1.0e-12);
  EXPECT_DOUBLE_EQ(
    value.steering_tolerance_rad,
    runtime.mission.acceptance.pickup_heading_limit_rad);
  EXPECT_DOUBLE_EQ(
    value.target_yaw_tolerance_rad,
    runtime.mission.acceptance.placement_yaw_tolerance_rad);
  EXPECT_DOUBLE_EQ(
    value.wheel_speed_mps,
    runtime.vehicle.motion.docking_pivot_yaw_rate_rad_s *
    runtime.vehicle.motion.effective_wheelbase_m);
  EXPECT_NEAR(
    value.wheel_speed_mps / value.effective_wheelbase_m, 0.20, 1.0e-12);
}

TEST(StationPivotController, ReachesYawThenParksAndRecenters)
{
  const auto runtime = runtime_config();
  docking::StationPivotController controller(
    docking::make_station_pivot_config(runtime.vehicle, runtime.mission));
  ASSERT_TRUE(controller.set_lifecycle_active(true, kStart));
  ASSERT_TRUE(controller.start(goal(), kStart));
  observe_ready(controller, 1U, kPi / 2.0);

  auto state = controller.tick(kStart);
  ASSERT_EQ(state.state, docking::StationPivotState::kSteeringToEndpoint);
  ASSERT_TRUE(state.intent.has_value());
  EXPECT_EQ(state.intent->kind, state.intent->KIND_STEERING_PREPARATION);
  EXPECT_NEAR(state.intent->steering_target_rad, -kPi / 2.0, 1.0e-12);

  ASSERT_TRUE(controller.observe_owner_feedback(owner(2U, 0.0, -kPi / 2.0), kStart + 10ms));
  state = controller.tick(kStart + 10ms);
  EXPECT_EQ(state.state, docking::StationPivotState::kPivoting);
  ASSERT_TRUE(state.intent.has_value());
  EXPECT_EQ(state.intent->kind, state.intent->KIND_PARK);

  state = controller.tick(kStart + 20ms);
  ASSERT_TRUE(state.intent.has_value());
  EXPECT_EQ(state.intent->kind, state.intent->KIND_DOCKING_PIVOT);
  EXPECT_LT(state.intent->angular_z_rad_s, 0.0);
  EXPECT_NEAR(state.intent->steering_target_rad, -kPi / 2.0, 1.0e-12);

  ASSERT_TRUE(controller.observe_pose(pose(1.0, 2.0, 0.02), kStart + 30ms));
  ASSERT_TRUE(controller.observe_owner_feedback(owner(3U, 0.04, -kPi / 2.0), kStart + 30ms));
  state = controller.tick(kStart + 30ms);
  EXPECT_EQ(state.state, docking::StationPivotState::kParkingAtTarget);
  EXPECT_EQ(state.intent->kind, state.intent->KIND_PARK);

  ASSERT_TRUE(controller.observe_owner_feedback(owner(4U, 0.0, -kPi / 2.0), kStart + 40ms));
  state = controller.tick(kStart + 40ms);
  EXPECT_EQ(state.state, docking::StationPivotState::kRecentering);
  EXPECT_EQ(state.intent->kind, state.intent->KIND_STEERING_PREPARATION);
  EXPECT_DOUBLE_EQ(state.intent->steering_target_rad, 0.0);

  ASSERT_TRUE(controller.observe_owner_feedback(owner(5U, 0.0, 0.0), kStart + 50ms));
  state = controller.tick(kStart + 50ms);
  EXPECT_EQ(state.state, docking::StationPivotState::kSucceeded);
  EXPECT_TRUE(state.terminal);
  EXPECT_TRUE(state.success);
  EXPECT_FALSE(state.process_should_exit);

  EXPECT_FALSE(controller.release_goal(1U, 999U, kStart + 60ms));
  EXPECT_TRUE(controller.release_goal(1U, 2U, kStart + 60ms));
  auto next_goal = goal();
  next_goal.action_token = 3U;
  next_goal.owner_authority_epoch = 8U;
  next_goal.station_id = "station_2";
  EXPECT_TRUE(controller.start(next_goal, kStart + 60ms));
}

TEST(StationPivotController, RecenteringWaitsForResidualTractionToReachZero)
{
  const auto runtime = runtime_config();
  docking::StationPivotController controller(
    docking::make_station_pivot_config(runtime.vehicle, runtime.mission));
  ASSERT_TRUE(controller.set_lifecycle_active(true, kStart));
  ASSERT_TRUE(controller.start(goal(), kStart));
  observe_ready(controller, 1U, kPi / 2.0, 0.0, -kPi / 2.0);

  static_cast<void>(controller.tick(kStart));
  static_cast<void>(controller.tick(kStart + 10ms));
  ASSERT_TRUE(controller.observe_pose(pose(1.0, 2.0, 0.02), kStart + 20ms));
  ASSERT_TRUE(controller.observe_owner_feedback(
      owner(2U, 0.04, -kPi / 2.0), kStart + 20ms));
  auto state = controller.tick(kStart + 20ms);
  ASSERT_EQ(state.state, docking::StationPivotState::kParkingAtTarget);

  ASSERT_TRUE(controller.observe_owner_feedback(
      owner(3U, 0.0, -kPi / 2.0), kStart + 30ms));
  state = controller.tick(kStart + 30ms);
  ASSERT_EQ(state.state, docking::StationPivotState::kRecentering);

  ASSERT_TRUE(controller.observe_owner_feedback(
      owner(4U, 0.01, -kPi / 2.0), kStart + 40ms));
  state = controller.tick(kStart + 40ms);
  EXPECT_EQ(state.state, docking::StationPivotState::kRecentering);
  ASSERT_TRUE(state.intent.has_value());
  EXPECT_EQ(state.intent->kind, state.intent->KIND_PARK);
  EXPECT_FALSE(state.terminal);

  ASSERT_TRUE(controller.observe_owner_feedback(
      owner(5U, 0.0, -kPi / 2.0), kStart + 50ms));
  state = controller.tick(kStart + 50ms);
  EXPECT_EQ(state.state, docking::StationPivotState::kRecentering);
  ASSERT_TRUE(state.intent.has_value());
  EXPECT_EQ(state.intent->kind, state.intent->KIND_STEERING_PREPARATION);

  ASSERT_TRUE(controller.observe_owner_feedback(owner(6U, 0.0, 0.0), kStart + 60ms));
  state = controller.tick(kStart + 60ms);
  EXPECT_EQ(state.state, docking::StationPivotState::kSucceeded);
  EXPECT_TRUE(state.terminal);
  EXPECT_TRUE(state.success);
}

TEST(StationPivotController, ObstacleHoldResumesSameGoalFromCurrentYaw)
{
  const auto runtime = runtime_config();
  docking::StationPivotController controller(
    docking::make_station_pivot_config(runtime.vehicle, runtime.mission));
  ASSERT_TRUE(controller.set_lifecycle_active(true, kStart));
  ASSERT_TRUE(controller.start(goal(), kStart));
  observe_ready(controller, 1U, kPi / 2.0, 0.0, -kPi / 2.0);

  auto state = controller.tick(kStart);
  ASSERT_EQ(state.state, docking::StationPivotState::kPivoting);
  state = controller.tick(kStart + 10ms);
  ASSERT_EQ(state.intent->kind, state.intent->KIND_DOCKING_PIVOT);

  ASSERT_TRUE(controller.observe_safety_gate(safety(2U, false), kStart + 20ms));
  state = controller.tick(kStart + 20ms);
  EXPECT_EQ(state.state, docking::StationPivotState::kOperationalHold);
  EXPECT_EQ(state.intent->kind, state.intent->KIND_PARK);
  EXPECT_FALSE(state.terminal);

  ASSERT_TRUE(controller.observe_safety_gate(safety(3U, true), kStart + 30ms));
  ASSERT_TRUE(controller.observe_pose(pose(1.0, 2.0, 1.0), kStart + 30ms));
  ASSERT_TRUE(controller.observe_owner_feedback(owner(2U, 0.0, -kPi / 2.0), kStart + 30ms));
  state = controller.tick(kStart + 30ms);
  EXPECT_EQ(state.state, docking::StationPivotState::kPivoting);
  EXPECT_EQ(state.intent->kind, state.intent->KIND_DOCKING_PIVOT);
}

TEST(StationPivotController, NonFiniteOwnerValueParksInsteadOfPivoting)
{
  const auto runtime = runtime_config();
  docking::StationPivotController controller(
    docking::make_station_pivot_config(runtime.vehicle, runtime.mission));
  ASSERT_TRUE(controller.set_lifecycle_active(true, kStart));
  ASSERT_TRUE(controller.start(goal(), kStart));
  ASSERT_TRUE(controller.observe_safety_gate(safety(1U), kStart));
  ASSERT_TRUE(controller.observe_localization(localization(1U), kStart));
  ASSERT_TRUE(controller.observe_pose(pose(1.0, 2.0, kPi / 2.0), kStart));

  auto invalid = owner(1U, std::numeric_limits<double>::quiet_NaN(), -kPi / 2.0);
  ASSERT_TRUE(controller.observe_owner_feedback(invalid, kStart));
  const auto state = controller.tick(kStart);
  EXPECT_EQ(state.state, docking::StationPivotState::kOperationalHold);
  ASSERT_TRUE(state.intent.has_value());
  EXPECT_EQ(state.intent->kind, state.intent->KIND_PARK);
  EXPECT_FALSE(state.terminal);
  EXPECT_FALSE(state.process_should_exit);

  ASSERT_TRUE(controller.observe_owner_feedback(
      owner(2U, 0.0, -kPi / 2.0), kStart + 10ms));
  const auto recovered = controller.tick(kStart + 10ms);
  EXPECT_EQ(recovered.state, docking::StationPivotState::kPivoting);
  EXPECT_FALSE(recovered.terminal);
}

TEST(StationPivotController, HoldBeforeFirstHealthyTickCannotSkipPhysicalPivot)
{
  const auto runtime = runtime_config();
  docking::StationPivotController controller(
    docking::make_station_pivot_config(runtime.vehicle, runtime.mission));
  ASSERT_TRUE(controller.set_lifecycle_active(true, kStart));
  ASSERT_TRUE(controller.start(goal(), kStart));

  auto state = controller.tick(kStart);
  ASSERT_EQ(state.state, docking::StationPivotState::kOperationalHold);
  ASSERT_TRUE(state.intent.has_value());
  EXPECT_EQ(state.intent->kind, state.intent->KIND_PARK);

  observe_ready(controller, 1U, kPi / 2.0, 0.0, 0.0, kStart + 10ms);
  state = controller.tick(kStart + 10ms);
  ASSERT_EQ(state.state, docking::StationPivotState::kSteeringToEndpoint);
  ASSERT_TRUE(state.intent.has_value());
  EXPECT_EQ(state.intent->kind, state.intent->KIND_STEERING_PREPARATION);
  EXPECT_NEAR(state.intent->steering_target_rad, -kPi / 2.0, 1.0e-12);
  EXPECT_FALSE(state.terminal);

  ASSERT_TRUE(controller.observe_owner_feedback(
      owner(2U, 0.0, -kPi / 2.0), kStart + 20ms));
  state = controller.tick(kStart + 20ms);
  ASSERT_EQ(state.state, docking::StationPivotState::kPivoting);
  EXPECT_EQ(state.intent->kind, state.intent->KIND_PARK);

  state = controller.tick(kStart + 30ms);
  ASSERT_TRUE(state.intent.has_value());
  EXPECT_EQ(state.intent->kind, state.intent->KIND_DOCKING_PIVOT);
  EXPECT_LT(state.intent->angular_z_rad_s, 0.0);
  EXPECT_NEAR(state.intent->steering_target_rad, -kPi / 2.0, 1.0e-12);
  EXPECT_FALSE(state.terminal);
}

TEST(StationPivotController, StableSafetyAndLocalizationHeartbeatsRenewFreshness)
{
  const auto runtime = runtime_config();
  const auto config_value = docking::make_station_pivot_config(
    runtime.vehicle, runtime.mission);
  docking::StationPivotController controller(config_value);
  ASSERT_TRUE(controller.set_lifecycle_active(true, kStart));
  ASSERT_TRUE(controller.start(goal(), kStart));
  observe_ready(controller, 1U, kPi / 2.0, 0.0, 0.0, kStart);
  static_cast<void>(controller.tick(kStart));

  const auto lease = std::min(config_value.safety_timeout, config_value.localization_timeout);
  const auto step = lease * 3 / 4;
  ASSERT_TRUE(controller.observe_owner_feedback(owner(2U, 0.0, 0.0), kStart + step));
  ASSERT_TRUE(controller.observe_safety_gate(safety(1U), kStart + step));
  ASSERT_TRUE(controller.observe_localization(localization(1U), kStart + step));
  ASSERT_TRUE(controller.observe_pose(pose(1.0, 2.0, kPi / 2.0), kStart + step));

  ASSERT_TRUE(controller.observe_owner_feedback(owner(3U, 0.0, 0.0), kStart + 2 * step));
  ASSERT_TRUE(controller.observe_safety_gate(safety(1U), kStart + 2 * step));
  ASSERT_TRUE(controller.observe_localization(localization(1U), kStart + 2 * step));
  ASSERT_TRUE(controller.observe_pose(pose(1.0, 2.0, kPi / 2.0), kStart + 2 * step));
  const auto state = controller.tick(kStart + 2 * step);
  EXPECT_NE(state.state, docking::StationPivotState::kOperationalHold);

  auto moving = safety(1U);
  moving.stationary = false;
  EXPECT_TRUE(controller.observe_safety_gate(moving, kStart + 2 * step + 1ms));

  auto contradictory = safety(1U, false);
  EXPECT_FALSE(controller.observe_safety_gate(contradictory, kStart + 2 * step + 2ms));
}

TEST(StationPivotController, RejectsBadInitialAxisAndLargePostMotionDrift)
{
  const auto runtime = runtime_config();
  const auto config_value = docking::make_station_pivot_config(
    runtime.vehicle, runtime.mission);

  docking::StationPivotController initial(config_value);
  ASSERT_TRUE(initial.set_lifecycle_active(true, kStart));
  ASSERT_TRUE(initial.start(goal(), kStart));
  ASSERT_TRUE(initial.observe_owner_feedback(owner(1U, 0.0, 0.0), kStart));
  ASSERT_TRUE(initial.observe_safety_gate(safety(1U), kStart));
  ASSERT_TRUE(initial.observe_localization(localization(1U), kStart));
  ASSERT_TRUE(initial.observe_pose(pose(1.145, 2.0, kPi / 2.0), kStart));
  auto state = initial.tick(kStart);
  EXPECT_EQ(state.state, docking::StationPivotState::kParkingAtTarget);
  EXPECT_FALSE(state.alignment_retry_required);
  state = initial.tick(kStart + 1ms);
  EXPECT_EQ(state.state, docking::StationPivotState::kRecentering);
  state = initial.tick(kStart + 2ms);
  EXPECT_EQ(state.state, docking::StationPivotState::kAlignmentRetryRequired);
  EXPECT_TRUE(state.alignment_retry_required);
  EXPECT_TRUE(state.terminal);
  EXPECT_TRUE(initial.release_goal(1U, 2U, kStart + 3ms));

  docking::StationPivotController moving(config_value);
  ASSERT_TRUE(moving.set_lifecycle_active(true, kStart));
  ASSERT_TRUE(moving.start(goal(), kStart));
  observe_ready(moving, 1U, kPi / 2.0, 0.0, -kPi / 2.0);
  static_cast<void>(moving.tick(kStart));
  static_cast<void>(moving.tick(kStart + 10ms));
  ASSERT_TRUE(moving.observe_pose(pose(1.16, 2.0, 1.0), kStart + 20ms));
  state = moving.tick(kStart + 20ms);
  EXPECT_EQ(state.state, docking::StationPivotState::kParkingAtTarget);
  EXPECT_EQ(state.intent->kind, state.intent->KIND_PARK);
  state = moving.tick(kStart + 21ms);
  EXPECT_EQ(state.state, docking::StationPivotState::kRecentering);
  EXPECT_FALSE(state.alignment_retry_required);
  EXPECT_EQ(state.intent->kind, state.intent->KIND_STEERING_PREPARATION);
  EXPECT_DOUBLE_EQ(state.intent->steering_target_rad, 0.0);
  ASSERT_TRUE(moving.observe_owner_feedback(owner(2U, 0.0, 0.0), kStart + 30ms));
  state = moving.tick(kStart + 30ms);
  EXPECT_EQ(state.state, docking::StationPivotState::kAlignmentRetryRequired);
  EXPECT_TRUE(state.alignment_retry_required);
  EXPECT_EQ(state.intent->kind, state.intent->KIND_PARK);
  EXPECT_TRUE(moving.release_goal(1U, 2U, kStart + 40ms));
}

TEST(StationPivotController, MeasuresPostMotionDriftFromAcceptedStartPose)
{
  const auto runtime = runtime_config();
  const auto config_value = docking::make_station_pivot_config(
    runtime.vehicle, runtime.mission);
  docking::StationPivotController controller(config_value);
  ASSERT_TRUE(controller.set_lifecycle_active(true, kStart));
  ASSERT_TRUE(controller.start(goal(), kStart));

  // 起点距理论轴心10 cm，仍在14 cm起步准入范围内。
  ASSERT_TRUE(controller.observe_owner_feedback(owner(1U, 0.0, -kPi / 2.0), kStart));
  ASSERT_TRUE(controller.observe_safety_gate(safety(1U), kStart));
  ASSERT_TRUE(controller.observe_localization(localization(1U), kStart));
  ASSERT_TRUE(controller.observe_pose(pose(1.10, 2.0, kPi / 2.0), kStart));
  auto state = controller.tick(kStart);
  ASSERT_EQ(state.state, docking::StationPivotState::kPivoting);
  static_cast<void>(controller.tick(kStart + 10ms));

  // 绝对轴心误差增至15.6 cm，但相对实际起点只漂移5.6 cm，不应误触发重试。
  ASSERT_TRUE(controller.observe_pose(pose(1.156, 2.0, 1.0), kStart + 20ms));
  state = controller.tick(kStart + 20ms);
  EXPECT_EQ(state.state, docking::StationPivotState::kPivoting);
  EXPECT_FALSE(state.alignment_retry_required);

  // 从实际起点漂移超过15 cm时，仍应停车并返回安全对齐点。
  ASSERT_TRUE(controller.observe_pose(pose(1.251, 2.0, 0.8), kStart + 30ms));
  state = controller.tick(kStart + 30ms);
  EXPECT_EQ(state.state, docking::StationPivotState::kParkingAtTarget);
  ASSERT_TRUE(state.intent.has_value());
  EXPECT_EQ(state.intent->kind, state.intent->KIND_PARK);
}
