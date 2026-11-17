#include <chrono>

#include <gtest/gtest.h>

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_hardware/can_owner_event_loop.hpp"
#include "tjy_forklift_hardware/hardware_runtime_config.hpp"

namespace hw = tjy_forklift_hardware;
using namespace std::chrono_literals;

TEST(HardwareRuntimeConfig, ReverseInsertionFeedbackKeepsMeasuredDirection)
{
  const auto vehicle = tjy_forklift_config::parse_vehicle_configuration_file(
    TJY_VEHICLE_CONFIG_PATH);
  const auto runtime = hw::make_hardware_runtime_config(vehicle);
  // 2026-11-07倒车插叉时，旧-1标定发布+0.037633 m/s，对应原始-290 rpm。
  // 此帧是由监测值反算的离线样本，并非现场原始CAN抓包。
  const auto decoded = hw::decode_feedback(
    hw::make_frame(0x188, {0xDE, 0xFE, 0, 0, 0, 0, 0, 0}), runtime.protocol);
  ASSERT_TRUE(decoded.has_value());
  const auto feedback = std::get<hw::TractionFeedback>(*decoded);
  EXPECT_EQ(feedback.rpm, -290);
  EXPECT_NEAR(feedback.speed_mps, -0.03763255208333333, 1e-10);
}

TEST(HardwareRuntimeConfig, AdaptsOnlyAuthoritativeVehicleValues)
{
  const auto vehicle = tjy_forklift_config::parse_vehicle_configuration_file(
    TJY_VEHICLE_CONFIG_PATH);
  const auto runtime = hw::make_hardware_runtime_config(vehicle);

  EXPECT_EQ(runtime.operating_mode, hw::CanOwnerOperatingMode::kProduction);

  EXPECT_EQ(
    runtime.authority_epoch_state_path,
    "/var/lib/tjy_forklift/authority_epoch.state");
  EXPECT_EQ(runtime.transport.owner_lock_directory, "/run/lock");
  EXPECT_EQ(runtime.transport.drive_lift_interface, "can_drive_lift");
  EXPECT_EQ(runtime.transport.drive_lift_bitrate, 125000U);
  EXPECT_EQ(runtime.transport.steering_interface, "can_steering");
  EXPECT_EQ(runtime.transport.steering_bitrate, 1000000U);
  EXPECT_EQ(runtime.owner_core.arbiter.intent_timeout, 250ms);
  EXPECT_EQ(runtime.safety_gate_timeout, 250ms);
  EXPECT_EQ(runtime.fault_clear_settle, 300ms);
  EXPECT_EQ(runtime.contactor_settle, 200ms);
  EXPECT_TRUE(runtime.traction_no_response.enabled);
  EXPECT_DOUBLE_EQ(runtime.traction_no_response.minimum_motion_feedback_rpm, 10.0);
  EXPECT_EQ(runtime.traction_no_response.motion_confirmation, 200ms);
  EXPECT_EQ(runtime.traction_no_response.recovery_timeout, 3s);
  EXPECT_EQ(runtime.traction_no_response.fault_timeout, 5s);
  EXPECT_EQ(runtime.traction_no_response.traction_feedback_timeout, 500ms);
  EXPECT_EQ(
    runtime.traction_no_response.controller_fault_feedback_timeout, 500ms);
  EXPECT_EQ(
    runtime.ros.control_authority_topic,
    "/forklift/hardware/control_authority");
  EXPECT_EQ(runtime.ros.vehicle_intent_topic, "/forklift/hardware/vehicle_intent");
  EXPECT_EQ(
    runtime.ros.docking_transfer_status_topic,
    "/forklift/hardware/docking_transfer_status");
  EXPECT_EQ(
    runtime.ros.parking_hold_request_topic,
    "/forklift/hardware/parking_hold_request");
  EXPECT_EQ(runtime.ros.mission_load_state_topic, "/forklift/mission/load_state");
  EXPECT_EQ(runtime.ros.safety_gate_topic, "/forklift/safety/gate");
  EXPECT_EQ(runtime.ros.safety_context_topic, "/forklift/safety/context");
  EXPECT_EQ(runtime.ros.hardware_feedback_topic, "/forklift/hardware/feedback");
  EXPECT_EQ(runtime.ros.feedback_frame_id, "base_footprint");
  EXPECT_EQ(runtime.owner_core.health.required_feedback_mask, 0x0FU);
  EXPECT_EQ(runtime.owner_core.health.feedback_timeouts[0], 500ms);
  EXPECT_EQ(runtime.owner_core.health.feedback_timeouts[1], 750ms);
  EXPECT_EQ(runtime.owner_core.health.feedback_timeouts[2], 250ms);
  EXPECT_EQ(runtime.owner_core.health.feedback_timeouts[3], 500ms);
  EXPECT_EQ(runtime.feedback_recovery_timeout, 5s);
  EXPECT_EQ(runtime.owner_core.parking.frame_gap, 3ms);
  EXPECT_EQ(runtime.owner_core.parking.drive_lift_period, 60ms);
  EXPECT_EQ(runtime.owner_core.parking.steering_period, 100ms);
  EXPECT_EQ(runtime.owner_core.steering_hold_min_raw, -3717034);
  EXPECT_EQ(runtime.owner_core.steering_hold_max_raw, 3827918);
  EXPECT_EQ(runtime.protocol.steering_center_raw, 55442);
  EXPECT_DOUBLE_EQ(runtime.command_encoder.effective_wheelbase_m, 0.875911);
  EXPECT_DOUBLE_EQ(runtime.command_encoder.wheel_speed_limit_mps, vehicle.motion.maximum_steered_wheel_speed_mps);
  EXPECT_EQ(runtime.command_encoder.minimum_nonzero_traction_demand, 200U);
  EXPECT_EQ(runtime.command_encoder.maximum_traction_demand, vehicle.motion.maximum_traction_demand);
  EXPECT_EQ(runtime.steering_target.frame_gap, 3ms);
  EXPECT_EQ(runtime.steering_target.group_period, 100ms);
  EXPECT_EQ(runtime.steering_target.target_min_raw, -3675578);
  EXPECT_EQ(runtime.steering_target.target_max_raw, 3786462);
  EXPECT_EQ(runtime.drive_lift_group.frame_gap, 3ms);
  EXPECT_EQ(runtime.drive_lift_group.group_period, 60ms);
  EXPECT_EQ(runtime.drive_lift_group.minimum_traction_demand, 200U);
  EXPECT_EQ(runtime.drive_lift_group.maximum_traction_demand, vehicle.motion.maximum_traction_demand);
  EXPECT_EQ(runtime.drive_lift_group.lift_up_demand, 32U);
  EXPECT_EQ(runtime.drive_lift_group.lift_down_demand, 32U);
  EXPECT_DOUBLE_EQ(runtime.fork_height_controller.pickup_dropoff_target_m, 0.095721);
  EXPECT_DOUBLE_EQ(runtime.fork_height_controller.transport_target_m, 0.200);
  EXPECT_DOUBLE_EQ(runtime.fork_height_controller.settle_stability_delta_m, 0.002);
  EXPECT_EQ(runtime.fork_height_controller.lift_up_demand, 32U);
  EXPECT_EQ(runtime.fork_height_controller.lift_down_demand, 32U);
  EXPECT_EQ(runtime.fork_height_controller.intent_timeout, 250ms);
  EXPECT_EQ(runtime.fork_height_controller.feedback_timeout, 250ms);
  EXPECT_EQ(runtime.fork_height_controller.settle_duration, 500ms);
  EXPECT_EQ(runtime.fork_height_controller.motion_timeout, 30s);

  const auto session = hw::make_can_owner_send_session_config(runtime);
  EXPECT_EQ(session.owner.parking.frame_gap, 3ms);
  EXPECT_EQ(session.steering_target.group_period, 100ms);
  EXPECT_EQ(session.drive_lift.group_period, 60ms);
  EXPECT_EQ(session.fork_height.intent_timeout, 250ms);
  EXPECT_TRUE(session.startup.enabled);
  EXPECT_EQ(session.operating_mode, hw::CanOwnerOperatingMode::kProduction);
  EXPECT_EQ(session.startup.fault_clear_settle, 300ms);
  EXPECT_EQ(session.startup.contactor_settle, 200ms);
  EXPECT_TRUE(session.traction_no_response.enabled);
  EXPECT_FALSE(session.ordinary_bus_error_is_terminal);

  const auto event_loop = hw::make_can_owner_event_loop_config(runtime);
  EXPECT_EQ(event_loop.cycle_period, 3ms);
  EXPECT_EQ(event_loop.required_feedback_mask, 0x0FU);
  EXPECT_EQ(event_loop.feedback_recovery_timeout, 5s);
}

TEST(HardwareRuntimeConfig, ParkOnlyAcceptanceDisablesAllStartupWrites)
{
  const auto vehicle = tjy_forklift_config::parse_vehicle_configuration_file(
    TJY_VEHICLE_CONFIG_PATH);
  const auto runtime = hw::make_hardware_runtime_config(
    vehicle, hw::CanOwnerOperatingMode::kParkOnlyAcceptance);
  const auto session = hw::make_can_owner_send_session_config(runtime);

  EXPECT_EQ(
    runtime.operating_mode, hw::CanOwnerOperatingMode::kParkOnlyAcceptance);
  EXPECT_EQ(
    session.operating_mode, hw::CanOwnerOperatingMode::kParkOnlyAcceptance);
  EXPECT_FALSE(session.startup.enabled);
  EXPECT_FALSE(session.traction_no_response.enabled);
}

TEST(HardwareRuntimeConfig, MotionAcceptanceUsesVerifiedStartupSequence)
{
  const auto vehicle = tjy_forklift_config::parse_vehicle_configuration_file(
    TJY_VEHICLE_CONFIG_PATH);
  const auto runtime = hw::make_hardware_runtime_config(
    vehicle, hw::CanOwnerOperatingMode::kMotionAcceptance);
  const auto session = hw::make_can_owner_send_session_config(runtime);

  EXPECT_EQ(runtime.operating_mode, hw::CanOwnerOperatingMode::kMotionAcceptance);
  EXPECT_EQ(session.operating_mode, hw::CanOwnerOperatingMode::kMotionAcceptance);
  EXPECT_TRUE(session.startup.enabled);
  EXPECT_FALSE(session.traction_no_response.enabled);
}

TEST(HardwareRuntimeConfig, RejectsNonSocketCanOrAliasedTransport)
{
  auto vehicle = tjy_forklift_config::parse_vehicle_configuration_file(
    TJY_VEHICLE_CONFIG_PATH);
  vehicle.can.driver_api = "other";
  EXPECT_THROW(hw::make_hardware_runtime_config(vehicle), std::invalid_argument);

  vehicle = tjy_forklift_config::parse_vehicle_configuration_file(
    TJY_VEHICLE_CONFIG_PATH);
  vehicle.can.steering.interface = vehicle.can.drive_lift.interface;
  EXPECT_THROW(hw::make_hardware_runtime_config(vehicle), std::invalid_argument);

  vehicle = tjy_forklift_config::parse_vehicle_configuration_file(
    TJY_VEHICLE_CONFIG_PATH);
  vehicle.can.feedback_recovery_timeout_s = 0.75;
  EXPECT_THROW(hw::make_hardware_runtime_config(vehicle), std::invalid_argument);
}
