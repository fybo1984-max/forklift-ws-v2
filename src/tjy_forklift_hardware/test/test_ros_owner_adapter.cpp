#include <chrono>
#include <cmath>
#include <stdexcept>
#include <variant>

#include <gtest/gtest.h>

#include "tjy_forklift_hardware/ros_owner_adapter.hpp"

namespace hw = tjy_forklift_hardware;
namespace interfaces = tjy_forklift_interfaces::msg;
using namespace std::chrono_literals;

TEST(RosOwnerAdapter, DecodesAuthorityAndRejectsInvalidEpochOrKind)
{
  interfaces::ControlAuthority authority;
  authority.authority = interfaces::ControlAuthority::AUTHORITY_DOCKING;
  authority.epoch = 4U;
  const auto decoded = hw::decode_control_authority(authority);
  ASSERT_TRUE(decoded.has_value());
  EXPECT_EQ(decoded->first, hw::ControlAuthority::kDocking);
  EXPECT_EQ(decoded->second, 4U);

  authority.epoch = 0U;
  EXPECT_FALSE(hw::decode_control_authority(authority).has_value());
  authority.epoch = 5U;
  authority.authority = 99U;
  EXPECT_FALSE(hw::decode_control_authority(authority).has_value());
}

TEST(RosOwnerAdapter, DecodesUnambiguousSiIntentAndRejectsSmuggledFields)
{
  interfaces::VehicleIntent message;
  message.source = interfaces::VehicleIntent::SOURCE_NAVIGATION;
  message.authority_epoch = 2U;
  message.sequence = 7U;
  message.kind = interfaces::VehicleIntent::KIND_BASE_MOTION;
  message.linear_x_mps = 0.2;
  message.angular_z_rad_s = -0.1;
  const auto decoded = hw::decode_vehicle_intent(message);
  ASSERT_TRUE(decoded.has_value());
  ASSERT_TRUE(std::holds_alternative<hw::BaseMotionIntent>(decoded->payload));
  EXPECT_DOUBLE_EQ(std::get<hw::BaseMotionIntent>(decoded->payload).linear_x_mps, 0.2);

  message.fork_target_height_m = 0.1;
  EXPECT_FALSE(hw::decode_vehicle_intent(message).has_value());
  message.fork_target_height_m = 0.0;
  message.linear_x_mps = std::nan("");
  EXPECT_FALSE(hw::decode_vehicle_intent(message).has_value());
}

TEST(RosOwnerAdapter, DecodesDockingPivotWithoutTreatingItAsNav2Motion)
{
  tjy_forklift_interfaces::msg::VehicleIntent message;
  message.source = message.SOURCE_DOCKING;
  message.authority_epoch = 9U;
  message.sequence = 3U;
  message.kind = message.KIND_DOCKING_PIVOT;
  message.angular_z_rad_s = -0.05;
  message.steering_target_rad = -1.5707963267948966;

  const auto decoded = hw::decode_vehicle_intent(message);
  ASSERT_TRUE(decoded.has_value());
  ASSERT_TRUE(std::holds_alternative<hw::DockingPivotIntent>(decoded->payload));
  const auto pivot = std::get<hw::DockingPivotIntent>(decoded->payload);
  EXPECT_DOUBLE_EQ(pivot.target_angle_rad, message.steering_target_rad);
  EXPECT_DOUBLE_EQ(pivot.angular_z_rad_s, message.angular_z_rad_s);

  message.linear_x_mps = 0.01;
  EXPECT_FALSE(hw::decode_vehicle_intent(message).has_value());
}

TEST(RosOwnerAdapter, SafetyPermitUsesLocalReceiptLeaseAndPreservesHold)
{
  const hw::MonotonicTime start{};
  hw::SafetyGateInbox inbox(250ms);
  auto missing = inbox.evaluate(true, start);
  EXPECT_FALSE(missing.safety_permit_fresh);

  interfaces::SafetyGate message;
  message.motion_permitted = true;
  message.stationary_feedback_fresh = true;
  message.stationary = true;
  message.gate_revision = 10U;
  ASSERT_TRUE(inbox.observe(message, start + 1ms));
  const auto fresh = inbox.evaluate(true, start + 2ms);
  EXPECT_TRUE(fresh.safety_permit_fresh);
  EXPECT_TRUE(fresh.stationary_feedback_fresh);
  EXPECT_TRUE(fresh.stationary);

  const auto stale = inbox.evaluate(true, start + 251ms);
  EXPECT_FALSE(stale.safety_permit_fresh);
  EXPECT_GT(stale.gate_revision, fresh.gate_revision);

  message.motion_permitted = false;
  message.hard_hold_mask = 0x04U;
  message.gate_revision = 11U;
  ASSERT_TRUE(inbox.observe(message, start + 252ms));
  const auto held = inbox.evaluate(true, start + 253ms);
  EXPECT_FALSE(held.safety_permit_fresh);
  EXPECT_EQ(held.hard_hold_mask, 0x04U);
}

TEST(RosOwnerAdapter, StationaryTelemetryUpdatesWithoutSafetyRevision)
{
  const hw::MonotonicTime start{};
  hw::SafetyGateInbox inbox(250ms);
  interfaces::SafetyGate message;
  message.motion_permitted = true;
  message.stationary_feedback_fresh = true;
  message.stationary = true;
  message.gate_revision = 7U;
  ASSERT_TRUE(inbox.observe(message, start));
  const auto stopped = inbox.evaluate(true, start);

  message.stationary = false;
  ASSERT_TRUE(inbox.observe(message, start + 1ms));
  const auto moving = inbox.evaluate(true, start + 1ms);
  EXPECT_FALSE(moving.stationary);
  EXPECT_EQ(moving.gate_revision, stopped.gate_revision);
}

TEST(RosOwnerAdapter, GateRevisionOrClockRegressionLatchesVisibleHold)
{
  const hw::MonotonicTime start{};
  hw::SafetyGateInbox inbox(250ms);
  interfaces::SafetyGate message;
  message.motion_permitted = true;
  message.gate_revision = 2U;
  ASSERT_TRUE(inbox.observe(message, start + 10ms));
  message.gate_revision = 1U;
  EXPECT_FALSE(inbox.observe(message, start + 20ms));
  const auto decision = inbox.evaluate(true, start + 21ms);
  EXPECT_TRUE(inbox.fault_latched());
  EXPECT_NE(decision.hard_hold_mask & hw::kRosOwnerAdapterFaultHold, 0U);
  EXPECT_FALSE(decision.safety_permit_fresh);
}

TEST(RosOwnerAdapter, ExternalGateCannotClaimOwnerReservedHoldBits)
{
  const hw::MonotonicTime start{};
  hw::SafetyGateInbox inbox(250ms);
  interfaces::SafetyGate message;
  message.motion_permitted = true;
  message.gate_revision = 1U;
  message.hard_hold_mask = hw::kHardwareHealthHold;
  EXPECT_FALSE(inbox.observe(message, start));
  const auto decision = inbox.evaluate(true, start);
  EXPECT_NE(decision.hard_hold_mask & hw::kRosOwnerAdapterFaultHold, 0U);
  EXPECT_FALSE(decision.safety_permit_fresh);
}

TEST(OwnerLifecycleSafetyState, InactiveAndTerminalStatesCannotLeakMotion)
{
  hw::OwnerLifecycleSafetyState lifecycle;
  const hw::OwnerExternalGates permitted{true, true, true, true, 0U, 7U};

  auto constrained = lifecycle.constrain(permitted);
  EXPECT_FALSE(constrained.safety_permit_fresh);
  EXPECT_NE(constrained.hard_hold_mask & hw::kRosOwnerLifecycleInactiveHold, 0U);
  EXPECT_FALSE(lifecycle.activate());

  ASSERT_TRUE(lifecycle.mark_configured());
  EXPECT_FALSE(lifecycle.mark_configured());
  ASSERT_TRUE(lifecycle.activate());
  constrained = lifecycle.constrain(permitted);
  EXPECT_TRUE(constrained.safety_permit_fresh);
  EXPECT_EQ(constrained.hard_hold_mask, 0U);

  ASSERT_TRUE(lifecycle.latch_terminal_hold());
  EXPECT_FALSE(lifecycle.latch_terminal_hold());
  EXPECT_FALSE(lifecycle.activate());
  constrained = lifecycle.constrain(permitted);
  EXPECT_FALSE(constrained.safety_permit_fresh);
  EXPECT_NE(constrained.hard_hold_mask & hw::kRosOwnerLifecycleInactiveHold, 0U);
}

TEST(OwnerLifecycleSafetyState, MalformedInputIsPersistentAndForkUnsafe)
{
  hw::OwnerLifecycleSafetyState lifecycle;
  ASSERT_TRUE(lifecycle.mark_configured());
  ASSERT_TRUE(lifecycle.activate());
  ASSERT_TRUE(lifecycle.latch_input_fault());
  EXPECT_FALSE(lifecycle.latch_input_fault());
  EXPECT_FALSE(lifecycle.activate());

  const auto constrained = lifecycle.constrain(
    {true, true, true, true, 0U, 1U});
  EXPECT_FALSE(constrained.safety_permit_fresh);
  EXPECT_NE(constrained.hard_hold_mask & hw::kRosOwnerAdapterFaultHold, 0U);
  const auto fork = hw::make_ros_fork_admission(constrained, lifecycle);
  EXPECT_TRUE(fork.irreversible_fault);
  EXPECT_FALSE(fork.safety_permit_fresh);
  EXPECT_EQ(
    fork.reversible_hold_reason,
    hw::ForkHeightOperationalHoldReason::kSafetyGate);
}

TEST(OwnerLifecycleSafetyState, OrdinarySafetyHoldKeepsForkRecoveryReversible)
{
  hw::OwnerLifecycleSafetyState lifecycle;
  ASSERT_TRUE(lifecycle.mark_configured());
  ASSERT_TRUE(lifecycle.activate());
  const auto constrained = lifecycle.constrain(
    {true, false, true, true, 4U, 2U});
  const auto fork = hw::make_ros_fork_admission(constrained, lifecycle);
  EXPECT_FALSE(fork.irreversible_fault);
  EXPECT_EQ(
    fork.reversible_hold_reason,
    hw::ForkHeightOperationalHoldReason::kSafetyGate);
}

TEST(HardwareFeedbackAdapter, PublishesTheOwnerDecodedSnapshotAndLinkState)
{
  hw::HardwareFeedbackAdapter adapter("base_footprint");
  ASSERT_TRUE(adapter.observe_authority_ack(hw::ControlAuthority::kNavigation, 9U));
  hw::CanOwnerRuntimeCycle cycle;
  cycle.link_monitor.kind = hw::CanLinkMonitorReceiveKind::kSnapshots;
  cycle.link_monitor.count = 2U;
  cycle.link_monitor.snapshots[0] = {
    hw::CanBusRole::kDriveLift, hw::CanLinkState::kErrorWarning,
    {3U, 4U, 5U}};
  cycle.link_monitor.snapshots[1] = {
    hw::CanBusRole::kSteering, hw::CanLinkState::kErrorActive,
    {6U, 7U, 8U}};
  cycle.owner.feedback_monitoring_armed = true;
  cycle.owner.session.emplace();
  cycle.owner.session->feedback.traction = hw::TractionFeedback{100, 0.125};
  cycle.owner.session->feedback.steering =
    hw::SteeringFeedback{55442, 1.5, false};
  cycle.owner.session->feedback.fork_height =
    hw::ForkHeightFeedback{19982U, 0.096, true, true};
  cycle.owner.session->feedback.controller_fault =
    hw::ControllerFaultFeedback{0U, false};
  cycle.owner.session->feedback.revision = 17U;
  cycle.owner.session->owner.health.gate_revision = 42U;

  ASSERT_TRUE(adapter.observe(cycle));
  const auto message = adapter.message();
  EXPECT_EQ(message.header.frame_id, "base_footprint");
  EXPECT_TRUE(message.authority_ack_valid);
  EXPECT_EQ(message.accepted_authority, interfaces::HardwareFeedback::AUTHORITY_NAVIGATION);
  EXPECT_EQ(message.accepted_authority_epoch, 9U);
  EXPECT_TRUE(message.traction_valid);
  EXPECT_DOUBLE_EQ(message.traction_speed_mps, 0.125);
  EXPECT_TRUE(message.steering_valid);
  EXPECT_EQ(message.steering_encoder_raw, 55442);
  EXPECT_NEAR(message.steering_angle_rad, 1.5 * std::acos(-1.0) / 180.0, 1.0e-12);
  EXPECT_TRUE(message.fork_height_valid);
  EXPECT_DOUBLE_EQ(message.fork_height_m, 0.096);
  EXPECT_TRUE(message.controller_fault_valid);
  EXPECT_EQ(message.feedback_revision, 17U);
  EXPECT_EQ(message.health_revision, 42U);
  EXPECT_EQ(
    message.drive_lift_link_state,
    interfaces::HardwareFeedback::LINK_ERROR_WARNING);
  EXPECT_EQ(message.drive_lift_counters[0], 3U);
  EXPECT_EQ(message.drive_lift_counters[1], 4U);
  EXPECT_EQ(message.drive_lift_counters[2], 5U);
  EXPECT_EQ(
    message.steering_link_state,
    interfaces::HardwareFeedback::LINK_ERROR_ACTIVE);
  EXPECT_EQ(message.steering_counters[2], 8U);
}

TEST(HardwareFeedbackAdapter, AuthorityAckIsMonotonicAndOwnerAcceptedOnly)
{
  hw::HardwareFeedbackAdapter adapter("base_footprint");
  EXPECT_FALSE(adapter.message().authority_ack_valid);
  ASSERT_TRUE(adapter.observe_authority_ack(hw::ControlAuthority::kNavigation, 4U));
  EXPECT_TRUE(adapter.observe_authority_ack(hw::ControlAuthority::kNavigation, 4U));
  EXPECT_FALSE(adapter.observe_authority_ack(hw::ControlAuthority::kDocking, 4U));
  EXPECT_TRUE(adapter.fault_latched());
  EXPECT_NE(adapter.message().persistent_health_reasons & hw::kHealthInternalFault, 0U);
}

TEST(HardwareFeedbackAdapter, RestoredNoneAckExposesDurableEpochHighWatermark)
{
  hw::HardwareFeedbackAdapter adapter("base_footprint");
  ASSERT_TRUE(adapter.observe_authority_ack(hw::ControlAuthority::kNone, 41U));
  const auto message = adapter.message();
  EXPECT_TRUE(message.authority_ack_valid);
  EXPECT_EQ(
    message.accepted_authority,
    interfaces::HardwareFeedback::AUTHORITY_NONE);
  EXPECT_EQ(message.accepted_authority_epoch, 41U);
  EXPECT_FALSE(adapter.fault_latched());
}

TEST(HardwareFeedbackAdapter, FreshnessMasksInvalidateOnlyTheirOwnChannels)
{
  hw::HardwareFeedbackAdapter adapter("base_footprint");
  hw::CanOwnerRuntimeCycle cycle;
  cycle.link_monitor.kind = hw::CanLinkMonitorReceiveKind::kWouldBlock;
  cycle.owner.feedback_monitoring_armed = true;
  cycle.owner.session.emplace();
  cycle.owner.session->feedback.traction = hw::TractionFeedback{0, 0.0};
  cycle.owner.session->feedback.steering =
    hw::SteeringFeedback{55442, 0.0, false};
  cycle.owner.session->feedback.fork_height =
    hw::ForkHeightFeedback{19982U, 0.096, true, true};
  cycle.owner.session->feedback.controller_fault =
    hw::ControllerFaultFeedback{9U, true};
  cycle.owner.session->owner.health.transient_stale_feedback_mask =
    1U << static_cast<std::uint8_t>(hw::FeedbackChannel::kSteering);
  cycle.owner.session->owner.health.persistent_stale_feedback_mask =
    1U << static_cast<std::uint8_t>(hw::FeedbackChannel::kForkHeight);

  ASSERT_TRUE(adapter.observe(cycle));
  const auto message = adapter.message();
  EXPECT_TRUE(message.traction_valid);
  EXPECT_FALSE(message.steering_valid);
  EXPECT_FALSE(message.fork_height_valid);
  EXPECT_TRUE(message.controller_fault_valid);
  EXPECT_EQ(message.controller_fault_code, 9U);
}

TEST(HardwareFeedbackAdapter, InvalidRuntimeEvidenceLatchesVisibleDiagnostic)
{
  EXPECT_THROW(
    static_cast<void>(hw::HardwareFeedbackAdapter("")),
    std::invalid_argument);
  hw::HardwareFeedbackAdapter adapter("base_footprint");
  auto initial = adapter.message();
  EXPECT_FALSE(initial.traction_valid);
  EXPECT_NE(initial.transient_health_reasons & hw::kFeedbackNotArmed, 0U);

  hw::CanOwnerRuntimeCycle malformed;
  malformed.link_monitor.kind = hw::CanLinkMonitorReceiveKind::kSnapshots;
  malformed.link_monitor.count = 0U;
  EXPECT_FALSE(adapter.observe(malformed));
  EXPECT_TRUE(adapter.fault_latched());
  const auto failed = adapter.message();
  EXPECT_NE(failed.persistent_health_reasons & hw::kHealthInternalFault, 0U);
}
