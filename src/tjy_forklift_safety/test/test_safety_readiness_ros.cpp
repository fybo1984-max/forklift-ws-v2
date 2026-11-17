#include <chrono>
#include <stdexcept>

#include <gtest/gtest.h>
#include <lifecycle_msgs/msg/state.hpp>

#include "tjy_forklift_safety/safety_gate_lifecycle_node.hpp"

namespace safety = tjy_forklift_safety;
using namespace std::chrono_literals;

TEST(SafetyReadinessRos, ValidatesAuthoritativePublisherContract)
{
  safety::SafetyReadinessNodeConfig valid;
  valid.topic = "/forklift/bringup/readiness";
  valid.heartbeat_period = 100ms;
  valid.gate_publication_timeout = 250ms;
  valid.gate_level = safety::SafetyReadinessGateLevel::kOfflineAccepted;
  EXPECT_NO_THROW(safety::validate_safety_readiness_node_config(valid));

  auto invalid = valid;
  invalid.topic = "relative/readiness";
  EXPECT_THROW(
    safety::validate_safety_readiness_node_config(invalid),
    std::invalid_argument);
  invalid = valid;
  invalid.heartbeat_period = 250ms;
  EXPECT_THROW(
    safety::validate_safety_readiness_node_config(invalid),
    std::invalid_argument);
}

TEST(SafetyReadinessRos, BuildsGateOnlyFromThreeYamlAcceptanceRecords)
{
  tjy_forklift_config::VehicleConfiguration vehicle;
  tjy_forklift_sensors::SensorConfiguration sensors;
  tjy_forklift_config::MissionConfiguration mission;
  vehicle.can.safety_gate_timeout_s = 0.25;
  mission.bringup_runtime.readiness_topic = "/forklift/bringup/readiness";
  mission.bringup_runtime.tick_period_s = 0.05;

  auto config = safety::make_safety_readiness_node_config(
    vehicle, sensors, mission);
  EXPECT_EQ(config.gate_level, safety::SafetyReadinessGateLevel::kOfflineAccepted);
  EXPECT_EQ(config.heartbeat_period, 50ms);
  EXPECT_EQ(config.gate_publication_timeout, 250ms);

  vehicle.can.owner_runtime.field_acceptance_accepted = true;
  sensors.olei_near_field.field_acceptance_accepted = true;
  mission.bringup_runtime.safety_field_acceptance_accepted = true;
  config = safety::make_safety_readiness_node_config(vehicle, sensors, mission);
  EXPECT_EQ(config.gate_level, safety::SafetyReadinessGateLevel::kFieldAccepted);
}

TEST(SafetyReadinessRos, RuntimeStateComesOnlyFromAggregateLifecycle)
{
  using State = lifecycle_msgs::msg::State;
  EXPECT_EQ(
    safety::safety_runtime_state_from_lifecycle(State::PRIMARY_STATE_UNCONFIGURED),
    safety::SafetyReadinessRuntimeState::kUnconfigured);
  EXPECT_EQ(
    safety::safety_runtime_state_from_lifecycle(State::PRIMARY_STATE_INACTIVE),
    safety::SafetyReadinessRuntimeState::kInactive);
  EXPECT_EQ(
    safety::safety_runtime_state_from_lifecycle(State::PRIMARY_STATE_ACTIVE),
    safety::SafetyReadinessRuntimeState::kActive);
  EXPECT_EQ(
    safety::safety_runtime_state_from_lifecycle(State::PRIMARY_STATE_FINALIZED),
    safety::SafetyReadinessRuntimeState::kFault);
  EXPECT_EQ(
    safety::safety_runtime_state_from_lifecycle(State::TRANSITION_STATE_ACTIVATING),
    safety::SafetyReadinessRuntimeState::kUnknown);
}

TEST(SafetyReadinessRos, MessageIsSafetyAndCannotClaimOwnerFeedback)
{
  safety::SafetyReadinessReport report;
  report.gate_level = safety::SafetyReadinessGateLevel::kFieldAccepted;
  report.runtime_state = safety::SafetyReadinessRuntimeState::kActive;
  report.healthy = true;
  report.hold_heartbeat_confirmed = true;
  report.feedback_fresh = true;
  report.evidence_revision = 9U;
  builtin_interfaces::msg::Time stamp;
  stamp.sec = 12;
  stamp.nanosec = 34U;

  const auto message = safety::make_safety_readiness_message(report, stamp);
  EXPECT_EQ(message.module, message.MODULE_SAFETY);
  EXPECT_EQ(message.gate_level, message.GATE_FIELD_ACCEPTED);
  EXPECT_EQ(message.runtime_state, message.STATE_ACTIVE);
  EXPECT_TRUE(message.healthy);
  EXPECT_TRUE(message.hold_heartbeat_confirmed);
  EXPECT_FALSE(message.feedback_fresh);
  EXPECT_EQ(message.evidence_revision, 9U);
}
