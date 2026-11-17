#include <chrono>
#include <cstdint>
#include <limits>

#include <gtest/gtest.h>

#include "tjy_forklift_safety/safety_readiness.hpp"
#include "tjy_forklift_sensors/sensor_config.hpp"

namespace safety = tjy_forklift_safety;
namespace interfaces = tjy_forklift_interfaces::msg;
using namespace std::chrono_literals;

namespace
{

builtin_interfaces::msg::Time stamp(std::int32_t sec, std::uint32_t nanosec = 0U)
{
  builtin_interfaces::msg::Time output;
  output.sec = sec;
  output.nanosec = nanosec;
  return output;
}

interfaces::OleiSensorHealth ready_health(
  const tjy_forklift_sensors::OleiSensorConfig & sensor,
  std::uint64_t revision)
{
  interfaces::OleiSensorHealth output;
  output.header.frame_id = sensor.frame_id;
  output.source_stamp = stamp(9, 900000000U);
  output.sensor_name = sensor.name;
  output.frame_id = sensor.frame_id;
  output.expected_source_ip = sensor.network.device_ip;
  output.bound_destination_ip = sensor.network.destination_ip;
  output.bound_destination_port = sensor.network.destination_ports.front();
  output.state = output.STATE_READY;
  output.reason = output.REASON_NONE;
  output.socket_open = true;
  output.source_identity_valid = true;
  output.scan_valid = true;
  output.scans_published = revision;
  output.scan_revision = revision;
  output.health_revision = revision;
  output.detail = "complete source-identified scan ready";
  return output;
}

safety::SafetyReadinessEvidence complete_evidence(
  safety::NearFieldGuard::TimePoint published_at)
{
  safety::SafetyReadinessEvidence output;
  output.transformed_scan_fresh = {true, true, true};
  output.receive_health_ready = {true, true, true};
  output.swept_envelope_valid = true;
  output.safety_context_fresh = true;
  output.safety_context_fault_free = true;
  output.stationary_feedback_fresh = true;
  output.stationary_feedback_fault_free = true;
  output.gate_runtime_fault_free = true;
  output.safety_gate_revision = 7U;
  output.last_gate_publication = published_at;
  return output;
}

}  // namespace

TEST(SafetyReadiness, FieldGateRequiresAllThreeAuthoritativeYamlRecords)
{
  safety::SafetyFieldGateInputs gates;
  EXPECT_EQ(
    safety::derive_safety_gate_level(gates),
    safety::SafetyReadinessGateLevel::kOfflineAccepted);

  gates = {true, true, true};
  EXPECT_EQ(
    safety::derive_safety_gate_level(gates),
    safety::SafetyReadinessGateLevel::kFieldAccepted);

  gates.olei_near_field_accepted = false;
  EXPECT_EQ(
    safety::derive_safety_gate_level(gates),
    safety::SafetyReadinessGateLevel::kOfflineAccepted);
}

TEST(SafetyReadiness, OleiHealthRequiresThreeFreshReadyIdentityMatchedChannels)
{
  const auto sensors = tjy_forklift_sensors::parse_sensor_configuration_file(
    TJY_SENSOR_CONFIG_PATH);
  safety::OleiHealthInbox inbox(sensors, 300ms);
  const auto now = safety::OleiHealthInbox::TimePoint{} + 10s;
  const auto ros_now = stamp(10);

  for (std::size_t index = 0U; index < safety::kOleiSensorCount; ++index) {
    const auto sensor = static_cast<safety::SensorIndex>(index);
    ASSERT_TRUE(inbox.observe(
        sensor, ready_health(sensors.olei_near_field.sensors[index], index + 1U),
        ros_now, now));
  }
  auto decision = inbox.evaluate(now);
  EXPECT_TRUE(decision.all_ready);
  EXPECT_FALSE(decision.fault_latched);

  decision = inbox.evaluate(now + 300ms);
  EXPECT_FALSE(decision.all_ready);
  EXPECT_FALSE(decision.fault_latched);
}

TEST(SafetyReadiness, OleiStartupWithoutSourceStampHoldsThenAcceptsFirstReadyScan)
{
  const auto sensors = tjy_forklift_sensors::parse_sensor_configuration_file(
    TJY_SENSOR_CONFIG_PATH);
  safety::OleiHealthInbox inbox(sensors, 300ms);
  const auto now = safety::OleiHealthInbox::TimePoint{} + 10s;
  const auto ros_now = stamp(10);

  for (std::size_t index = 0U; index < safety::kOleiSensorCount; ++index) {
    auto startup = ready_health(sensors.olei_near_field.sensors[index], 1U);
    startup.source_stamp = stamp(0);
    startup.state = startup.STATE_SYNCHRONIZING;
    startup.source_identity_valid = false;
    startup.scan_valid = false;
    startup.scans_published = 0U;
    startup.scan_revision = 0U;
    startup.detail = "waiting for a complete v2 scan boundary";
    ASSERT_TRUE(inbox.observe(
        static_cast<safety::SensorIndex>(index), startup, ros_now, now));
  }
  auto decision = inbox.evaluate(now);
  EXPECT_FALSE(decision.all_ready);
  EXPECT_FALSE(decision.fault_latched);

  for (std::size_t index = 0U; index < safety::kOleiSensorCount; ++index) {
    ASSERT_TRUE(inbox.observe(
        static_cast<safety::SensorIndex>(index),
        ready_health(sensors.olei_near_field.sensors[index], 2U),
        ros_now, now + 10ms));
  }
  decision = inbox.evaluate(now + 10ms);
  EXPECT_TRUE(decision.all_ready);
  EXPECT_FALSE(decision.fault_latched);
}

TEST(SafetyReadiness, OleiHealthIdentityOrRevisionContradictionLatchesFault)
{
  const auto sensors = tjy_forklift_sensors::parse_sensor_configuration_file(
    TJY_SENSOR_CONFIG_PATH);
  const auto now = safety::OleiHealthInbox::TimePoint{} + 10s;
  const auto ros_now = stamp(10);

  safety::OleiHealthInbox identity(sensors, 300ms);
  auto wrong = ready_health(sensors.olei_near_field.sensors[0], 1U);
  wrong.sensor_name = "front_right";
  EXPECT_FALSE(identity.observe(
      safety::SensorIndex::kFrontLeft, wrong, ros_now, now));
  EXPECT_TRUE(identity.evaluate(now).fault_latched);

  safety::OleiHealthInbox duplicate(sensors, 300ms);
  auto first = ready_health(sensors.olei_near_field.sensors[0], 2U);
  ASSERT_TRUE(duplicate.observe(
      safety::SensorIndex::kFrontLeft, first, ros_now, now));
  first.scan_valid = false;
  EXPECT_FALSE(duplicate.observe(
      safety::SensorIndex::kFrontLeft, first, ros_now, now + 1ms));
  EXPECT_TRUE(duplicate.evaluate(now + 1ms).fault_latched);

  safety::OleiHealthInbox explicit_fault(sensors, 300ms);
  auto fault = ready_health(sensors.olei_near_field.sensors[0], 3U);
  fault.state = fault.STATE_FAULT;
  fault.reason = fault.REASON_DEVICE_ERROR;
  fault.fault_latched = true;
  EXPECT_FALSE(explicit_fault.observe(
      safety::SensorIndex::kFrontLeft, fault, ros_now, now));
  EXPECT_TRUE(explicit_fault.evaluate(now).fault_latched);
}

TEST(SafetyReadiness, HealthyRequiresCompleteActiveEvidenceButAllowsObstacleHold)
{
  safety::SafetyReadinessPublicationGate gate;
  const auto now = safety::NearFieldGuard::TimePoint{} + 10s;
  auto evidence = complete_evidence(now);

  auto report = gate.compose(
    safety::SafetyReadinessGateLevel::kOfflineAccepted,
    safety::SafetyReadinessRuntimeState::kInactive, evidence, now, 250ms);
  EXPECT_FALSE(report.healthy);
  EXPECT_FALSE(report.hold_heartbeat_confirmed);

  report = gate.compose(
    safety::SafetyReadinessGateLevel::kOfflineAccepted,
    safety::SafetyReadinessRuntimeState::kActive, evidence, now, 250ms);
  EXPECT_TRUE(report.healthy);
  EXPECT_TRUE(report.hold_heartbeat_confirmed);
  EXPECT_FALSE(report.feedback_fresh);

  // The readiness contract does not require motion_permitted. A valid
  // obstacle decision is a healthy fail-closed safety output.
  ++evidence.safety_gate_revision;
  report = gate.compose(
    safety::SafetyReadinessGateLevel::kOfflineAccepted,
    safety::SafetyReadinessRuntimeState::kActive, evidence, now + 1ms, 250ms);
  EXPECT_TRUE(report.healthy);

  evidence.receive_health_ready[2] = false;
  report = gate.compose(
    safety::SafetyReadinessGateLevel::kOfflineAccepted,
    safety::SafetyReadinessRuntimeState::kActive, evidence, now + 2ms, 250ms);
  EXPECT_FALSE(report.healthy);
  EXPECT_TRUE(report.hold_heartbeat_confirmed);
}

TEST(SafetyReadiness, HoldHeartbeatRequiresActualFreshPublication)
{
  safety::SafetyReadinessPublicationGate gate;
  const auto now = safety::NearFieldGuard::TimePoint{} + 10s;
  auto evidence = complete_evidence(now - 249ms);
  auto report = gate.compose(
    safety::SafetyReadinessGateLevel::kOfflineAccepted,
    safety::SafetyReadinessRuntimeState::kActive, evidence, now, 250ms);
  EXPECT_TRUE(report.hold_heartbeat_confirmed);

  report = gate.compose(
    safety::SafetyReadinessGateLevel::kOfflineAccepted,
    safety::SafetyReadinessRuntimeState::kActive, evidence, now + 1ms, 250ms);
  EXPECT_FALSE(report.hold_heartbeat_confirmed);
  EXPECT_FALSE(report.healthy);
}

TEST(SafetyReadiness, SemanticRevisionIsMonotonicAndClockRegressionFailsClosed)
{
  safety::SafetyReadinessPublicationGate gate;
  const auto now = safety::NearFieldGuard::TimePoint{} + 10s;
  const auto evidence = complete_evidence(now);
  const auto first = gate.compose(
    safety::SafetyReadinessGateLevel::kOfflineAccepted,
    safety::SafetyReadinessRuntimeState::kActive, evidence, now, 250ms);
  const auto heartbeat = gate.compose(
    safety::SafetyReadinessGateLevel::kOfflineAccepted,
    safety::SafetyReadinessRuntimeState::kActive, evidence, now + 1ms, 250ms);
  EXPECT_EQ(first.evidence_revision, heartbeat.evidence_revision);

  const auto regressed = gate.compose(
    safety::SafetyReadinessGateLevel::kOfflineAccepted,
    safety::SafetyReadinessRuntimeState::kActive, evidence, now - 1ms, 250ms);
  EXPECT_FALSE(regressed.healthy);
  EXPECT_FALSE(regressed.hold_heartbeat_confirmed);
  EXPECT_LT(heartbeat.evidence_revision, regressed.evidence_revision);
}
