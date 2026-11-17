#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <stdexcept>

#include "tjy_forklift_hardware/health_supervisor.hpp"

namespace hw = tjy_forklift_hardware;
using namespace std::chrono_literals;

namespace
{

const hw::HealthTime kStart{};

hw::HealthConfig config()
{
  return {0x0FU, {100ms, 100ms, 200ms, 100ms}};
}

hw::LinkSnapshot link(hw::CanBusRole bus, hw::CanLinkState state = hw::CanLinkState::kErrorActive)
{
  return {bus, state, {0U, 0U, 0U}};
}

void observe_all_feedback(hw::HardwareHealthSupervisor & supervisor, hw::HealthTime now)
{
  ASSERT_TRUE(supervisor.observe_feedback(hw::FeedbackChannel::kTraction, now));
  ASSERT_TRUE(supervisor.observe_feedback(hw::FeedbackChannel::kSteering, now));
  ASSERT_TRUE(supervisor.observe_feedback(hw::FeedbackChannel::kForkHeight, now));
  ASSERT_TRUE(supervisor.observe_feedback(hw::FeedbackChannel::kControllerFault, now));
}

void make_ready(hw::HardwareHealthSupervisor & supervisor)
{
  ASSERT_TRUE(supervisor.observe_link(link(hw::CanBusRole::kDriveLift), kStart));
  ASSERT_TRUE(supervisor.observe_link(link(hw::CanBusRole::kSteering), kStart));
  observe_all_feedback(supervisor, kStart);
  ASSERT_TRUE(supervisor.arm_feedback_monitoring(kStart));
}

TEST(HealthSupervisor, RejectsInvalidRequiredFeedbackConfiguration)
{
  auto invalid = config();
  invalid.required_feedback_mask = 0x10U;
  EXPECT_THROW(
    {
      hw::HardwareHealthSupervisor supervisor(invalid);
      static_cast<void>(supervisor);
    },
    std::invalid_argument);
  invalid = config();
  invalid.feedback_timeouts[0] = 0ns;
  EXPECT_THROW(
    {
      hw::HardwareHealthSupervisor supervisor(invalid);
      static_cast<void>(supervisor);
    },
    std::invalid_argument);
}

TEST(HealthSupervisor, StartupHoldsUntilLinksAndFreshFeedbackAreArmed)
{
  hw::HardwareHealthSupervisor supervisor(config());
  auto decision = supervisor.evaluate(kStart);
  EXPECT_TRUE(decision.safe_hold);
  EXPECT_NE(decision.transient_reasons & hw::kLinkNotReady, 0U);
  EXPECT_NE(decision.transient_reasons & hw::kFeedbackNotArmed, 0U);
  EXPECT_FALSE(supervisor.arm_feedback_monitoring(kStart));

  supervisor.observe_link(link(hw::CanBusRole::kDriveLift), kStart);
  supervisor.observe_link(link(hw::CanBusRole::kSteering), kStart);
  observe_all_feedback(supervisor, kStart);
  EXPECT_TRUE(supervisor.arm_feedback_monitoring(kStart));
  EXPECT_FALSE(supervisor.evaluate(kStart + 1ms).safe_hold);
  EXPECT_FALSE(decision.process_should_exit);
}

TEST(HealthSupervisor, NonzeroFirstCountersEstablishIndependentBaselines)
{
  hw::HardwareHealthSupervisor supervisor(config());
  auto drive = link(hw::CanBusRole::kDriveLift);
  drive.counters = {30U, 4U, 2U};
  auto steering = link(hw::CanBusRole::kSteering);
  steering.counters = {70U, 8U, 6U};
  ASSERT_TRUE(supervisor.observe_link(drive, kStart));
  ASSERT_TRUE(supervisor.observe_link(steering, kStart));

  const auto decision = supervisor.evaluate(kStart);
  EXPECT_EQ(decision.persistent_reasons, 0U);
  EXPECT_EQ(decision.bus_counters[0].baseline.bus_error, 30U);
  EXPECT_EQ(decision.bus_counters[1].baseline.bus_error, 70U);
  EXPECT_EQ(decision.bus_counters[0].delta.bus_error, 0U);
  EXPECT_EQ(decision.bus_counters[1].delta.bus_error, 0U);
}

TEST(HealthSupervisor, BusCountersAndTerminalDeltasRemainPerBus)
{
  hw::HardwareHealthSupervisor supervisor(config());
  make_ready(supervisor);
  auto drive = link(hw::CanBusRole::kDriveLift);
  drive.counters = {7U, 1U, 0U};
  ASSERT_TRUE(supervisor.observe_link(drive, kStart + 1ms));
  auto steering = link(hw::CanBusRole::kSteering);
  steering.counters = {3U, 0U, 1U};
  ASSERT_TRUE(supervisor.observe_link(steering, kStart + 2ms));

  const auto decision = supervisor.evaluate(kStart + 3ms);
  EXPECT_EQ(decision.bus_counters[0].delta.bus_error, 7U);
  EXPECT_EQ(decision.bus_counters[0].delta.bus_off, 1U);
  EXPECT_EQ(decision.bus_counters[0].delta.restarts, 0U);
  EXPECT_EQ(decision.bus_counters[1].delta.bus_error, 3U);
  EXPECT_EQ(decision.bus_counters[1].delta.bus_off, 0U);
  EXPECT_EQ(decision.bus_counters[1].delta.restarts, 1U);
  EXPECT_NE(decision.persistent_reasons & hw::kDriveBusOff, 0U);
  EXPECT_EQ(decision.persistent_reasons & hw::kSteeringBusOff, 0U);
  EXPECT_NE(decision.persistent_reasons & hw::kSteeringRestart, 0U);
  EXPECT_EQ(decision.persistent_reasons & hw::kDriveRestart, 0U);
}

TEST(HealthSupervisor, CurrentBusOffLatchesOnFirstSnapshot)
{
  hw::HardwareHealthSupervisor supervisor(config());
  auto snapshot = link(hw::CanBusRole::kSteering, hw::CanLinkState::kBusOff);
  snapshot.counters.bus_off = 9U;
  EXPECT_TRUE(supervisor.observe_link(snapshot, kStart));
  EXPECT_NE(supervisor.persistent_reasons() & hw::kSteeringBusOff, 0U);
  EXPECT_EQ(supervisor.persistent_reasons() & hw::kDriveBusOff, 0U);
}

TEST(HealthSupervisor, WarningPassiveAndOrdinaryBusErrorsAreDiagnosticOnly)
{
  for (const auto state : {hw::CanLinkState::kErrorWarning, hw::CanLinkState::kErrorPassive}) {
    hw::HardwareHealthSupervisor supervisor(config());
    make_ready(supervisor);
    auto drive = link(hw::CanBusRole::kDriveLift, state);
    drive.counters.bus_error = 7U;
    EXPECT_TRUE(supervisor.observe_link(drive, kStart + 1ms));
    const auto decision = supervisor.evaluate(kStart + 2ms);
    EXPECT_FALSE(decision.safe_hold);
    EXPECT_EQ(decision.persistent_reasons, 0U);
    EXPECT_EQ(decision.bus_counters[0].delta.bus_error, 7U);
    EXPECT_EQ(decision.bus_counters[1].delta.bus_error, 0U);
  }
}

TEST(HealthSupervisor, TransientLinkPulseAdvancesRevisionEvenBetweenEvaluations)
{
  hw::HardwareHealthSupervisor supervisor(config());
  make_ready(supervisor);
  const auto before = supervisor.evaluate(kStart + 1ms).gate_revision;
  EXPECT_TRUE(supervisor.observe_link(
    link(hw::CanBusRole::kSteering, hw::CanLinkState::kStopped), kStart + 2ms));
  EXPECT_TRUE(supervisor.observe_link(
    link(hw::CanBusRole::kSteering, hw::CanLinkState::kErrorActive), kStart + 3ms));
  const auto after = supervisor.evaluate(kStart + 4ms);
  EXPECT_FALSE(after.safe_hold);
  EXPECT_EQ(after.gate_revision, before + 2U);
}

TEST(HealthSupervisor, SendFailureOnEitherBusPersistsAcrossSuccess)
{
  for (const auto bus : {hw::CanBusRole::kDriveLift, hw::CanBusRole::kSteering}) {
    hw::HardwareHealthSupervisor supervisor(config());
    make_ready(supervisor);
    EXPECT_TRUE(supervisor.record_send_result(bus, false, kStart + 1ms));
    EXPECT_TRUE(supervisor.record_send_result(bus, true, kStart + 2ms));
    EXPECT_TRUE(supervisor.record_send_result(
      bus == hw::CanBusRole::kDriveLift ? hw::CanBusRole::kSteering :
      hw::CanBusRole::kDriveLift, true, kStart + 3ms));
    const auto decision = supervisor.evaluate(kStart + 4ms);
    EXPECT_TRUE(decision.safe_hold);
    EXPECT_NE(
      decision.persistent_reasons &
      (bus == hw::CanBusRole::kDriveLift ? hw::kDriveSendFailure : hw::kSteeringSendFailure),
      0U);
    EXPECT_FALSE(decision.process_should_exit);
  }
}

TEST(HealthSupervisor, FeedbackTimeoutIsTransientAndFreshFeedbackClearsIt)
{
  hw::HardwareHealthSupervisor supervisor(config());
  make_ready(supervisor);
  EXPECT_FALSE(supervisor.evaluate(kStart + 99ms).safe_hold);
  const auto before = supervisor.gate_revision();
  auto stale = supervisor.evaluate(kStart + 100ms);
  EXPECT_TRUE(stale.safe_hold);
  EXPECT_NE(stale.transient_reasons & hw::kFeedbackStale, 0U);
  EXPECT_EQ(stale.persistent_reasons & hw::kFeedbackStale, 0U);
  EXPECT_EQ(stale.transient_stale_feedback_mask, 0x0BU);

  observe_all_feedback(supervisor, kStart + 101ms);
  const auto fresh = supervisor.evaluate(kStart + 102ms);
  EXPECT_FALSE(fresh.safe_hold);
  EXPECT_EQ(fresh.transient_stale_feedback_mask, 0U);
  EXPECT_GT(fresh.gate_revision, before);
}

TEST(HealthSupervisor, LateFeedbackCannotHideStalePulseBetweenEvaluations)
{
  auto single_channel = config();
  single_channel.required_feedback_mask = 0x01U;
  hw::HardwareHealthSupervisor supervisor(single_channel);
  make_ready(supervisor);
  const auto before = supervisor.evaluate(kStart + 1ms).gate_revision;

  ASSERT_TRUE(supervisor.observe_feedback(hw::FeedbackChannel::kTraction, kStart + 101ms));
  const auto after = supervisor.evaluate(kStart + 101ms);
  EXPECT_FALSE(after.safe_hold);
  EXPECT_EQ(after.gate_revision, before + 2U);
  EXPECT_EQ(after.transient_stale_feedback_mask & 0x01U, 0U);
}

TEST(HealthSupervisor, ExplicitRecoveryFailureLatchesOnlyReportedStaleChannels)
{
  hw::HardwareHealthSupervisor supervisor(config());
  make_ready(supervisor);
  ASSERT_TRUE(supervisor.evaluate(kStart + 100ms).safe_hold);
  const auto before = supervisor.gate_revision();
  ASSERT_TRUE(supervisor.report_feedback_recovery_failed(0x03U, kStart + 100ms));
  auto failed = supervisor.evaluate(kStart + 100ms);
  EXPECT_NE(failed.persistent_reasons & hw::kFeedbackStale, 0U);
  EXPECT_EQ(failed.persistent_stale_feedback_mask, 0x03U);
  EXPECT_GT(failed.gate_revision, before);

  observe_all_feedback(supervisor, kStart + 101ms);
  const auto fresh = supervisor.evaluate(kStart + 102ms);
  EXPECT_TRUE(fresh.safe_hold);
  EXPECT_EQ(fresh.transient_stale_feedback_mask, 0U);
  EXPECT_EQ(fresh.persistent_stale_feedback_mask, 0x03U);
}

TEST(HealthSupervisor, InvalidRecoveryReportFailsClosed)
{
  hw::HardwareHealthSupervisor supervisor(config());
  make_ready(supervisor);
  EXPECT_FALSE(supervisor.report_feedback_recovery_failed(0x01U, kStart + 1ms));
  EXPECT_NE(supervisor.persistent_reasons() & hw::kHealthInternalFault, 0U);
}

TEST(HealthSupervisor, CounterAndTimeRegressionLatchInternalFault)
{
  hw::HardwareHealthSupervisor supervisor(config());
  auto drive = link(hw::CanBusRole::kDriveLift);
  drive.counters.bus_error = 4U;
  ASSERT_TRUE(supervisor.observe_link(drive, kStart + 2ms));
  drive.counters.bus_error = 3U;
  EXPECT_FALSE(supervisor.observe_link(drive, kStart + 3ms));
  EXPECT_NE(supervisor.persistent_reasons() & hw::kHealthInternalFault, 0U);

  hw::HardwareHealthSupervisor time_supervisor(config());
  EXPECT_TRUE(time_supervisor.record_send_result(hw::CanBusRole::kDriveLift, true, kStart + 2ms));
  const auto decision = time_supervisor.evaluate(kStart + 1ms);
  EXPECT_FALSE(decision.process_should_exit);
  EXPECT_NE(time_supervisor.persistent_reasons() & hw::kHealthInternalFault, 0U);
}

TEST(HealthSupervisor, InvalidEnumInputsFailClosedWithoutBusAliasing)
{
  hw::HardwareHealthSupervisor supervisor(config());
  const auto invalid_bus = static_cast<hw::CanBusRole>(99);
  const auto invalid_state = static_cast<hw::CanLinkState>(99);
  const auto invalid_feedback = static_cast<hw::FeedbackChannel>(99);
  EXPECT_FALSE(supervisor.observe_link(link(invalid_bus), kStart));
  EXPECT_FALSE(supervisor.record_send_result(invalid_bus, true, kStart));
  EXPECT_FALSE(supervisor.observe_link(
    link(hw::CanBusRole::kDriveLift, invalid_state), kStart));
  EXPECT_FALSE(supervisor.observe_feedback(invalid_feedback, kStart));
  const auto decision = supervisor.evaluate(kStart);
  EXPECT_NE(decision.persistent_reasons & hw::kHealthInternalFault, 0U);
  EXPECT_FALSE(decision.bus_counters[0].baseline_established);
  EXPECT_FALSE(decision.bus_counters[1].baseline_established);
  EXPECT_FALSE(decision.process_should_exit);
}

}  // namespace
