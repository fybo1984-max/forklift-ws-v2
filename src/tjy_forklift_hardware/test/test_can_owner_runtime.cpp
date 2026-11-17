#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <utility>
#include <vector>

#include "tjy_forklift_hardware/can_owner_runtime.hpp"

namespace hw = tjy_forklift_hardware;
using namespace std::chrono_literals;

namespace
{

class FakeClock final : public hw::MonotonicClockSource
{
public:
  hw::MonotonicTime now() noexcept override
  {
    return now_;
  }

  void set(hw::MonotonicTime now) noexcept
  {
    now_ = now;
  }

private:
  hw::MonotonicTime now_{};
};

class FakeTransport final : public hw::OwnedCanTransport
{
public:
  bool owns_pair() const noexcept override
  {
    return true;
  }

  hw::TransportSendResult send(
    hw::CanBusRole bus, const hw::CanFrame & frame) noexcept override
  {
    writes.emplace_back(bus, frame);
    return {true, 0};
  }

  hw::TransportReceiveResult receive(hw::CanBusRole bus) noexcept override
  {
    auto & queue = bus == hw::CanBusRole::kSteering ? steering : drive_lift;
    if (!queue.empty()) {
      const auto result = queue.front();
      queue.pop_front();
      return result;
    }
    hw::TransportReceiveResult result;
    result.kind = hw::TransportReceiveKind::kWouldBlock;
    result.bus = bus;
    return result;
  }

  std::deque<hw::TransportReceiveResult> steering;
  std::deque<hw::TransportReceiveResult> drive_lift;
  std::vector<std::pair<hw::CanBusRole, hw::CanFrame>> writes;
};

class FakeLinkMonitor final : public hw::OwnedCanLinkMonitor
{
public:
  bool valid() const noexcept override
  {
    return valid_;
  }

  hw::CanLinkMonitorReceiveResult receive() noexcept override
  {
    ++receive_calls;
    if (results.empty()) {
      hw::CanLinkMonitorReceiveResult result;
      result.kind = hw::CanLinkMonitorReceiveKind::kWouldBlock;
      return result;
    }
    const auto result = results.front();
    results.pop_front();
    return result;
  }

  bool valid_{true};
  std::size_t receive_calls{};
  std::deque<hw::CanLinkMonitorReceiveResult> results;
};

class FakeAuthorityEpochs final : public hw::AuthorityEpochPersistence
{
public:
  explicit FakeAuthorityEpochs(std::uint64_t high_watermark = 1U)
  : high_watermark_(high_watermark) {}

  bool ready() const noexcept override {return !fault_ && high_watermark_ != 0U;}
  std::uint64_t high_watermark() const noexcept override {return high_watermark_;}
  bool advance_to(std::uint64_t epoch) noexcept override
  {
    ++advance_calls;
    if (fail_next_advance || fault_ || epoch <= high_watermark_) {
      fault_ = fail_next_advance || fault_;
      fail_next_advance = false;
      return false;
    }
    high_watermark_ = epoch;
    return true;
  }
  bool fault_latched() const noexcept override {return fault_;}

  std::size_t advance_calls{};
  bool fail_next_advance{false};

private:
  std::uint64_t high_watermark_{};
  bool fault_{false};
};

hw::CanOwnerSendSessionConfig session_config()
{
  const hw::ProtocolCalibration protocol{
    0.0001297674209770115, 55442, 41455.77777, 19982, 0.096,
    0.00005578647998249836};
  return {
    protocol,
    {0.875911, 0.7853981633974483, 1.5707963267948966, 0.30,
      200U, 2000U, -3675578, 3786462, protocol},
    {{250ms}, {0x0FU, {500ms, 750ms, 250ms, 500ms}},
      {3ms, 60ms, 60ms, 0}, -4000000, 4000000},
    {3ms, 60ms, -3675578, 3786462},
    {3ms, 60ms, 200U, 2000U, 32U, 32U},
    {0.090, 1.625888427040035, 0.095721, 0.200, 0.003, 0.005,
      0.005, 0.010, 0.002, 32U, 32U, 250ms, 250ms, 500ms, 30s},
    {}, {}, {}, hw::CanOwnerOperatingMode::kProduction, false, 1.0};
}

hw::TransportReceiveResult data(
  hw::CanBusRole bus, const hw::CanFrame & frame)
{
  hw::TransportReceiveResult result;
  result.kind = hw::TransportReceiveKind::kData;
  result.bus = bus;
  result.frame = frame;
  return result;
}

hw::CanLinkMonitorReceiveResult healthy_links()
{
  hw::CanLinkMonitorReceiveResult result;
  result.kind = hw::CanLinkMonitorReceiveKind::kSnapshots;
  result.snapshots[0] = {
    hw::CanBusRole::kSteering, hw::CanLinkState::kErrorActive, {}};
  result.snapshots[1] = {
    hw::CanBusRole::kDriveLift, hw::CanLinkState::kErrorActive, {}};
  result.count = 2U;
  return result;
}

hw::CanLinkMonitorReceiveResult monitor_failure(
  hw::CanLinkMonitorReceiveKind kind)
{
  hw::CanLinkMonitorReceiveResult result;
  result.kind = kind;
  result.system_error = 5;
  return result;
}

class RuntimeHarness final
{
public:
  RuntimeHarness()
  {
    auto clock = std::make_unique<FakeClock>();
    clock_ = clock.get();
    auto transport = std::make_unique<FakeTransport>();
    transport_ = transport.get();
    auto session = std::make_unique<hw::CanOwnerSendSession>(
      session_config(), std::move(transport), std::move(clock));
    auto event_loop = std::make_unique<hw::CanOwnerEventLoop>(
      hw::CanOwnerEventLoopConfig{
        3ms, 0x0FU, 5s}, std::move(session));
    event_loop->update_external_gates({true, true, true, true, 0U, 1U});
    event_loop->update_fork_admission({true, true, true, true, true, true});
    auto monitor = std::make_unique<FakeLinkMonitor>();
    monitor_ = monitor.get();
    auto authority_epochs = std::make_unique<FakeAuthorityEpochs>();
    authority_epochs_ = authority_epochs.get();
    runtime_ = std::make_unique<hw::CanOwnerRuntime>(
      std::move(monitor), std::move(event_loop), std::move(authority_epochs));
  }

  void queue_required_feedback()
  {
    transport_->steering.push_back(
      data(
        hw::CanBusRole::kSteering,
        hw::make_frame(hw::kSteeringFeedbackId, {0, 0, 0x92, 0xD8, 0, 0, 0})));
    transport_->steering.push_back(
      data(
        hw::CanBusRole::kSteering,
        hw::make_frame(hw::kForkHeightPdoId, {0x0E, 0x4E, 0, 0, 0, 0})));
    transport_->drive_lift.push_back(
      data(
        hw::CanBusRole::kDriveLift,
        hw::make_frame(hw::kTractionFeedbackId, {0, 0, 0, 0, 0, 0, 0, 0})));
    transport_->drive_lift.push_back(
      data(
        hw::CanBusRole::kDriveLift,
        hw::make_frame(hw::kFaultFeedbackId, {0, 0, 0, 0, 0, 0, 0, 0})));
  }

  FakeClock * clock_{};
  FakeTransport * transport_{};
  FakeLinkMonitor * monitor_{};
  FakeAuthorityEpochs * authority_epochs_{};
  std::unique_ptr<hw::CanOwnerRuntime> runtime_;
};

}  // namespace

TEST(CanOwnerRuntime, AppliesBothLinkSnapshotsBeforeTheOwnerCycle)
{
  RuntimeHarness harness;
  harness.queue_required_feedback();
  harness.monitor_->results.push_back(healthy_links());

  auto cycle = harness.runtime_->run_due_cycle();
  EXPECT_EQ(cycle.link_monitor.kind, hw::CanLinkMonitorReceiveKind::kSnapshots);
  EXPECT_TRUE(cycle.owner.cycle_executed);
  EXPECT_FALSE(cycle.owner.feedback_monitoring_armed);
  EXPECT_FALSE(cycle.monitor_fault_latched);
  EXPECT_FALSE(cycle.process_should_exit);

  harness.clock_->set(hw::MonotonicTime{} + 3ms);
  cycle = harness.runtime_->run_due_cycle();
  EXPECT_TRUE(cycle.owner.feedback_monitoring_armed);
  ASSERT_TRUE(cycle.owner.session.has_value());
  EXPECT_EQ(
    cycle.owner.session->owner.health.transient_reasons & hw::kLinkNotReady,
    0U);
}

class CanOwnerRuntimeMonitorFailureTest :
  public testing::TestWithParam<hw::CanLinkMonitorReceiveKind>
{
};

TEST_P(CanOwnerRuntimeMonitorFailureTest, LatchesParkWithoutProcessExit)
{
  RuntimeHarness harness;
  harness.monitor_->results.push_back(monitor_failure(GetParam()));

  const auto cycle = harness.runtime_->run_due_cycle();
  EXPECT_TRUE(cycle.monitor_fault_latched);
  EXPECT_FALSE(cycle.process_should_exit);
  ASSERT_TRUE(cycle.owner.session.has_value());
  EXPECT_TRUE(cycle.owner.session->session_fault_latched);
  EXPECT_EQ(
    cycle.owner.session->owner.arbitration.kind,
    hw::DecisionKind::kPark);
  EXPECT_FALSE(cycle.owner.session->process_should_exit);

  // A later healthy notification is useful for diagnostics but cannot erase
  // the uncertain monitor interval or release vehicle output automatically.
  harness.monitor_->results.push_back(healthy_links());
  harness.clock_->set(hw::MonotonicTime{} + 3ms);
  const auto recovery_cycle = harness.runtime_->run_due_cycle();
  EXPECT_TRUE(recovery_cycle.monitor_fault_latched);
  ASSERT_TRUE(recovery_cycle.owner.session.has_value());
  EXPECT_TRUE(recovery_cycle.owner.session->session_fault_latched);
  EXPECT_EQ(
    recovery_cycle.owner.session->owner.arbitration.kind,
    hw::DecisionKind::kPark);
  EXPECT_FALSE(recovery_cycle.process_should_exit);
}

INSTANTIATE_TEST_SUITE_P(
  KernelProtocolAndIoFailures,
  CanOwnerRuntimeMonitorFailureTest,
  testing::Values(
    hw::CanLinkMonitorReceiveKind::kKernelError,
    hw::CanLinkMonitorReceiveKind::kMalformed,
    hw::CanLinkMonitorReceiveKind::kIoFailure));

TEST(CanOwnerRuntime, InvalidSnapshotBatchFailsClosed)
{
  const std::array<std::size_t, 2> invalid_counts{
    0U, hw::kMaximumLinkSnapshotsPerDatagram + 1U};
  for (const auto invalid_count : invalid_counts)
  {
    RuntimeHarness harness;
    auto snapshots = healthy_links();
    snapshots.count = invalid_count;
    harness.monitor_->results.push_back(snapshots);

    const auto cycle = harness.runtime_->run_due_cycle();
    EXPECT_TRUE(cycle.monitor_fault_latched);
    EXPECT_FALSE(cycle.process_should_exit);
    ASSERT_TRUE(cycle.owner.session.has_value());
    EXPECT_TRUE(cycle.owner.session->session_fault_latched);
    EXPECT_EQ(
      cycle.owner.session->owner.arbitration.kind,
      hw::DecisionKind::kPark);
  }
}

TEST(CanOwnerRuntime, ShutdownRequestKeepsProducingParkingWithoutExit)
{
  RuntimeHarness harness;
  harness.queue_required_feedback();
  harness.monitor_->results.push_back(healthy_links());
  static_cast<void>(harness.runtime_->run_due_cycle());

  harness.clock_->set(hw::MonotonicTime{} + 3ms);
  static_cast<void>(harness.runtime_->run_due_cycle());
  EXPECT_TRUE(harness.runtime_->request_shutdown_hold());
  EXPECT_FALSE(harness.runtime_->request_shutdown_hold());

  bool saw_parking_write = false;
  for (const auto time : {6ms, 9ms, 12ms, 60ms, 63ms, 66ms, 120ms}) {
    harness.clock_->set(hw::MonotonicTime{} + time);
    const auto cycle = harness.runtime_->run_due_cycle();
    ASSERT_TRUE(cycle.owner.session.has_value());
    EXPECT_TRUE(cycle.owner.shutdown_hold);
    EXPECT_FALSE(cycle.process_should_exit);
    EXPECT_EQ(
      cycle.owner.session->owner.arbitration.kind,
      hw::DecisionKind::kPark);
    saw_parking_write = saw_parking_write ||
      cycle.owner.session->write.has_value();
  }
  EXPECT_TRUE(saw_parking_write);
}

TEST(CanOwnerRuntime, EmptyMonitorPollIsNormalAndBoundedToOnePerCall)
{
  RuntimeHarness harness;
  auto cycle = harness.runtime_->run_due_cycle();
  EXPECT_EQ(cycle.link_monitor.kind, hw::CanLinkMonitorReceiveKind::kWouldBlock);
  EXPECT_EQ(harness.monitor_->receive_calls, 1U);
  EXPECT_FALSE(cycle.monitor_fault_latched);

  harness.clock_->set(hw::MonotonicTime{} + 1ms);
  cycle = harness.runtime_->run_due_cycle();
  EXPECT_FALSE(cycle.owner.cycle_executed);
  EXPECT_EQ(harness.monitor_->receive_calls, 2U);
  EXPECT_FALSE(cycle.process_should_exit);
}

TEST(CanOwnerRuntime, RestoresNoneWithoutWritingAndPersistsBeforeAuthority)
{
  RuntimeHarness harness;
  EXPECT_TRUE(harness.transport_->writes.empty());
  const auto restored = harness.runtime_->authority_state();
  EXPECT_EQ(restored.authority, hw::ControlAuthority::kNone);
  EXPECT_EQ(restored.epoch, 1U);
  EXPECT_FALSE(restored.persistence_fault_latched);

  EXPECT_TRUE(harness.runtime_->set_authority(hw::ControlAuthority::kDocking, 2U));
  EXPECT_EQ(harness.authority_epochs_->high_watermark(), 2U);
  EXPECT_EQ(harness.authority_epochs_->advance_calls, 1U);
  const auto granted = harness.runtime_->authority_state();
  EXPECT_EQ(granted.authority, hw::ControlAuthority::kDocking);
  EXPECT_EQ(granted.epoch, 2U);
  EXPECT_TRUE(harness.transport_->writes.empty());
}

TEST(CanOwnerRuntime, PersistenceFailureLatchesParkingAndRejectsLaterAuthority)
{
  RuntimeHarness harness;
  harness.authority_epochs_->fail_next_advance = true;
  EXPECT_FALSE(harness.runtime_->set_authority(
      hw::ControlAuthority::kForkHeight, 2U));
  auto state = harness.runtime_->authority_state();
  EXPECT_EQ(state.authority, hw::ControlAuthority::kNone);
  EXPECT_EQ(state.epoch, 1U);
  EXPECT_TRUE(state.persistence_fault_latched);
  EXPECT_FALSE(harness.runtime_->set_authority(
      hw::ControlAuthority::kDocking, 3U));

  const auto cycle = harness.runtime_->run_due_cycle();
  EXPECT_TRUE(cycle.authority_epoch_fault_latched);
  EXPECT_TRUE(cycle.owner.shutdown_hold);
  ASSERT_TRUE(cycle.owner.session.has_value());
  EXPECT_EQ(cycle.owner.session->owner.arbitration.kind, hw::DecisionKind::kPark);
  EXPECT_FALSE(cycle.process_should_exit);
}

TEST(CanOwnerRuntime, ReplayedRecoveredEpochFailsClosed)
{
  RuntimeHarness harness;
  EXPECT_FALSE(harness.runtime_->set_authority(
      hw::ControlAuthority::kNavigation, 1U));
  const auto state = harness.runtime_->authority_state();
  EXPECT_EQ(state.authority, hw::ControlAuthority::kNone);
  EXPECT_EQ(state.epoch, 1U);
  EXPECT_TRUE(state.persistence_fault_latched);
  EXPECT_EQ(harness.authority_epochs_->advance_calls, 0U);
}

TEST(CanOwnerRuntime, RejectsInvalidInjectedDependencies)
{
  auto monitor = std::make_unique<FakeLinkMonitor>();
  monitor->valid_ = false;
  EXPECT_THROW(
    static_cast<void>(hw::CanOwnerRuntime(
      std::move(monitor), nullptr, std::make_unique<FakeAuthorityEpochs>())),
    std::invalid_argument);

  auto valid_monitor = std::make_unique<FakeLinkMonitor>();
  EXPECT_THROW(
    static_cast<void>(
      hw::CanOwnerRuntime(
        std::move(valid_monitor), nullptr,
        std::make_unique<FakeAuthorityEpochs>())),
    std::invalid_argument);
}
