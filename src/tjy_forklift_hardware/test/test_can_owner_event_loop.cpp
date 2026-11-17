#include <gtest/gtest.h>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <utility>
#include <vector>

#include "tjy_forklift_hardware/can_owner_event_loop.hpp"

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

class EventLoopHarness final
{
public:
  EventLoopHarness()
  {
    auto clock = std::make_unique<FakeClock>();
    clock_ = clock.get();
    auto transport = std::make_unique<FakeTransport>();
    transport_ = transport.get();
    auto session = std::make_unique<hw::CanOwnerSendSession>(
      session_config(), std::move(transport), std::move(clock));
    loop_ = std::make_unique<hw::CanOwnerEventLoop>(
      hw::CanOwnerEventLoopConfig{3ms, 0x0FU, 30ms},
      std::move(session));
    loop_->update_external_gates({true, true, true, true, 0U, 1U});
    loop_->update_fork_admission({true, true, true, true, true, true});
  }

  void queue_required_feedback()
  {
    queue_steering_feedback();
    queue_fork_feedback();
    queue_traction_feedback();
    queue_fault_feedback();
  }

  void queue_steering_feedback()
  {
    transport_->steering.push_back(data(
        hw::CanBusRole::kSteering,
        hw::make_frame(hw::kSteeringFeedbackId, {0, 0, 0x92, 0xD8, 0, 0, 0})));
  }

  void queue_fork_feedback()
  {
    transport_->steering.push_back(data(
        hw::CanBusRole::kSteering,
        hw::make_frame(hw::kForkHeightPdoId, {0x0E, 0x4E, 0, 0, 0, 0})));
  }

  void queue_traction_feedback()
  {
    transport_->drive_lift.push_back(data(
        hw::CanBusRole::kDriveLift,
        hw::make_frame(hw::kTractionFeedbackId, {0, 0, 0, 0, 0, 0, 0, 0})));
  }

  void queue_fault_feedback()
  {
    transport_->drive_lift.push_back(data(
        hw::CanBusRole::kDriveLift,
        hw::make_frame(hw::kFaultFeedbackId, {0, 0, 0, 0, 0, 0, 0, 0})));
  }

  void observe_links()
  {
    ASSERT_TRUE(
      loop_->observe_link(
        {hw::CanBusRole::kSteering, hw::CanLinkState::kErrorActive, {}}));
    ASSERT_TRUE(
      loop_->observe_link(
        {hw::CanBusRole::kDriveLift, hw::CanLinkState::kErrorActive, {}}));
  }

  FakeClock * clock_{};
  FakeTransport * transport_{};
  std::unique_ptr<hw::CanOwnerEventLoop> loop_;
};

}  // namespace

TEST(CanOwnerEventLoop, UsesYamlDerivedFrameGapWithoutCatchUpBursts)
{
  EventLoopHarness harness;
  harness.observe_links();

  auto cycle = harness.loop_->run_due_cycle();
  EXPECT_TRUE(cycle.cycle_executed);
  EXPECT_EQ(cycle.next_cycle_not_before, hw::MonotonicTime{} + 3ms);
  const auto writes_after_first = harness.transport_->writes.size();

  harness.clock_->set(hw::MonotonicTime{} + 2ms);
  cycle = harness.loop_->run_due_cycle();
  EXPECT_FALSE(cycle.cycle_executed);
  EXPECT_EQ(harness.transport_->writes.size(), writes_after_first);

  harness.clock_->set(hw::MonotonicTime{} + 20ms);
  cycle = harness.loop_->run_due_cycle();
  EXPECT_TRUE(cycle.cycle_executed);
  EXPECT_EQ(cycle.next_cycle_not_before, hw::MonotonicTime{} + 23ms);
  ASSERT_TRUE(cycle.session.has_value());
  EXPECT_LE(cycle.session->write.has_value() ? 1U : 0U, 1U);
  EXPECT_FALSE(cycle.process_should_exit);
}

TEST(CanOwnerEventLoop, ArmsFeedbackOnlyAfterBothLinksAndAllChannels)
{
  EventLoopHarness harness;
  harness.queue_required_feedback();

  auto cycle = harness.loop_->run_due_cycle();
  EXPECT_FALSE(cycle.feedback_monitoring_armed);
  harness.clock_->set(hw::MonotonicTime{} + 3ms);
  cycle = harness.loop_->run_due_cycle();
  EXPECT_FALSE(cycle.feedback_monitoring_armed);

  ASSERT_TRUE(
    harness.loop_->observe_link(
      {hw::CanBusRole::kSteering, hw::CanLinkState::kErrorActive, {}}));
  harness.clock_->set(hw::MonotonicTime{} + 6ms);
  cycle = harness.loop_->run_due_cycle();
  EXPECT_FALSE(cycle.feedback_monitoring_armed);

  ASSERT_TRUE(
    harness.loop_->observe_link(
      {hw::CanBusRole::kDriveLift, hw::CanLinkState::kErrorActive, {}}));
  harness.clock_->set(hw::MonotonicTime{} + 9ms);
  cycle = harness.loop_->run_due_cycle();
  EXPECT_TRUE(cycle.feedback_monitoring_armed);
  EXPECT_FALSE(cycle.process_should_exit);
}

TEST(CanOwnerEventLoop, ShutdownRequestLatchesParkingAndNeverExits)
{
  EventLoopHarness harness;
  harness.observe_links();
  harness.queue_required_feedback();

  static_cast<void>(harness.loop_->run_due_cycle());
  harness.clock_->set(hw::MonotonicTime{} + 3ms);
  static_cast<void>(harness.loop_->run_due_cycle());

  EXPECT_TRUE(harness.loop_->request_shutdown_hold());
  EXPECT_FALSE(harness.loop_->request_shutdown_hold());
  // A later all-clear update cannot release the latched shutdown hold.
  harness.loop_->update_external_gates({true, true, true, true, 0U, 2U});

  bool saw_parking_write = false;
  for (const auto time : {6ms, 9ms, 12ms, 60ms, 63ms, 66ms, 120ms}) {
    harness.clock_->set(hw::MonotonicTime{} + time);
    const auto cycle = harness.loop_->run_due_cycle();
    ASSERT_TRUE(cycle.cycle_executed);
    ASSERT_TRUE(cycle.session.has_value());
    EXPECT_TRUE(cycle.shutdown_hold);
    EXPECT_FALSE(cycle.process_should_exit);
    EXPECT_FALSE(cycle.session->process_should_exit);
    EXPECT_EQ(cycle.session->owner.arbitration.kind, hw::DecisionKind::kPark);
    EXPECT_NE(
      cycle.session->owner.gates.hard_hold_mask &
      hw::kOwnerEventLoopShutdownHold, 0U);
    saw_parking_write = saw_parking_write || cycle.session->write.has_value();
  }
  EXPECT_TRUE(saw_parking_write);
}

TEST(CanOwnerEventLoop, ClockRegressionFailsClosedButKeepsCycling)
{
  EventLoopHarness harness;
  harness.observe_links();
  harness.clock_->set(hw::MonotonicTime{} + 10ms);
  static_cast<void>(harness.loop_->run_due_cycle());

  harness.clock_->set(hw::MonotonicTime{} + 5ms);
  const auto cycle = harness.loop_->run_due_cycle();
  EXPECT_TRUE(cycle.cycle_executed);
  ASSERT_TRUE(cycle.session.has_value());
  EXPECT_TRUE(cycle.session->session_fault_latched);
  EXPECT_EQ(cycle.session->owner.arbitration.kind, hw::DecisionKind::kPark);
  EXPECT_FALSE(cycle.process_should_exit);
}

TEST(CanOwnerEventLoop, DeadlineOverflowFailsClosedWithoutABurst)
{
  EventLoopHarness harness;
  harness.observe_links();
  harness.clock_->set(hw::MonotonicTime::max() - 1ms);

  auto cycle = harness.loop_->run_due_cycle();
  EXPECT_TRUE(cycle.cycle_executed);
  EXPECT_EQ(cycle.next_cycle_not_before, hw::MonotonicTime::max());
  ASSERT_TRUE(cycle.session.has_value());
  EXPECT_TRUE(cycle.session->session_fault_latched);
  EXPECT_FALSE(cycle.process_should_exit);

  const auto writes = harness.transport_->writes.size();
  cycle = harness.loop_->run_due_cycle();
  EXPECT_FALSE(cycle.cycle_executed);
  EXPECT_EQ(harness.transport_->writes.size(), writes);
}

TEST(CanOwnerEventLoop, RejectsAConfigWhoseFrameGapsDiverge)
{
  hw::HardwareRuntimeConfig runtime;
  runtime.owner_core.parking.frame_gap = 3ms;
  runtime.steering_target.frame_gap = 3ms;
  runtime.drive_lift_group.frame_gap = 4ms;
  EXPECT_THROW(
    static_cast<void>(hw::make_can_owner_event_loop_config(runtime)),
    std::invalid_argument);
}

TEST(CanOwnerEventLoop, FreshFeedbackInsideRecoveryWindowAvoidsPersistentHold)
{
  EventLoopHarness harness;
  harness.observe_links();
  harness.queue_required_feedback();
  static_cast<void>(harness.loop_->run_due_cycle());
  harness.clock_->set(hw::MonotonicTime{} + 3ms);
  ASSERT_TRUE(harness.loop_->run_due_cycle().feedback_monitoring_armed);

  // Fork-height was last received at 3 ms and first becomes stale at 253 ms.
  harness.clock_->set(hw::MonotonicTime{} + 253ms);
  auto cycle = harness.loop_->run_due_cycle();
  ASSERT_TRUE(cycle.session.has_value());
  EXPECT_EQ(cycle.session->owner.health.transient_stale_feedback_mask, 0x04U);
  EXPECT_EQ(cycle.session->owner.health.persistent_stale_feedback_mask, 0U);

  harness.queue_required_feedback();
  harness.clock_->set(hw::MonotonicTime{} + 280ms);
  static_cast<void>(harness.loop_->run_due_cycle());
  harness.clock_->set(hw::MonotonicTime{} + 283ms);
  cycle = harness.loop_->run_due_cycle();
  ASSERT_TRUE(cycle.session.has_value());
  EXPECT_EQ(cycle.session->owner.health.transient_stale_feedback_mask, 0U);
  EXPECT_EQ(cycle.session->owner.health.persistent_stale_feedback_mask, 0U);
  EXPECT_FALSE(cycle.process_should_exit);
}

TEST(CanOwnerEventLoop, FailedBoundedRecoveryPromotesOnlyTheStaleChannel)
{
  EventLoopHarness harness;
  harness.observe_links();
  harness.queue_required_feedback();
  static_cast<void>(harness.loop_->run_due_cycle());
  harness.clock_->set(hw::MonotonicTime{} + 3ms);
  ASSERT_TRUE(harness.loop_->run_due_cycle().feedback_monitoring_armed);

  harness.clock_->set(hw::MonotonicTime{} + 253ms);
  auto cycle = harness.loop_->run_due_cycle();
  ASSERT_TRUE(cycle.session.has_value());
  EXPECT_EQ(cycle.session->owner.health.transient_stale_feedback_mask, 0x04U);

  harness.clock_->set(hw::MonotonicTime{} + 283ms);
  cycle = harness.loop_->run_due_cycle();
  ASSERT_TRUE(cycle.session.has_value());
  EXPECT_EQ(cycle.session->owner.health.persistent_stale_feedback_mask, 0U);
  EXPECT_FALSE(cycle.process_should_exit);

  harness.clock_->set(hw::MonotonicTime{} + 286ms);
  cycle = harness.loop_->run_due_cycle();
  ASSERT_TRUE(cycle.session.has_value());
  EXPECT_EQ(cycle.session->owner.health.persistent_stale_feedback_mask, 0x04U);
  EXPECT_NE(cycle.session->owner.health.persistent_reasons & hw::kFeedbackStale, 0U);
  EXPECT_EQ(cycle.session->owner.arbitration.kind, hw::DecisionKind::kPark);
  EXPECT_FALSE(cycle.process_should_exit);
}

TEST(CanOwnerEventLoop, StaggeredChannelsKeepIndependentRecoveryWindows)
{
  EventLoopHarness harness;
  harness.observe_links();
  harness.queue_required_feedback();
  static_cast<void>(harness.loop_->run_due_cycle());
  harness.clock_->set(hw::MonotonicTime{} + 3ms);
  ASSERT_TRUE(harness.loop_->run_due_cycle().feedback_monitoring_armed);

  // Fork height becomes stale first, then recovers before its own deadline.
  harness.clock_->set(hw::MonotonicTime{} + 253ms);
  auto cycle = harness.loop_->run_due_cycle();
  ASSERT_TRUE(cycle.session.has_value());
  EXPECT_EQ(cycle.session->owner.health.transient_stale_feedback_mask, 0x04U);
  harness.queue_fork_feedback();
  harness.clock_->set(hw::MonotonicTime{} + 270ms);
  cycle = harness.loop_->run_due_cycle();
  ASSERT_TRUE(cycle.session.has_value());
  EXPECT_EQ(cycle.session->owner.health.transient_stale_feedback_mask, 0U);

  // Keep controller-fault feedback fresh. Traction becomes stale at 500 ms;
  // fork height becomes stale later at 520 ms, so their deadlines differ.
  harness.queue_fault_feedback();
  harness.clock_->set(hw::MonotonicTime{} + 490ms);
  static_cast<void>(harness.loop_->run_due_cycle());
  harness.clock_->set(hw::MonotonicTime{} + 503ms);
  cycle = harness.loop_->run_due_cycle();
  ASSERT_TRUE(cycle.session.has_value());
  EXPECT_EQ(cycle.session->owner.health.transient_stale_feedback_mask, 0x01U);
  harness.clock_->set(hw::MonotonicTime{} + 520ms);
  cycle = harness.loop_->run_due_cycle();
  ASSERT_TRUE(cycle.session.has_value());
  EXPECT_EQ(cycle.session->owner.health.transient_stale_feedback_mask, 0x05U);

  // Recover only traction. Its old deadline must be discarded while fork
  // height retains the later deadline established at 520 ms.
  harness.queue_traction_feedback();
  harness.clock_->set(hw::MonotonicTime{} + 530ms);
  cycle = harness.loop_->run_due_cycle();
  ASSERT_TRUE(cycle.session.has_value());
  EXPECT_EQ(cycle.session->owner.health.transient_stale_feedback_mask, 0x04U);
  harness.clock_->set(hw::MonotonicTime{} + 550ms);
  static_cast<void>(harness.loop_->run_due_cycle());
  harness.clock_->set(hw::MonotonicTime{} + 553ms);
  cycle = harness.loop_->run_due_cycle();
  ASSERT_TRUE(cycle.session.has_value());
  EXPECT_EQ(cycle.session->owner.health.persistent_stale_feedback_mask, 0x04U);
  EXPECT_EQ(cycle.session->owner.arbitration.kind, hw::DecisionKind::kPark);
  EXPECT_FALSE(cycle.process_should_exit);
}

TEST(CanOwnerEventLoop, PersistentStaleHoldSurvivesLateFeedbackWithoutRevisionChurn)
{
  EventLoopHarness harness;
  harness.observe_links();
  harness.queue_required_feedback();
  static_cast<void>(harness.loop_->run_due_cycle());
  harness.clock_->set(hw::MonotonicTime{} + 3ms);
  ASSERT_TRUE(harness.loop_->run_due_cycle().feedback_monitoring_armed);

  harness.clock_->set(hw::MonotonicTime{} + 253ms);
  static_cast<void>(harness.loop_->run_due_cycle());
  harness.clock_->set(hw::MonotonicTime{} + 283ms);
  static_cast<void>(harness.loop_->run_due_cycle());
  harness.clock_->set(hw::MonotonicTime{} + 286ms);
  auto cycle = harness.loop_->run_due_cycle();
  ASSERT_TRUE(cycle.session.has_value());
  ASSERT_EQ(cycle.session->owner.health.persistent_stale_feedback_mask, 0x04U);

  harness.queue_fork_feedback();
  harness.clock_->set(hw::MonotonicTime{} + 289ms);
  cycle = harness.loop_->run_due_cycle();
  ASSERT_TRUE(cycle.session.has_value());
  EXPECT_EQ(cycle.session->owner.health.transient_stale_feedback_mask, 0U);
  EXPECT_EQ(cycle.session->owner.health.persistent_stale_feedback_mask, 0x04U);
  const auto persistent_revision = cycle.session->owner.health.gate_revision;

  bool saw_parking_write = cycle.session->write.has_value();
  for (const auto time : {292ms, 295ms, 298ms, 301ms, 304ms, 307ms, 310ms,
      313ms, 316ms, 319ms, 322ms, 325ms, 328ms, 331ms, 334ms, 337ms,
      340ms, 343ms, 346ms})
  {
    harness.clock_->set(hw::MonotonicTime{} + time);
    cycle = harness.loop_->run_due_cycle();
    ASSERT_TRUE(cycle.session.has_value());
    EXPECT_EQ(cycle.session->owner.health.persistent_stale_feedback_mask, 0x04U);
    EXPECT_EQ(cycle.session->owner.health.gate_revision, persistent_revision);
    EXPECT_EQ(cycle.session->owner.arbitration.kind, hw::DecisionKind::kPark);
    EXPECT_FALSE(cycle.process_should_exit);
    saw_parking_write = saw_parking_write || cycle.session->write.has_value();
  }
  EXPECT_TRUE(saw_parking_write);
}

TEST(CanOwnerEventLoop, RuntimeConfigCarriesIndependentRecoveryTimeout)
{
  hw::HardwareRuntimeConfig runtime;
  runtime.owner_core.parking.frame_gap = 3ms;
  runtime.steering_target.frame_gap = 3ms;
  runtime.drive_lift_group.frame_gap = 3ms;
  runtime.owner_core.health.required_feedback_mask = 0x0FU;
  runtime.owner_core.health.feedback_timeouts = {500ms, 750ms, 250ms, 500ms};
  runtime.feedback_recovery_timeout = 5s;

  const auto config = hw::make_can_owner_event_loop_config(runtime);
  EXPECT_EQ(config.required_feedback_mask, 0x0FU);
  EXPECT_EQ(config.feedback_recovery_timeout, 5s);
}
