#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <memory>
#include <type_traits>
#include <utility>
#include <vector>

#include "tjy_forklift_hardware/can_owner_send_session.hpp"

namespace hw = tjy_forklift_hardware;
using namespace std::chrono_literals;

namespace
{

TEST(CanOwnerSendSessionWriteKind, OnlyPeriodicH0H2TrafficCountsAsHeartbeat)
{
  EXPECT_TRUE(hw::is_periodic_heartbeat_write(
      hw::OwnerSessionWriteKind::kParking));
  EXPECT_TRUE(hw::is_periodic_heartbeat_write(
      hw::OwnerSessionWriteKind::kSteeringTarget));
  EXPECT_TRUE(hw::is_periodic_heartbeat_write(
      hw::OwnerSessionWriteKind::kBaseNonzero));
  EXPECT_TRUE(hw::is_periodic_heartbeat_write(
      hw::OwnerSessionWriteKind::kForkNonzero));
  EXPECT_FALSE(hw::is_periodic_heartbeat_write(
      hw::OwnerSessionWriteKind::kStartupFaultClear));
  EXPECT_FALSE(hw::is_periodic_heartbeat_write(
      hw::OwnerSessionWriteKind::kStartupContactorClose));
  EXPECT_FALSE(hw::is_periodic_heartbeat_write(
      hw::OwnerSessionWriteKind::kTractionRecoveryFaultClear));
  EXPECT_FALSE(hw::is_periodic_heartbeat_write(
      hw::OwnerSessionWriteKind::kTractionRecoveryContactorClose));
}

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

struct LoggedWrite
{
  hw::CanBusRole bus{hw::CanBusRole::kDriveLift};
  hw::CanFrame frame;
};

class FakeOwnedTransport final : public hw::OwnedCanTransport
{
public:
  bool owns_pair() const noexcept override
  {
    return owns_pair_;
  }

  hw::TransportSendResult send(
    hw::CanBusRole bus, const hw::CanFrame & frame) noexcept override
  {
    writes.push_back({bus, frame});
    const auto index = writes.size() - 1U;
    if (!owns_pair_) {
      return {false, ENOTCONN};
    }
    if (index == fail_on_write_index) {
      return {false, EIO};
    }
    return {true, 0};
  }

  hw::TransportReceiveResult receive(hw::CanBusRole bus) noexcept override
  {
    ++receive_calls;
    auto & queue = bus == hw::CanBusRole::kSteering ?
      steering_receives : drive_lift_receives;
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

  bool owns_pair_{true};
  std::size_t fail_on_write_index{std::numeric_limits<std::size_t>::max()};
  std::size_t receive_calls{};
  std::deque<hw::TransportReceiveResult> steering_receives;
  std::deque<hw::TransportReceiveResult> drive_lift_receives;
  std::vector<LoggedWrite> writes;
};

hw::CanOwnerSendSessionConfig config()
{
  const hw::ProtocolCalibration protocol{
    0.0001297674209770115, 55442, 41455.77777, 19982, 0.096,
    0.00005578647998249836};
  hw::ForkHeightControllerConfig fork{
    0.090,
    1.625888427040035,
    0.095721,
    0.200,
    0.003,
    0.005,
    0.005,
    0.010,
    0.002,
    32U,
    32U,
    250ms,
    250ms,
    500ms,
    30s};
  return {
    protocol,
    {0.875911, 0.7853981633974483, 1.5707963267948966, 0.30,
      200U, 2000U, -3675578, 3786462, protocol},
    {{250ms}, {0U, {}}, {3ms, 60ms, 60ms, 0}, -4000000, 4000000},
    {3ms, 60ms, -3675578, 3786462},
    {3ms, 60ms, 200U, 2000U, 32U, 32U},
    fork,
    {},
    {},
    {},
    hw::CanOwnerOperatingMode::kProduction,
    false,
    1.0};
}

hw::OwnerExternalGates gates()
{
  return {true, true, true, true, 0U, 1U};
}

hw::ForkHeightAdmission admission()
{
  return {true, true, true, true, true, true};
}

hw::LinkSnapshot link(hw::CanBusRole bus)
{
  return {bus, hw::CanLinkState::kErrorActive, {}};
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

hw::TransportReceiveResult bus_off(hw::CanBusRole bus)
{
  hw::TransportReceiveResult result;
  result.kind = hw::TransportReceiveKind::kError;
  result.bus = bus;
  result.error_class_mask = 0x40U;
  result.bus_off = true;
  return result;
}

hw::TransportReceiveResult ordinary_bus_error(hw::CanBusRole bus)
{
  hw::TransportReceiveResult result;
  result.kind = hw::TransportReceiveKind::kError;
  result.bus = bus;
  result.error_class_mask = 0x20U;
  return result;
}

class SessionHarness final
{
public:
  explicit SessionHarness(hw::CanOwnerSendSessionConfig session_config = config())
  {
    auto clock = std::make_unique<FakeClock>();
    clock_ = clock.get();
    auto transport = std::make_unique<FakeOwnedTransport>();
    transport_ = transport.get();
    session_ = std::make_unique<hw::CanOwnerSendSession>(
      session_config, std::move(transport), std::move(clock));
  }

  void make_ready()
  {
    ASSERT_TRUE(session_->observe_link(link(hw::CanBusRole::kDriveLift)));
    ASSERT_TRUE(session_->observe_link(link(hw::CanBusRole::kSteering)));
    ASSERT_TRUE(session_->observe_steering_feedback(55442));
    ASSERT_TRUE(session_->arm_feedback_monitoring());
  }

  void start_fork_group(double initial_height_m = 0.190)
  {
    make_ready();
    ASSERT_TRUE(session_->set_authority(hw::ControlAuthority::kForkHeight, 1U));

    auto cycle = session_->run_once(gates(), admission());
    EXPECT_TRUE(cycle.write.has_value());
    EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kParking);
    EXPECT_EQ(cycle.write->bus, hw::CanBusRole::kDriveLift);
    EXPECT_EQ(cycle.write->frame.id, hw::kControlPrefixId);

    const hw::IntentEnvelope intent{
      hw::IntentSource::kForkHeight, 1U, 1U,
      hw::ForkHeightIntent{0.200, 0.005}};
    ASSERT_EQ(session_->submit(intent), hw::SubmitResult::kAccepted);
    ASSERT_TRUE(session_->observe_fork_height(initial_height_m, 1U));

    cycle = session_->run_once(gates(), admission());
    EXPECT_FALSE(cycle.write.has_value());
    EXPECT_FALSE(cycle.owner.motion_intent_eligible);

    clock_->set(hw::MonotonicTime{} + 3ms);
    cycle = session_->run_once(gates(), admission());
    ASSERT_TRUE(cycle.write.has_value());
    EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kParking);
    EXPECT_EQ(cycle.write->frame.id, hw::kLiftCommandId);

    clock_->set(hw::MonotonicTime{} + 6ms);
    cycle = session_->run_once(gates(), admission());
    ASSERT_TRUE(cycle.write.has_value());
    EXPECT_EQ(cycle.write->frame.id, hw::kDriveCommandId);

    cycle = session_->run_once(gates(), admission());
    ASSERT_TRUE(cycle.write.has_value());
    EXPECT_EQ(cycle.write->bus, hw::CanBusRole::kSteering);
    EXPECT_EQ(cycle.write->frame.id, hw::kSteeringTargetId);

    clock_->set(hw::MonotonicTime{} + 9ms);
    cycle = session_->run_once(gates(), admission());
    ASSERT_TRUE(cycle.write.has_value());
    EXPECT_EQ(cycle.write->bus, hw::CanBusRole::kSteering);
    EXPECT_EQ(cycle.write->frame.id, hw::kControlPrefixId);

    cycle = session_->run_once(gates(), admission());
    EXPECT_TRUE(cycle.write.has_value());
    EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kForkNonzero);
    EXPECT_EQ(cycle.write->frame.id, hw::kControlPrefixId);
    EXPECT_FALSE(cycle.drive_lift_completion.has_value());
    EXPECT_FALSE(cycle.fork_height.ever_commanded_motion);
  }

  void finish_handoff_parking(hw::ControlAuthority authority)
  {
    make_ready();
    ASSERT_TRUE(session_->set_authority(authority, 1U));

    auto cycle = session_->run_once(gates(), admission());
    ASSERT_TRUE(cycle.write.has_value());
    EXPECT_EQ(cycle.write->bus, hw::CanBusRole::kDriveLift);
    EXPECT_EQ(cycle.write->frame.id, hw::kControlPrefixId);

    clock_->set(hw::MonotonicTime{} + 3ms);
    cycle = session_->run_once(gates(), admission());
    ASSERT_TRUE(cycle.write.has_value());
    EXPECT_EQ(cycle.write->frame.id, hw::kLiftCommandId);

    clock_->set(hw::MonotonicTime{} + 6ms);
    cycle = session_->run_once(gates(), admission());
    ASSERT_TRUE(cycle.write.has_value());
    EXPECT_EQ(cycle.write->frame.id, hw::kDriveCommandId);

    cycle = session_->run_once(gates(), admission());
    ASSERT_TRUE(cycle.write.has_value());
    EXPECT_EQ(cycle.write->bus, hw::CanBusRole::kSteering);
    EXPECT_EQ(cycle.write->frame.id, hw::kSteeringTargetId);

    clock_->set(hw::MonotonicTime{} + 9ms);
    cycle = session_->run_once(gates(), admission());
    ASSERT_TRUE(cycle.write.has_value());
    EXPECT_EQ(cycle.write->bus, hw::CanBusRole::kSteering);
    EXPECT_EQ(cycle.write->frame.id, hw::kControlPrefixId);
    ASSERT_EQ(transport_->writes.size(), 5U);
  }

  FakeClock * clock_{};
  FakeOwnedTransport * transport_{};
  std::unique_ptr<hw::CanOwnerSendSession> session_;
};

TEST(CanOwnerSendSession, ParkOnlyModeWritesOnlyParkingAndRejectsEveryIntent)
{
  auto session_config = config();
  session_config.operating_mode = hw::CanOwnerOperatingMode::kParkOnlyAcceptance;
  session_config.startup = {false, 300ms, 200ms};
  auto clock = std::make_unique<FakeClock>();
  auto * clock_view = clock.get();
  auto transport = std::make_unique<FakeOwnedTransport>();
  auto * transport_view = transport.get();
  hw::CanOwnerSendSession session(
    session_config, std::move(transport), std::move(clock));

  ASSERT_TRUE(session.set_authority(hw::ControlAuthority::kNone, 1U));
  EXPECT_FALSE(session.set_authority(hw::ControlAuthority::kNavigation, 2U));
  const hw::IntentEnvelope intent{
    hw::IntentSource::kNavigation, 1U, 1U,
    hw::BaseMotionIntent{0.10, 0.0}};
  EXPECT_EQ(session.submit(intent), hw::SubmitResult::kRejectedNoAuthority);
  EXPECT_TRUE(session.session_fault_latched());

  ASSERT_TRUE(session.observe_link(link(hw::CanBusRole::kDriveLift)));
  ASSERT_TRUE(session.observe_link(link(hw::CanBusRole::kSteering)));
  auto cycle = session.run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kParking);
  EXPECT_EQ(cycle.write->bus, hw::CanBusRole::kDriveLift);

  clock_view->set(hw::MonotonicTime{} + 3ms);
  cycle = session.run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kParking);
  clock_view->set(hw::MonotonicTime{} + 6ms);
  cycle = session.run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kParking);

  // H0只有收到本车实测舵角后才进入停车调度；占位零值从不发送。
  ASSERT_TRUE(session.observe_steering_feedback(123456));
  cycle = session.run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kParking);
  EXPECT_EQ(cycle.write->bus, hw::CanBusRole::kSteering);
  EXPECT_EQ(cycle.write->frame, hw::build_steering_target(123456));

  ASSERT_FALSE(transport_view->writes.empty());
  const auto h2_park = hw::build_drive_lift_group(hw::DriveLiftAction::kStop, 0U);
  const auto h0_target = hw::build_steering_target(123456);
  const auto h0_prefix = hw::make_frame(hw::kControlPrefixId, {});
  EXPECT_TRUE(std::all_of(
    transport_view->writes.begin(), transport_view->writes.end(),
    [&h2_park, &h0_target, &h0_prefix](const LoggedWrite & write) {
      if (write.bus == hw::CanBusRole::kDriveLift) {
        return std::any_of(
          h2_park.begin(), h2_park.end(),
          [&write](const hw::CanFrame & frame) {return write.frame == frame;});
      }
      return write.bus == hw::CanBusRole::kSteering &&
             (write.frame == h0_target || write.frame == h0_prefix);
    }));
}

TEST(CanOwnerSendSession, ColdStartFramesUseSoleOwnerWithoutInterruptingParking)
{
  auto session_config = config();
  session_config.startup = {true, 300ms, 200ms};
  auto clock = std::make_unique<FakeClock>();
  auto * clock_view = clock.get();
  auto transport = std::make_unique<FakeOwnedTransport>();
  auto * transport_view = transport.get();
  hw::CanOwnerSendSession session(
    session_config, std::move(transport), std::move(clock));
  ASSERT_TRUE(session.observe_link(link(hw::CanBusRole::kDriveLift)));
  ASSERT_TRUE(session.observe_link(link(hw::CanBusRole::kSteering)));

  auto cycle = session.run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kParking);
  clock_view->set(hw::MonotonicTime{} + 3ms);
  cycle = session.run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->frame.id, hw::kLiftCommandId);
  clock_view->set(hw::MonotonicTime{} + 6ms);
  cycle = session.run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->frame.id, hw::kDriveCommandId);

  clock_view->set(hw::MonotonicTime{} + 9ms);
  cycle = session.run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kStartupFaultClear);
  EXPECT_EQ(cycle.write->frame, hw::build_fault_clear());

  // 到期时若停车组也到期，停车优先并完整结束，吸合帧随后进入空闲时隙。
  clock_view->set(hw::MonotonicTime{} + 309ms);
  cycle = session.run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kParking);
  clock_view->set(hw::MonotonicTime{} + 312ms);
  cycle = session.run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  clock_view->set(hw::MonotonicTime{} + 315ms);
  cycle = session.run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  clock_view->set(hw::MonotonicTime{} + 318ms);
  cycle = session.run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kStartupContactorClose);
  EXPECT_EQ(cycle.write->frame, hw::build_contactor_close());

  EXPECT_EQ(
    std::count_if(
      transport_view->writes.begin(), transport_view->writes.end(),
      [](const LoggedWrite & write) {return write.frame == hw::build_fault_clear();}),
    1);
  EXPECT_EQ(
    std::count_if(
      transport_view->writes.begin(), transport_view->writes.end(),
      [](const LoggedWrite & write) {return write.frame == hw::build_contactor_close();}),
    1);
}

TEST(CanOwnerSendSession, NavigationZeroSpeedRunsOneRecoveryThenParks)
{
  auto session_config = config();
  session_config.startup = {false, 300ms, 200ms};
  session_config.traction_no_response = {true, 30ms, 50ms, 20ms, 20ms, 10.0, 6ms};
  SessionHarness harness(session_config);
  harness.finish_handoff_parking(hw::ControlAuthority::kNavigation);

  std::uint64_t sequence = 0U;
  std::size_t recovery_clear_count = 0U;
  std::size_t recovery_close_count = 0U;
  std::size_t parking_after_recovery = 0U;
  bool recovery_seen = false;
  bool resumed_traction_seen = false;
  bool h0_parking_seen_during_recovery = false;
  bool h2_parking_seen_during_recovery = false;
  std::size_t base_action_count = 0U;
  std::size_t eligible_base_cycles = 0U;
  std::size_t fresh_zero_snapshots = 0U;

  for (std::int64_t elapsed_ms = 12; elapsed_ms <= 760; elapsed_ms += 3) {
    harness.clock_->set(
      hw::MonotonicTime{} + std::chrono::milliseconds(elapsed_ms));
    if ((elapsed_ms - 12) % 99 == 0) {
      const hw::IntentEnvelope intent{
        hw::IntentSource::kNavigation, 1U, ++sequence,
        hw::BaseMotionIntent{0.10, 0.0}};
      ASSERT_EQ(
        harness.session_->submit(intent), hw::SubmitResult::kAccepted);
    }
    // H2每周期只读取一帧；交替注入新鲜零轮速和0x288=0。
    if (elapsed_ms % 6 == 0) {
      harness.transport_->drive_lift_receives.push_back(
        data(
          hw::CanBusRole::kDriveLift,
          hw::make_frame(hw::kTractionFeedbackId, {0, 0, 0, 0, 0, 0, 0, 0})));
    } else {
      harness.transport_->drive_lift_receives.push_back(
        data(
          hw::CanBusRole::kDriveLift,
          hw::make_frame(hw::kFaultFeedbackId, {0, 0, 0, 0, 0, 0, 0, 0})));
    }

    const auto cycle = harness.session_->run_once(gates(), admission());
    ASSERT_FALSE(cycle.session_fault_latched) << "时刻=" << elapsed_ms << "ms";
    if (cycle.owner.arbitration.kind == hw::DecisionKind::kBaseMotion &&
      cycle.owner.motion_intent_eligible && !cycle.owner.health.safe_hold)
    {
      ++eligible_base_cycles;
    }
    if (cycle.feedback.traction.has_value() &&
      cycle.feedback.traction->speed_mps == 0.0 &&
      cycle.feedback.controller_fault.has_value() &&
      cycle.feedback.controller_fault->code == 0U)
    {
      ++fresh_zero_snapshots;
    }
    if (!cycle.write.has_value()) {
      continue;
    }
    if (cycle.write->kind == hw::OwnerSessionWriteKind::kBaseNonzero &&
      cycle.write->frame.id == hw::kDriveCommandId)
    {
      ++base_action_count;
    }
    if (cycle.write->kind ==
      hw::OwnerSessionWriteKind::kTractionRecoveryFaultClear)
    {
      ++recovery_clear_count;
      recovery_seen = true;
      EXPECT_EQ(cycle.write->frame, hw::build_fault_clear());
    } else if (cycle.write->kind ==
      hw::OwnerSessionWriteKind::kTractionRecoveryContactorClose)
    {
      ++recovery_close_count;
      EXPECT_EQ(cycle.write->frame, hw::build_contactor_close());
    } else if (recovery_seen && cycle.write->kind ==
      hw::OwnerSessionWriteKind::kBaseNonzero)
    {
      resumed_traction_seen = true;
    } else if (recovery_seen && cycle.write->kind ==
      hw::OwnerSessionWriteKind::kParking)
    {
      ++parking_after_recovery;
      h0_parking_seen_during_recovery =
        h0_parking_seen_during_recovery ||
        cycle.write->bus == hw::CanBusRole::kSteering;
      h2_parking_seen_during_recovery =
        h2_parking_seen_during_recovery ||
        cycle.write->bus == hw::CanBusRole::kDriveLift;
    }
  }

  EXPECT_GT(base_action_count, 0U);
  EXPECT_GT(eligible_base_cycles, 0U);
  EXPECT_GT(fresh_zero_snapshots, 0U);
  EXPECT_EQ(recovery_clear_count, 1U);
  EXPECT_EQ(recovery_close_count, 1U);
  EXPECT_TRUE(resumed_traction_seen);
  EXPECT_GT(parking_after_recovery, 0U);
  EXPECT_TRUE(h0_parking_seen_during_recovery);
  EXPECT_TRUE(h2_parking_seen_during_recovery);
  EXPECT_FALSE(harness.session_->session_fault_latched());
}

TEST(CanOwnerSendSession, DockingPivotZeroSpeedUsesTheSameOneShotRecovery)
{
  auto session_config = config();
  session_config.startup = {false, 300ms, 200ms};
  session_config.traction_no_response = {true, 30ms, 50ms, 20ms, 20ms, 10.0, 6ms};
  SessionHarness harness(session_config);
  harness.finish_handoff_parking(hw::ControlAuthority::kDocking);

  std::uint64_t sequence = 0U;
  std::size_t traction_count = 0U;
  std::size_t recovery_clear_count = 0U;
  std::size_t recovery_close_count = 0U;
  for (std::int64_t elapsed_ms = 12; elapsed_ms <= 760; elapsed_ms += 3) {
    harness.clock_->set(
      hw::MonotonicTime{} + std::chrono::milliseconds(elapsed_ms));
    if ((elapsed_ms - 12) % 99 == 0) {
      const hw::IntentEnvelope intent{
        hw::IntentSource::kDocking, 1U, ++sequence,
        hw::DockingPivotIntent{-1.5707963267948966, -0.04 / 0.875911}};
      ASSERT_EQ(
        harness.session_->submit(intent), hw::SubmitResult::kAccepted);
    }
    ASSERT_TRUE(harness.session_->observe_steering_feedback(-3675578));
    if (elapsed_ms % 6 == 0) {
      harness.transport_->drive_lift_receives.push_back(
        data(
          hw::CanBusRole::kDriveLift,
          hw::make_frame(hw::kTractionFeedbackId, {0, 0, 0, 0, 0, 0, 0, 0})));
    } else {
      harness.transport_->drive_lift_receives.push_back(
        data(
          hw::CanBusRole::kDriveLift,
          hw::make_frame(hw::kFaultFeedbackId, {0, 0, 0, 0, 0, 0, 0, 0})));
    }

    const auto cycle = harness.session_->run_once(gates(), admission());
    ASSERT_FALSE(cycle.session_fault_latched) << "时刻=" << elapsed_ms << "ms";
    if (!cycle.write.has_value()) {
      continue;
    }
    traction_count += cycle.write->kind == hw::OwnerSessionWriteKind::kBaseNonzero;
    recovery_clear_count +=
      cycle.write->kind == hw::OwnerSessionWriteKind::kTractionRecoveryFaultClear;
    recovery_close_count +=
      cycle.write->kind == hw::OwnerSessionWriteKind::kTractionRecoveryContactorClose;
  }

  EXPECT_GT(traction_count, 0U);
  EXPECT_EQ(recovery_clear_count, 1U);
  EXPECT_EQ(recovery_close_count, 1U);
  EXPECT_FALSE(harness.session_->session_fault_latched());
}

TEST(CanOwnerSendSession, DockingBaseMotionZeroSpeedUsesTheSameOneShotRecovery)
{
  auto session_config = config();
  session_config.startup = {false, 300ms, 200ms};
  session_config.traction_no_response = {true, 30ms, 50ms, 20ms, 20ms, 10.0, 6ms};
  SessionHarness harness(session_config);
  harness.finish_handoff_parking(hw::ControlAuthority::kDocking);

  std::uint64_t sequence = 0U;
  std::size_t traction_count = 0U;
  std::size_t recovery_clear_count = 0U;
  std::size_t recovery_close_count = 0U;
  for (std::int64_t elapsed_ms = 12; elapsed_ms <= 760; elapsed_ms += 3) {
    harness.clock_->set(
      hw::MonotonicTime{} + std::chrono::milliseconds(elapsed_ms));
    if ((elapsed_ms - 12) % 99 == 0) {
      const hw::IntentEnvelope intent{
        hw::IntentSource::kDocking, 1U, ++sequence,
        hw::BaseMotionIntent{0.08, -0.10}};
      ASSERT_EQ(
        harness.session_->submit(intent), hw::SubmitResult::kAccepted);
    }
    ASSERT_TRUE(harness.session_->observe_steering_feedback(-183647));
    if (elapsed_ms % 6 == 0) {
      harness.transport_->drive_lift_receives.push_back(
        data(
          hw::CanBusRole::kDriveLift,
          hw::make_frame(hw::kTractionFeedbackId, {0, 0, 0, 0, 0, 0, 0, 0})));
    } else {
      harness.transport_->drive_lift_receives.push_back(
        data(
          hw::CanBusRole::kDriveLift,
          hw::make_frame(hw::kFaultFeedbackId, {0, 0, 0, 0, 0, 0, 0, 0})));
    }

    const auto cycle = harness.session_->run_once(gates(), admission());
    ASSERT_FALSE(cycle.session_fault_latched) << "时刻=" << elapsed_ms << "ms";
    if (!cycle.write.has_value()) {
      continue;
    }
    traction_count += cycle.write->kind == hw::OwnerSessionWriteKind::kBaseNonzero;
    recovery_clear_count +=
      cycle.write->kind == hw::OwnerSessionWriteKind::kTractionRecoveryFaultClear;
    recovery_close_count +=
      cycle.write->kind == hw::OwnerSessionWriteKind::kTractionRecoveryContactorClose;
  }

  EXPECT_GT(traction_count, 0U);
  EXPECT_EQ(recovery_clear_count, 1U);
  EXPECT_EQ(recovery_close_count, 1U);
  EXPECT_FALSE(harness.session_->session_fault_latched());
}

TEST(CanOwnerSendSession, IsolatedWheelPulseDoesNotDisarmStartupRecovery)
{
  for (const std::int16_t pulse_rpm : {1, 96, -96}) {
    SCOPED_TRACE(pulse_rpm);
    auto session_config = config();
    session_config.startup = {false, 300ms, 200ms};
    session_config.traction_no_response = {true, 30ms, 50ms, 20ms, 20ms, 10.0, 6ms};
    SessionHarness harness(session_config);
    harness.finish_handoff_parking(hw::ControlAuthority::kNavigation);

    std::uint64_t sequence = 0U;
    bool base_drive_action_seen = false;
    bool nonzero_traction_sent = false;
    bool pulse_observed = false;
    std::size_t recovery_write_count = 0U;

    for (std::int64_t elapsed_ms = 12; elapsed_ms <= 500; elapsed_ms += 3) {
      harness.clock_->set(
        hw::MonotonicTime{} + std::chrono::milliseconds(elapsed_ms));
      if ((elapsed_ms - 12) % 99 == 0) {
        const hw::IntentEnvelope intent{
          hw::IntentSource::kNavigation, 1U, ++sequence,
          hw::BaseMotionIntent{0.10, 0.0}};
        ASSERT_EQ(
          harness.session_->submit(intent), hw::SubmitResult::kAccepted);
      }

      if (elapsed_ms % 6 == 0) {
        const std::uint16_t encoded_rpm = base_drive_action_seen && !nonzero_traction_sent ?
          static_cast<std::uint16_t>(pulse_rpm) : 0U;
        harness.transport_->drive_lift_receives.push_back(
          data(
            hw::CanBusRole::kDriveLift,
            hw::make_frame(
              hw::kTractionFeedbackId,
              {static_cast<std::uint8_t>(encoded_rpm & 0xFFU),
              static_cast<std::uint8_t>((encoded_rpm >> 8U) & 0xFFU), 0, 0, 0, 0, 0, 0})));
        nonzero_traction_sent = nonzero_traction_sent || encoded_rpm != 0U;
      } else {
        harness.transport_->drive_lift_receives.push_back(
          data(
            hw::CanBusRole::kDriveLift,
            hw::make_frame(hw::kFaultFeedbackId, {0, 0, 0, 0, 0, 0, 0, 0})));
      }

      const auto cycle = harness.session_->run_once(gates(), admission());
      ASSERT_FALSE(cycle.session_fault_latched) << "时刻=" << elapsed_ms << "ms";
      pulse_observed = pulse_observed ||
        (cycle.feedback.traction.has_value() &&
        cycle.feedback.traction->speed_mps != 0.0);
      base_drive_action_seen = base_drive_action_seen ||
        (cycle.write.has_value() &&
        cycle.write->kind == hw::OwnerSessionWriteKind::kBaseNonzero &&
        cycle.write->frame.id == hw::kDriveCommandId);
      if (cycle.write.has_value() &&
        (cycle.write->kind ==
        hw::OwnerSessionWriteKind::kTractionRecoveryFaultClear ||
        cycle.write->kind ==
        hw::OwnerSessionWriteKind::kTractionRecoveryContactorClose))
      {
        ++recovery_write_count;
      }
    }

    ASSERT_TRUE(pulse_observed);
    EXPECT_EQ(recovery_write_count, 2U);
    EXPECT_FALSE(harness.session_->session_fault_latched());
  }
}

TEST(CanOwnerSendSession, MinimumAdmittedWheelResponseDisarmsStartupRecovery)
{
  auto session_config = config();
  session_config.startup = {false, 300ms, 200ms};
  session_config.traction_no_response = {true, 30ms, 50ms, 20ms, 20ms, 10.0, 6ms};
  SessionHarness harness(session_config);
  harness.finish_handoff_parking(hw::ControlAuthority::kNavigation);

  std::uint64_t sequence = 0U;
  bool base_drive_action_seen = false;
  bool meaningful_response_sent = false;
  std::size_t recovery_write_count = 0U;
  for (std::int64_t elapsed_ms = 12; elapsed_ms <= 500; elapsed_ms += 3) {
    harness.clock_->set(
      hw::MonotonicTime{} + std::chrono::milliseconds(elapsed_ms));
    if ((elapsed_ms - 12) % 99 == 0) {
      const hw::IntentEnvelope intent{
        hw::IntentSource::kNavigation, 1U, ++sequence,
        hw::BaseMotionIntent{0.10, 0.0}};
      ASSERT_EQ(
        harness.session_->submit(intent), hw::SubmitResult::kAccepted);
    }
    if (elapsed_ms % 6 == 0) {
      const std::uint16_t rpm =
        base_drive_action_seen ? 200U : 0U;
      harness.transport_->drive_lift_receives.push_back(
        data(
          hw::CanBusRole::kDriveLift,
          hw::make_frame(
            hw::kTractionFeedbackId,
            {static_cast<std::uint8_t>(rpm & 0xFFU),
              static_cast<std::uint8_t>((rpm >> 8U) & 0xFFU),
              0, 0, 0, 0, 0, 0})));
      meaningful_response_sent = meaningful_response_sent || rpm != 0U;
    } else {
      harness.transport_->drive_lift_receives.push_back(
        data(
          hw::CanBusRole::kDriveLift,
          hw::make_frame(hw::kFaultFeedbackId, {0, 0, 0, 0, 0, 0, 0, 0})));
    }

    const auto cycle = harness.session_->run_once(gates(), admission());
    ASSERT_FALSE(cycle.session_fault_latched) << "时刻=" << elapsed_ms << "ms";
    base_drive_action_seen = base_drive_action_seen ||
      (cycle.write.has_value() &&
      cycle.write->kind == hw::OwnerSessionWriteKind::kBaseNonzero &&
      cycle.write->frame.id == hw::kDriveCommandId);
    if (cycle.write.has_value() &&
      (cycle.write->kind ==
      hw::OwnerSessionWriteKind::kTractionRecoveryFaultClear ||
      cycle.write->kind ==
      hw::OwnerSessionWriteKind::kTractionRecoveryContactorClose))
    {
      ++recovery_write_count;
    }
  }

  ASSERT_TRUE(meaningful_response_sent);
  EXPECT_EQ(recovery_write_count, 0U);
  EXPECT_FALSE(harness.session_->session_fault_latched());
}

TEST(CanOwnerSendSession, Measured193RpmWithdrawalDoesNotTriggerNoResponseRecovery)
{
  for (const std::int16_t response_rpm : {-193, 193}) {
    SCOPED_TRACE(response_rpm);
    auto session_config = config();
    session_config.startup = {false, 300ms, 200ms};
    session_config.traction_no_response = {true, 30ms, 50ms, 20ms, 20ms, 10.0, 6ms};
    SessionHarness harness(session_config);
    harness.finish_handoff_parking(hw::ControlAuthority::kDocking);

    std::uint64_t sequence = 0U;
    bool base_drive_action_seen = false;
    bool meaningful_response_sent = false;
    std::size_t recovery_write_count = 0U;
    for (std::int64_t elapsed_ms = 12; elapsed_ms <= 500; elapsed_ms += 3) {
      harness.clock_->set(
        hw::MonotonicTime{} + std::chrono::milliseconds(elapsed_ms));
      if ((elapsed_ms - 12) % 99 == 0) {
        const hw::IntentEnvelope intent{
          hw::IntentSource::kDocking, 1U, ++sequence,
          hw::BaseMotionIntent{response_rpm < 0 ? -0.03 : 0.03, 0.0}};
        ASSERT_EQ(
          harness.session_->submit(intent), hw::SubmitResult::kAccepted);
      }
      if (elapsed_ms % 6 == 0) {
        const std::uint16_t rpm =
          base_drive_action_seen ? static_cast<std::uint16_t>(response_rpm) : 0U;
        harness.transport_->drive_lift_receives.push_back(
          data(
            hw::CanBusRole::kDriveLift,
            hw::make_frame(
              hw::kTractionFeedbackId,
              {static_cast<std::uint8_t>(rpm & 0xFFU),
                static_cast<std::uint8_t>((rpm >> 8U) & 0xFFU),
                0, 0, 0, 0, 0, 0})));
        meaningful_response_sent = meaningful_response_sent || rpm != 0U;
      } else {
        harness.transport_->drive_lift_receives.push_back(
          data(
            hw::CanBusRole::kDriveLift,
            hw::make_frame(hw::kFaultFeedbackId, {0, 0, 0, 0, 0, 0, 0, 0})));
      }

      const auto cycle = harness.session_->run_once(gates(), admission());
      ASSERT_FALSE(cycle.session_fault_latched) << "时刻=" << elapsed_ms << "ms";
      base_drive_action_seen = base_drive_action_seen ||
        (cycle.write.has_value() &&
        cycle.write->kind == hw::OwnerSessionWriteKind::kBaseNonzero &&
        cycle.write->frame.id == hw::kDriveCommandId);
      if (cycle.write.has_value() &&
        (cycle.write->kind ==
        hw::OwnerSessionWriteKind::kTractionRecoveryFaultClear ||
        cycle.write->kind ==
        hw::OwnerSessionWriteKind::kTractionRecoveryContactorClose))
      {
        ++recovery_write_count;
      }
    }

    ASSERT_TRUE(meaningful_response_sent);
    EXPECT_EQ(recovery_write_count, 0U);
    EXPECT_FALSE(harness.session_->session_fault_latched());
  }
}

TEST(CanOwnerSendSession, ParkedResumeRearmsOneStartRecoveryInTheSameAuthority)
{
  auto session_config = config();
  session_config.startup = {false, 300ms, 200ms};
  session_config.traction_no_response = {true, 30ms, 50ms, 20ms, 20ms, 10.0, 6ms};
  SessionHarness harness(session_config);
  harness.finish_handoff_parking(hw::ControlAuthority::kNavigation);
  std::uint64_t sequence = 0U;
  bool first_motion_sent = false;
  std::size_t clear_count = 0U;
  std::size_t close_count = 0U;
  for (int elapsed = 12; elapsed <= 1200; elapsed += 3) {
    harness.clock_->set(hw::MonotonicTime{} + std::chrono::milliseconds(elapsed));
    if ((elapsed - 12) % 9 == 0) {
      hw::IntentPayload payload = hw::BaseMotionIntent{0.03, 0.0};
      if (elapsed >= 120 && elapsed < 240) {payload = hw::ParkIntent{};}
      ASSERT_EQ(harness.session_->submit({hw::IntentSource::kNavigation, 1U,
        ++sequence, payload}), hw::SubmitResult::kAccepted);
    }
    if (elapsed % 6 == 0) {
      const std::uint8_t rpm = elapsed < 120 && first_motion_sent ? 193U : 0U;
      harness.transport_->drive_lift_receives.push_back(data(hw::CanBusRole::kDriveLift,
        hw::make_frame(hw::kTractionFeedbackId, {rpm, 0, 0, 0, 0, 0, 0, 0})));
    } else {
      harness.transport_->drive_lift_receives.push_back(data(hw::CanBusRole::kDriveLift,
        hw::make_frame(hw::kFaultFeedbackId, {0, 0, 0, 0, 0, 0, 0, 0})));
    }
    const auto cycle = harness.session_->run_once(gates(), admission());
    ASSERT_FALSE(cycle.session_fault_latched);
    if (!cycle.write.has_value()) {continue;}
    first_motion_sent = first_motion_sent ||
      cycle.write->kind == hw::OwnerSessionWriteKind::kBaseNonzero;
    clear_count += cycle.write->kind == hw::OwnerSessionWriteKind::kTractionRecoveryFaultClear;
    close_count += cycle.write->kind == hw::OwnerSessionWriteKind::kTractionRecoveryContactorClose;
  }
  EXPECT_TRUE(first_motion_sent);
  EXPECT_EQ(clear_count, 1U);
  EXPECT_EQ(close_count, 1U);
}

TEST(CanOwnerSendSession, PlanningParkPausesRecoveryVerificationUntilTractionResumes)
{
  auto session_config = config();
  session_config.startup = {false, 300ms, 200ms};
  session_config.traction_no_response = {true, 30ms, 50ms, 20ms, 20ms, 10.0, 6ms};
  SessionHarness harness(session_config);
  harness.finish_handoff_parking(hw::ControlAuthority::kNavigation);
  std::uint64_t sequence = 0U;
  std::size_t clear_count = 0U;
  std::size_t resumed_drive_count = 0U;
  for (int elapsed = 12; elapsed <= 1200; elapsed += 3) {
    harness.clock_->set(hw::MonotonicTime{} + std::chrono::milliseconds(elapsed));
    if ((elapsed - 12) % 9 == 0) {
      hw::IntentPayload payload = hw::BaseMotionIntent{0.03, 0.0};
      if (elapsed >= 570 && elapsed < 870) {payload = hw::ParkIntent{};}
      ASSERT_EQ(harness.session_->submit({hw::IntentSource::kNavigation, 1U,
        ++sequence, payload}), hw::SubmitResult::kAccepted);
    }
    if (elapsed % 6 == 0) {
      const std::uint8_t rpm = elapsed >= 870 ? 193U : 0U;
      harness.transport_->drive_lift_receives.push_back(data(hw::CanBusRole::kDriveLift,
        hw::make_frame(hw::kTractionFeedbackId, {rpm, 0, 0, 0, 0, 0, 0, 0})));
    } else {
      harness.transport_->drive_lift_receives.push_back(data(hw::CanBusRole::kDriveLift,
        hw::make_frame(hw::kFaultFeedbackId, {0, 0, 0, 0, 0, 0, 0, 0})));
    }
    const auto cycle = harness.session_->run_once(gates(), admission());
    ASSERT_FALSE(cycle.session_fault_latched);
    if (!cycle.write.has_value()) {continue;}
    clear_count += cycle.write->kind == hw::OwnerSessionWriteKind::kTractionRecoveryFaultClear;
    if (elapsed >= 1000 && cycle.write->kind == hw::OwnerSessionWriteKind::kBaseNonzero) {
      ++resumed_drive_count;
    }
  }
  EXPECT_EQ(clear_count, 1U);
  EXPECT_GT(resumed_drive_count, 0U);
}

TEST(CanOwnerSendSession, SteeringRunsWhileH2StartupWaitsWithoutMeasuredAngle)
{
  auto session_config = config();
  session_config.startup = {true, 300ms, 200ms};
  auto clock = std::make_unique<FakeClock>();
  auto * clock_view = clock.get();
  auto transport = std::make_unique<FakeOwnedTransport>();
  hw::CanOwnerSendSession session(
    session_config, std::move(transport), std::move(clock));
  ASSERT_TRUE(session.observe_link(link(hw::CanBusRole::kDriveLift)));
  ASSERT_TRUE(session.observe_link(link(hw::CanBusRole::kSteering)));
  ASSERT_TRUE(session.set_authority(hw::ControlAuthority::kDocking, 1U));

  for (const auto at : {0ms, 3ms, 6ms}) {
    clock_view->set(hw::MonotonicTime{} + at);
    const auto cycle = session.run_once(gates(), admission());
    ASSERT_TRUE(cycle.write.has_value());
    EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kParking);
    EXPECT_EQ(cycle.write->bus, hw::CanBusRole::kDriveLift);
  }
  clock_view->set(hw::MonotonicTime{} + 9ms);
  auto cycle = session.run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kStartupFaultClear);

  const hw::IntentEnvelope intent{
    hw::IntentSource::kDocking, 1U, 1U,
    hw::SteeringPreparationIntent{0.25}};
  clock_view->set(hw::MonotonicTime{} + 10ms);
  ASSERT_EQ(session.submit(intent), hw::SubmitResult::kAccepted);
  clock_view->set(hw::MonotonicTime{} + 12ms);
  cycle = session.run_once(gates(), admission());
  EXPECT_FALSE(cycle.write.has_value());
  EXPECT_EQ(cycle.owner.arbitration.blocker, hw::DecisionBlocker::kAuthorityHandoff);

  // 权限交接周期不会重放交接前意图；下一序列才可开始H0周期流。
  const hw::IntentEnvelope admitted{
    hw::IntentSource::kDocking, 1U, 2U,
    hw::SteeringPreparationIntent{0.25}};
  clock_view->set(hw::MonotonicTime{} + 13ms);
  ASSERT_EQ(session.submit(admitted), hw::SubmitResult::kAccepted);
  clock_view->set(hw::MonotonicTime{} + 15ms);
  cycle = session.run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.owner.arbitration.kind, hw::DecisionKind::kSteeringPreparation);
  EXPECT_TRUE(cycle.owner.motion_intent_eligible);
  EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kSteeringTarget);
  EXPECT_EQ(cycle.write->bus, hw::CanBusRole::kSteering);
  EXPECT_EQ(cycle.write->frame.id, hw::kSteeringTargetId);

  clock_view->set(hw::MonotonicTime{} + 18ms);
  cycle = session.run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kSteeringTarget);
  EXPECT_EQ(cycle.write->frame.id, hw::kControlPrefixId);
  EXPECT_FALSE(cycle.session_fault_latched);
}

static_assert(!std::is_copy_constructible_v<hw::CanOwnerSendSession>);
static_assert(!std::is_copy_assignable_v<hw::CanOwnerSendSession>);
static_assert(!std::is_move_constructible_v<hw::CanOwnerSendSession>);
static_assert(!std::is_move_assignable_v<hw::CanOwnerSendSession>);

}  // namespace

TEST(CanOwnerSendSession, CompletesParkingGroupsBeforeOneExactForkGroup)
{
  SessionHarness harness;
  harness.start_fork_group();

  harness.clock_->set(hw::MonotonicTime{} + 12ms);
  auto cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kForkNonzero);
  EXPECT_EQ(cycle.write->frame.id, hw::kLiftCommandId);
  EXPECT_EQ(cycle.write->frame.data[0], 32U);
  EXPECT_FALSE(cycle.drive_lift_completion.has_value());
  EXPECT_FALSE(cycle.fork_height.ever_commanded_motion);

  harness.clock_->set(hw::MonotonicTime{} + 15ms);
  cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->frame.id, hw::kDriveCommandId);
  ASSERT_TRUE(cycle.drive_lift_completion.has_value());
  EXPECT_EQ(
    cycle.drive_lift_completion->outcome,
    hw::DriveLiftGroupOutcome::kSucceeded);
  EXPECT_TRUE(cycle.fork_height.ever_commanded_motion);
  EXPECT_FALSE(cycle.session_fault_latched);
  EXPECT_FALSE(cycle.process_should_exit);

  ASSERT_EQ(harness.transport_->writes.size(), 8U);
  EXPECT_EQ(harness.transport_->writes[0].frame.id, hw::kControlPrefixId);
  EXPECT_EQ(harness.transport_->writes[1].frame.id, hw::kLiftCommandId);
  EXPECT_EQ(harness.transport_->writes[2].frame.id, hw::kDriveCommandId);
  EXPECT_EQ(harness.transport_->writes[5].frame.id, hw::kControlPrefixId);
  EXPECT_EQ(harness.transport_->writes[6].frame.id, hw::kLiftCommandId);
  EXPECT_EQ(harness.transport_->writes[7].frame.id, hw::kDriveCommandId);
}

TEST(CanOwnerSendSession, CompletesBoundH0TargetBeforeFirstH2TractionGroup)
{
  SessionHarness harness;
  harness.finish_handoff_parking(hw::ControlAuthority::kNavigation);
  const hw::IntentEnvelope intent{
    hw::IntentSource::kNavigation, 1U, 1U,
    hw::BaseMotionIntent{0.10, 0.0}};
  ASSERT_EQ(harness.session_->submit(intent), hw::SubmitResult::kAccepted);

  auto cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.encoded_base_motion.has_value());
  ASSERT_EQ(
    cycle.encoded_base_motion->status, hw::CommandEncodingStatus::kEncoded);
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kSteeringTarget);
  EXPECT_EQ(cycle.write->bus, hw::CanBusRole::kSteering);
  EXPECT_EQ(cycle.write->frame.id, hw::kSteeringTargetId);
  EXPECT_FALSE(cycle.steering_target_completion.has_value());

  harness.clock_->set(hw::MonotonicTime{} + 12ms);
  cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kSteeringTarget);
  EXPECT_EQ(cycle.write->frame.id, hw::kControlPrefixId);
  ASSERT_TRUE(cycle.steering_target_completion.has_value());
  EXPECT_EQ(
    cycle.steering_target_completion->outcome,
    hw::SteeringTargetOutcome::kSucceeded);

  cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kBaseNonzero);
  EXPECT_EQ(cycle.write->bus, hw::CanBusRole::kDriveLift);
  EXPECT_EQ(cycle.write->frame.id, hw::kControlPrefixId);

  harness.clock_->set(hw::MonotonicTime{} + 15ms);
  cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->frame.id, hw::kLiftCommandId);
  EXPECT_EQ(cycle.write->frame.data[0], 0U);

  harness.clock_->set(hw::MonotonicTime{} + 18ms);
  cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->frame.id, hw::kDriveCommandId);
  EXPECT_EQ(cycle.write->frame.data[2], 0x47U);
  EXPECT_GT(cycle.write->frame.data[0], 0U);
  ASSERT_TRUE(cycle.drive_lift_completion.has_value());
  EXPECT_EQ(
    cycle.drive_lift_completion->outcome,
    hw::DriveLiftGroupOutcome::kSucceeded);
  EXPECT_FALSE(cycle.session_fault_latched);
  EXPECT_FALSE(cycle.process_should_exit);

  ASSERT_EQ(harness.transport_->writes.size(), 10U);
  EXPECT_EQ(harness.transport_->writes[5].frame.id, hw::kSteeringTargetId);
  EXPECT_EQ(harness.transport_->writes[6].frame.id, hw::kControlPrefixId);
  EXPECT_EQ(harness.transport_->writes[7].frame.id, hw::kControlPrefixId);
  EXPECT_EQ(harness.transport_->writes[8].frame.id, hw::kLiftCommandId);
  EXPECT_EQ(harness.transport_->writes[9].frame.id, hw::kDriveCommandId);

  harness.clock_->set(hw::MonotonicTime{} + 68ms);
  cycle = harness.session_->run_once(gates(), admission());
  EXPECT_FALSE(cycle.write.has_value());
  harness.clock_->set(hw::MonotonicTime{} + 69ms);
  cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kSteeringTarget);
  EXPECT_EQ(cycle.write->frame.id, hw::kSteeringTargetId);
  harness.clock_->set(hw::MonotonicTime{} + 72ms);
  cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kSteeringTarget);
  EXPECT_EQ(cycle.write->frame.id, hw::kControlPrefixId);
  cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kBaseNonzero);
  EXPECT_EQ(cycle.write->frame.id, hw::kControlPrefixId);
  EXPECT_FALSE(cycle.session_fault_latched);
}

TEST(CanOwnerSendSession, NavigationTractionStartsAfterH0WithoutStationaryAlignmentWait)
{
  SessionHarness harness;
  harness.finish_handoff_parking(hw::ControlAuthority::kNavigation);
  const hw::IntentEnvelope intent{
    hw::IntentSource::kNavigation, 1U, 1U,
    hw::BaseMotionIntent{0.10, 0.05}};
  ASSERT_EQ(harness.session_->submit(intent), hw::SubmitResult::kAccepted);

  auto cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.encoded_base_motion.has_value());
  ASSERT_TRUE(cycle.encoded_base_motion->steering_target_raw.has_value());
  const auto target_raw = *cycle.encoded_base_motion->steering_target_raw;
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kSteeringTarget);
  EXPECT_EQ(cycle.write->frame.id, hw::kSteeringTargetId);

  harness.clock_->set(hw::MonotonicTime{} + 12ms);
  cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kSteeringTarget);
  EXPECT_EQ(cycle.write->frame.id, hw::kControlPrefixId);
  ASSERT_TRUE(cycle.steering_target_completion.has_value());

  // 普通Nav2遵循连续曲率模型：完整H0之后即可低速牵引，行驶中持续调舵。
  // ±1°静止等待只属于Pivot，不能让Nav2在原地耗尽progress allowance。
  cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kBaseNonzero);
  EXPECT_EQ(cycle.write->bus, hw::CanBusRole::kDriveLift);
  EXPECT_EQ(cycle.write->frame.id, hw::kControlPrefixId);
  EXPECT_NE(target_raw, 55442);
  EXPECT_FALSE(cycle.session_fault_latched);
}

TEST(CanOwnerSendSession, DockingPivotCompletesH0BeforeLegacyDirectionH2Group)
{
  SessionHarness harness;
  harness.finish_handoff_parking(hw::ControlAuthority::kDocking);
  const hw::IntentEnvelope intent{
    hw::IntentSource::kDocking, 1U, 1U,
    // 旧现场证据为右打满(-90度)+H2前进，对应车体负yaw旋转。
    hw::DockingPivotIntent{-1.5707963267948966, -0.04 / 0.875911}};
  ASSERT_EQ(harness.session_->submit(intent), hw::SubmitResult::kAccepted);

  auto cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.encoded_docking_pivot.has_value());
  ASSERT_EQ(
    cycle.encoded_docking_pivot->status, hw::CommandEncodingStatus::kEncoded);
  EXPECT_EQ(cycle.encoded_docking_pivot->drive_action, hw::DriveLiftAction::kForward);
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kSteeringTarget);
  EXPECT_EQ(cycle.write->bus, hw::CanBusRole::kSteering);
  EXPECT_EQ(cycle.write->frame.id, hw::kSteeringTargetId);

  harness.clock_->set(hw::MonotonicTime{} + 12ms);
  cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->frame.id, hw::kControlPrefixId);
  ASSERT_TRUE(cycle.steering_target_completion.has_value());

  // Pivot也必须等到实测舵角到达-90°，不能边打轮边开始牵引。
  ASSERT_TRUE(harness.session_->observe_steering_feedback(-3675578));

  cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kBaseNonzero);
  EXPECT_EQ(cycle.write->bus, hw::CanBusRole::kDriveLift);
  EXPECT_EQ(cycle.write->frame.id, hw::kControlPrefixId);

  harness.clock_->set(hw::MonotonicTime{} + 15ms);
  cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->frame.id, hw::kLiftCommandId);

  harness.clock_->set(hw::MonotonicTime{} + 18ms);
  cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->frame.id, hw::kDriveCommandId);
  EXPECT_EQ(cycle.write->frame.data[2], 0x47U);
  EXPECT_GT(cycle.write->frame.data[0], 0U);
  EXPECT_FALSE(cycle.session_fault_latched);
  EXPECT_FALSE(cycle.process_should_exit);
}

TEST(CanOwnerSendSession, SteeringPreparationKeepsH2OnParkingHeartbeat)
{
  SessionHarness harness;
  harness.finish_handoff_parking(hw::ControlAuthority::kDocking);
  const hw::IntentEnvelope intent{
    hw::IntentSource::kDocking, 1U, 1U,
    hw::SteeringPreparationIntent{0.5}};
  ASSERT_EQ(harness.session_->submit(intent), hw::SubmitResult::kAccepted);

  auto cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.encoded_steering_preparation.has_value());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kSteeringTarget);
  EXPECT_EQ(cycle.write->frame.id, hw::kSteeringTargetId);

  harness.clock_->set(hw::MonotonicTime{} + 12ms);
  cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kSteeringTarget);
  EXPECT_EQ(cycle.write->frame.id, hw::kControlPrefixId);

  harness.clock_->set(hw::MonotonicTime{} + 60ms);
  cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kParking);
  EXPECT_EQ(cycle.write->bus, hw::CanBusRole::kDriveLift);
  EXPECT_EQ(cycle.write->frame.id, hw::kControlPrefixId);
  EXPECT_FALSE(cycle.session_fault_latched);
}

TEST(CanOwnerSendSession, Nav2RefreshFinishesAppliedH0WithItsBoundH2Group)
{
  SessionHarness harness;
  harness.finish_handoff_parking(hw::ControlAuthority::kNavigation);
  const hw::IntentEnvelope first{
    hw::IntentSource::kNavigation, 1U, 1U,
    hw::BaseMotionIntent{0.10, 0.0}};
  ASSERT_EQ(harness.session_->submit(first), hw::SubmitResult::kAccepted);
  auto cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  ASSERT_EQ(cycle.write->frame.id, hw::kSteeringTargetId);

  harness.clock_->set(hw::MonotonicTime{} + 10ms);
  const hw::IntentEnvelope newer{
    hw::IntentSource::kNavigation, 1U, 2U,
    hw::BaseMotionIntent{0.10, 0.05}};
  ASSERT_EQ(harness.session_->submit(newer), hw::SubmitResult::kAccepted);
  cycle = harness.session_->run_once(gates(), admission());
  EXPECT_FALSE(cycle.write.has_value());
  EXPECT_FALSE(cycle.session_fault_latched);

  harness.clock_->set(hw::MonotonicTime{} + 12ms);
  cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kSteeringTarget);
  EXPECT_EQ(cycle.write->frame.id, hw::kControlPrefixId);
  ASSERT_TRUE(cycle.steering_target_completion.has_value());
  EXPECT_EQ(cycle.steering_target_completion->identity.sequence, 1U);

  cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kBaseNonzero);
  EXPECT_EQ(cycle.write->frame.id, hw::kControlPrefixId);
  harness.clock_->set(hw::MonotonicTime{} + 15ms);
  cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kBaseNonzero);
  EXPECT_EQ(cycle.write->frame.id, hw::kLiftCommandId);
  harness.clock_->set(hw::MonotonicTime{} + 18ms);
  cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kBaseNonzero);
  EXPECT_EQ(cycle.write->frame.id, hw::kDriveCommandId);
  ASSERT_TRUE(cycle.drive_lift_completion.has_value());
  EXPECT_EQ(cycle.drive_lift_completion->identity.sequence, 1U);
  EXPECT_EQ(
    cycle.drive_lift_completion->outcome,
    hw::DriveLiftGroupOutcome::kSucceeded);

  // H0和H2仍属于旧sequence 1；完成后才采用缓存的sequence 2。
  harness.clock_->set(hw::MonotonicTime{} + 69ms);
  cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kSteeringTarget);
  EXPECT_EQ(cycle.write->frame.id, hw::kSteeringTargetId);
  EXPECT_FALSE(cycle.session_fault_latched);
}

TEST(CanOwnerSendSession, DockingRefreshFinishesAppliedH0WithItsBoundH2Group)
{
  SessionHarness harness;
  harness.finish_handoff_parking(hw::ControlAuthority::kDocking);
  const hw::IntentEnvelope first{
    hw::IntentSource::kDocking, 1U, 1U,
    hw::BaseMotionIntent{0.04, 0.0}};
  ASSERT_EQ(harness.session_->submit(first), hw::SubmitResult::kAccepted);
  auto cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  ASSERT_EQ(cycle.write->frame.id, hw::kSteeringTargetId);

  harness.clock_->set(hw::MonotonicTime{} + 10ms);
  const hw::IntentEnvelope newer{
    hw::IntentSource::kDocking, 1U, 2U,
    hw::BaseMotionIntent{0.04, 0.01}};
  ASSERT_EQ(harness.session_->submit(newer), hw::SubmitResult::kAccepted);
  cycle = harness.session_->run_once(gates(), admission());
  EXPECT_FALSE(cycle.write.has_value());

  harness.clock_->set(hw::MonotonicTime{} + 12ms);
  cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->frame.id, hw::kControlPrefixId);
  ASSERT_TRUE(cycle.steering_target_completion.has_value());
  EXPECT_EQ(cycle.steering_target_completion->identity.sequence, 1U);

  cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kBaseNonzero);
  EXPECT_EQ(cycle.write->frame.id, hw::kControlPrefixId);
  harness.clock_->set(hw::MonotonicTime{} + 15ms);
  cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->frame.id, hw::kLiftCommandId);
  harness.clock_->set(hw::MonotonicTime{} + 18ms);
  cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->frame.id, hw::kDriveCommandId);
  ASSERT_TRUE(cycle.drive_lift_completion.has_value());
  EXPECT_EQ(cycle.drive_lift_completion->identity.sequence, 1U);
  EXPECT_FALSE(cycle.session_fault_latched);

  // 旧sequence完成不可拆分H0/H2后，下个60 ms周期才采用缓存的新sequence。
  harness.clock_->set(hw::MonotonicTime{} + 69ms);
  cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kSteeringTarget);
  EXPECT_EQ(cycle.write->frame.id, hw::kSteeringTargetId);
  EXPECT_FALSE(cycle.session_fault_latched);
}

TEST(CanOwnerSendSession, IndependentLegacyPeriodsKeepH2ContinuousUnderChangingSteering)
{
  for (const auto authority : {hw::ControlAuthority::kNavigation, hw::ControlAuthority::kDocking}) {
    auto session_config = config();
    session_config.owner.parking.steering_period = 100ms;
    session_config.steering_target.group_period = 100ms;
    SessionHarness harness(session_config);
    harness.finish_handoff_parking(authority);
    const auto source = authority == hw::ControlAuthority::kNavigation ?
      hw::IntentSource::kNavigation : hw::IntentSource::kDocking;
    std::vector<int> h0;
    std::vector<int> h2;
    std::uint64_t sequence = 0U;
    int next_intent_ms = 12;
    for (int ms = 12; ms <= 912; ms += 3) {
      harness.clock_->set(hw::MonotonicTime{} + std::chrono::milliseconds(ms));
      if (ms >= next_intent_ms) {
        ASSERT_EQ(harness.session_->submit({source, 1U, ++sequence,
          hw::BaseMotionIntent{-0.08, sequence % 2U == 0U ? 0.01 : -0.01}}),
          hw::SubmitResult::kAccepted);
        next_intent_ms += 50;
      }
      const auto cycle = harness.session_->run_once(gates(), admission());
      ASSERT_FALSE(cycle.session_fault_latched) << ms;
      if (!cycle.write.has_value()) {continue;}
      if (cycle.write->kind == hw::OwnerSessionWriteKind::kSteeringTarget &&
        cycle.write->frame.id == hw::kSteeringTargetId)
      {
        h0.push_back(ms);
      }
      if (cycle.write->kind == hw::OwnerSessionWriteKind::kBaseNonzero &&
        cycle.write->frame.id == hw::kDriveCommandId)
      {
        EXPECT_EQ(cycle.write->frame.data[2], 0x87U);
        h2.push_back(ms);
      }
    }
    ASSERT_GE(h0.size(), 7U);
    ASSERT_GE(h2.size(), 12U);
    for (std::size_t index = 1; index < h0.size(); ++index) {
      EXPECT_GE(h0[index] - h0[index - 1], 100);
      EXPECT_LE(h0[index] - h0[index - 1], 120);
    }
    for (std::size_t index = 1; index < h2.size(); ++index) {
      EXPECT_LE(h2[index] - h2[index - 1], 75);
    }
  }
}

TEST(CanOwnerSendSession, Nav2TenHertzRefreshKeepsSixtyMillisecondH0H2Groups)
{
  SessionHarness harness;
  harness.finish_handoff_parking(hw::ControlAuthority::kNavigation);

  std::vector<std::chrono::milliseconds> steering_target_times;
  std::vector<std::chrono::milliseconds> drive_action_times;
  std::uint64_t sequence = 0U;
  constexpr std::int64_t start_ms = 12;
  auto next_intent_at_ms = start_ms;
  for (std::int64_t elapsed_ms = start_ms;
    elapsed_ms <= start_ms + 300; elapsed_ms += 3)
  {
    harness.clock_->set(hw::MonotonicTime{} + std::chrono::milliseconds(elapsed_ms));
    if (elapsed_ms >= next_intent_at_ms) {
      const hw::IntentEnvelope intent{
        hw::IntentSource::kNavigation, 1U, ++sequence,
        hw::BaseMotionIntent{0.10, sequence % 2U == 0U ? -0.02 : 0.02}};
      ASSERT_EQ(harness.session_->submit(intent), hw::SubmitResult::kAccepted);
      next_intent_at_ms += 100;
    }

    const auto cycle = harness.session_->run_once(gates(), admission());
    ASSERT_FALSE(cycle.session_fault_latched) << "时刻=" << elapsed_ms << "ms";
    if (cycle.encoded_base_motion.has_value() &&
      cycle.encoded_base_motion->steering_target_raw.has_value())
    {
      // 模拟执行器在下一周期回报本次目标；测试关注连续刷新时的60 ms节拍。
      ASSERT_TRUE(harness.session_->observe_steering_feedback(
          *cycle.encoded_base_motion->steering_target_raw));
    }
    if (!cycle.write.has_value()) {
      continue;
    }
    if (cycle.write->kind == hw::OwnerSessionWriteKind::kSteeringTarget &&
      cycle.write->frame.id == hw::kSteeringTargetId)
    {
      steering_target_times.emplace_back(elapsed_ms);
    }
    if (cycle.write->kind == hw::OwnerSessionWriteKind::kBaseNonzero &&
      cycle.write->frame.id == hw::kDriveCommandId)
    {
      drive_action_times.emplace_back(elapsed_ms);
    }
  }

  ASSERT_GE(steering_target_times.size(), 5U);
  ASSERT_GE(drive_action_times.size(), 4U);
  for (std::size_t index = 1U; index < steering_target_times.size(); ++index) {
    EXPECT_LE(steering_target_times[index] - steering_target_times[index - 1U], 63ms);
  }
  for (std::size_t index = 1U; index < drive_action_times.size(); ++index) {
    EXPECT_LE(drive_action_times[index] - drive_action_times[index - 1U], 63ms);
  }
}

TEST(CanOwnerSendSession, PivotTwentyHertzRefreshKeepsSixtyMillisecondH2Groups)
{
  SessionHarness harness;
  harness.finish_handoff_parking(hw::ControlAuthority::kDocking);

  std::vector<std::chrono::milliseconds> drive_action_times;
  std::uint64_t sequence = 0U;
  constexpr std::int64_t start_ms = 12;
  auto next_intent_at_ms = start_ms;
  for (std::int64_t elapsed_ms = start_ms;
    elapsed_ms <= start_ms + 360; elapsed_ms += 3)
  {
    harness.clock_->set(hw::MonotonicTime{} + std::chrono::milliseconds(elapsed_ms));
    if (elapsed_ms >= next_intent_at_ms) {
      const hw::IntentEnvelope intent{
        hw::IntentSource::kDocking, 1U, ++sequence,
        hw::DockingPivotIntent{-1.5707963267948966, -0.04 / 0.875911}};
      ASSERT_EQ(harness.session_->submit(intent), hw::SubmitResult::kAccepted);
      next_intent_at_ms += 50;
    }
    ASSERT_TRUE(harness.session_->observe_steering_feedback(-3675578));

    const auto cycle = harness.session_->run_once(gates(), admission());
    ASSERT_FALSE(cycle.session_fault_latched) << "时刻=" << elapsed_ms << "ms";
    if (cycle.write.has_value() &&
      cycle.write->kind == hw::OwnerSessionWriteKind::kBaseNonzero &&
      cycle.write->frame.id == hw::kDriveCommandId)
    {
      drive_action_times.emplace_back(elapsed_ms);
    }
  }

  ASSERT_GE(drive_action_times.size(), 5U);
  for (std::size_t index = 1U; index < drive_action_times.size(); ++index) {
    EXPECT_LE(drive_action_times[index] - drive_action_times[index - 1U], 63ms);
  }
}

TEST(CanOwnerSendSession, ZeroBaseIntentForcesContinuousParkingWithoutFault)
{
  SessionHarness harness;
  harness.finish_handoff_parking(hw::ControlAuthority::kNavigation);
  const hw::IntentEnvelope intent{
    hw::IntentSource::kNavigation, 1U, 1U,
    hw::BaseMotionIntent{0.0, 0.0}};
  ASSERT_EQ(harness.session_->submit(intent), hw::SubmitResult::kAccepted);

  auto cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.encoded_base_motion.has_value());
  EXPECT_EQ(
    cycle.encoded_base_motion->status,
    hw::CommandEncodingStatus::kParkRequested);
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kParking);
  EXPECT_EQ(cycle.write->bus, hw::CanBusRole::kDriveLift);
  EXPECT_EQ(cycle.write->frame.id, hw::kControlPrefixId);
  EXPECT_FALSE(cycle.session_fault_latched);
  EXPECT_FALSE(cycle.process_should_exit);
}

TEST(CanOwnerSendSession, H0TargetFailureHoldsAndNeverReplaysMotion)
{
  SessionHarness harness;
  harness.finish_handoff_parking(hw::ControlAuthority::kNavigation);
  harness.transport_->fail_on_write_index = 5U;
  const hw::IntentEnvelope intent{
    hw::IntentSource::kNavigation, 1U, 1U,
    hw::BaseMotionIntent{0.10, 0.0}};
  ASSERT_EQ(harness.session_->submit(intent), hw::SubmitResult::kAccepted);

  auto cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kSteeringTarget);
  EXPECT_FALSE(cycle.write->transport_success);
  EXPECT_TRUE(cycle.write->receipt_accepted);
  ASSERT_TRUE(cycle.steering_target_completion.has_value());
  EXPECT_EQ(
    cycle.steering_target_completion->outcome,
    hw::SteeringTargetOutcome::kSendFailed);
  EXPECT_FALSE(cycle.session_fault_latched);

  harness.clock_->set(hw::MonotonicTime{} + 10ms);
  cycle = harness.session_->run_once(gates(), admission());
  EXPECT_NE(cycle.owner.health.persistent_reasons & hw::kSteeringSendFailure, 0U);
  EXPECT_EQ(cycle.owner.arbitration.kind, hw::DecisionKind::kPark);
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kParking);
  EXPECT_FALSE(cycle.process_should_exit);
  for (std::size_t index = 5U; index < harness.transport_->writes.size(); ++index) {
    EXPECT_NE(harness.transport_->writes[index].frame.id, hw::kDriveCommandId);
  }
}

TEST(CanOwnerSendSession, GateLossAfterH0TargetParksAndCanResumeWithoutH2Action)
{
  SessionHarness harness;
  harness.finish_handoff_parking(hw::ControlAuthority::kNavigation);
  const hw::IntentEnvelope intent{
    hw::IntentSource::kNavigation, 1U, 1U,
    hw::BaseMotionIntent{0.10, 0.0}};
  ASSERT_EQ(harness.session_->submit(intent), hw::SubmitResult::kAccepted);
  auto cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  ASSERT_EQ(cycle.write->frame.id, hw::kSteeringTargetId);

  auto held = gates();
  held.safety_permit_fresh = false;
  harness.clock_->set(hw::MonotonicTime{} + 10ms);
  cycle = harness.session_->run_once(held, admission());
  ASSERT_TRUE(cycle.steering_target_completion.has_value());
  EXPECT_EQ(
    cycle.steering_target_completion->outcome,
    hw::SteeringTargetOutcome::kAbortedAfterTarget);
  EXPECT_FALSE(cycle.session_fault_latched);
  EXPECT_EQ(cycle.owner.arbitration.kind, hw::DecisionKind::kPark);
  EXPECT_FALSE(cycle.process_should_exit);
  for (std::size_t index = 5U; index < harness.transport_->writes.size(); ++index) {
    EXPECT_NE(harness.transport_->writes[index].frame.id, hw::kDriveCommandId);
  }

  // 先完成门禁撤销时已经开始的H2停车组；它只能包含零动作。
  for (const auto held_at : {13ms, 16ms}) {
    harness.clock_->set(hw::MonotonicTime{} + held_at);
    cycle = harness.session_->run_once(held, admission());
    ASSERT_TRUE(cycle.write.has_value());
    EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kParking);
  }

  // H2始终未执行牵引；门禁恢复后从新的完整H0组重新开始，不重放半组字节。
  harness.clock_->set(hw::MonotonicTime{} + 69ms);
  const hw::IntentEnvelope resumed_intent{
    hw::IntentSource::kNavigation, 1U, 2U,
    hw::BaseMotionIntent{0.10, 0.0}};
  ASSERT_EQ(
    harness.session_->submit(resumed_intent), hw::SubmitResult::kAccepted);
  harness.clock_->set(hw::MonotonicTime{} + 70ms);
  cycle = harness.session_->run_once(gates(), admission());
  EXPECT_EQ(cycle.owner.arbitration.kind, hw::DecisionKind::kPark);
  EXPECT_FALSE(cycle.session_fault_latched);

  // 门禁边沿会主动丢弃边沿前的意图；模拟Nav2下一帧刷新后才重新准入。
  harness.clock_->set(hw::MonotonicTime{} + 71ms);
  const hw::IntentEnvelope after_transition{
    hw::IntentSource::kNavigation, 1U, 3U,
    hw::BaseMotionIntent{0.10, 0.0}};
  ASSERT_EQ(
    harness.session_->submit(after_transition), hw::SubmitResult::kAccepted);
  bool resumed = false;
  for (const auto resumed_at : {
      73ms, 76ms, 79ms, 82ms, 85ms, 88ms, 91ms})
  {
    harness.clock_->set(hw::MonotonicTime{} + resumed_at);
    cycle = harness.session_->run_once(gates(), admission());
    EXPECT_FALSE(cycle.session_fault_latched);
    EXPECT_EQ(cycle.owner.arbitration.kind, hw::DecisionKind::kBaseMotion)
      << "恢复时刻=" << resumed_at.count() << "ms";
    // 门禁恢复边沿可能已经启动一个完整H0停车组；先把该组收尾，再让新的
    // 牵引意图占用H0，避免把停车目标帧和运动保活帧拼成同一组。
    if (!cycle.owner.motion_intent_eligible) {
      ASSERT_TRUE(cycle.write.has_value());
      EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kParking);
      continue;
    }
    if (!cycle.write.has_value()) {
      continue;
    }
    if (cycle.write->kind == hw::OwnerSessionWriteKind::kSteeringTarget) {
      EXPECT_EQ(cycle.write->frame.id, hw::kSteeringTargetId);
      resumed = true;
      break;
    }
    EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kParking);
  }
  EXPECT_TRUE(resumed);
}

TEST(CanOwnerSendSession, H2BaseFailureHoldsAndNeverReplaysTheGroup)
{
  SessionHarness harness;
  harness.finish_handoff_parking(hw::ControlAuthority::kNavigation);
  const hw::IntentEnvelope intent{
    hw::IntentSource::kNavigation, 1U, 1U,
    hw::BaseMotionIntent{0.10, 0.0}};
  ASSERT_EQ(harness.session_->submit(intent), hw::SubmitResult::kAccepted);
  static_cast<void>(harness.session_->run_once(gates(), admission()));
  harness.clock_->set(hw::MonotonicTime{} + 12ms);
  static_cast<void>(harness.session_->run_once(gates(), admission()));
  static_cast<void>(harness.session_->run_once(gates(), admission()));
  harness.clock_->set(hw::MonotonicTime{} + 15ms);
  static_cast<void>(harness.session_->run_once(gates(), admission()));

  harness.transport_->fail_on_write_index = 9U;
  harness.clock_->set(hw::MonotonicTime{} + 18ms);
  auto cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kBaseNonzero);
  EXPECT_EQ(cycle.write->frame.id, hw::kDriveCommandId);
  EXPECT_FALSE(cycle.write->transport_success);
  EXPECT_TRUE(cycle.write->receipt_accepted);
  ASSERT_TRUE(cycle.drive_lift_completion.has_value());
  EXPECT_EQ(
    cycle.drive_lift_completion->outcome,
    hw::DriveLiftGroupOutcome::kSendFailed);
  EXPECT_FALSE(cycle.session_fault_latched);

  harness.clock_->set(hw::MonotonicTime{} + 19ms);
  cycle = harness.session_->run_once(gates(), admission());
  EXPECT_NE(cycle.owner.health.persistent_reasons & hw::kDriveSendFailure, 0U);
  EXPECT_EQ(cycle.owner.arbitration.kind, hw::DecisionKind::kPark);
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kParking);
  EXPECT_FALSE(cycle.process_should_exit);
  const auto writes_after_hold = harness.transport_->writes.size();
  harness.clock_->set(hw::MonotonicTime{} + 20ms);
  static_cast<void>(harness.session_->run_once(gates(), admission()));
  for (std::size_t index = writes_after_hold; index < harness.transport_->writes.size(); ++index) {
    if (harness.transport_->writes[index].frame.id == hw::kDriveCommandId) {
      EXPECT_EQ(harness.transport_->writes[index].frame.data[2], 0x13U);
    }
  }
}

TEST(CanOwnerSendSession, RoutesReceivedHeightBeforeForkPolicyEvaluation)
{
  SessionHarness harness;
  harness.make_ready();
  ASSERT_TRUE(
    harness.session_->set_authority(
      hw::ControlAuthority::kForkHeight, 7U));
  static_cast<void>(harness.session_->run_once(gates(), admission()));

  const hw::IntentEnvelope intent{
    hw::IntentSource::kForkHeight, 7U, 1U,
    hw::ForkHeightIntent{0.200, 0.005}};
  ASSERT_EQ(harness.session_->submit(intent), hw::SubmitResult::kAccepted);
  harness.transport_->steering_receives.push_back(
    data(
      hw::CanBusRole::kSteering,
      hw::make_frame(hw::kForkHeightPdoId, {0x0E, 0x4E, 0, 0, 0, 0})));

  const auto cycle = harness.session_->run_once(gates(), admission());
  ASSERT_EQ(cycle.receive_count, 2U);
  EXPECT_EQ(cycle.receives[0].polled_bus, hw::CanBusRole::kSteering);
  ASSERT_TRUE(cycle.receives[0].route_status.has_value());
  EXPECT_EQ(
    *cycle.receives[0].route_status,
    hw::FeedbackRouteStatus::kAccepted);
  ASSERT_TRUE(cycle.receives[0].fork_height_accepted.has_value());
  EXPECT_TRUE(*cycle.receives[0].fork_height_accepted);
  ASSERT_TRUE(cycle.feedback.fork_height.has_value());
  EXPECT_NEAR(cycle.feedback.fork_height->height_m, 0.096, 1.0e-9);
  ASSERT_TRUE(cycle.fork_request.has_value());
  EXPECT_EQ(*cycle.fork_request, hw::ForkHeightRequestResult::kAccepted);
  EXPECT_EQ(cycle.fork_height.action, hw::DriveLiftAction::kLiftUp);
  EXPECT_FALSE(cycle.session_fault_latched);
}

TEST(CanOwnerSendSession, SustainedLiftKeepsPumpGroupsContinuousAcrossHeartbeatPhases)
{
  // A stalled encoder must not silently stop pump heartbeats before the
  // reviewed motion timeout. Exercise several owner callback schedules while
  // the task refreshes its intent every 100 ms and H0 holds steering.
  for (const int callback_ms : {3, 6, 12}) {
    SCOPED_TRACE(callback_ms);
    auto session_config = config();
    session_config.owner.parking.steering_period = 100ms;
    session_config.steering_target.group_period = 100ms;
    SessionHarness harness(session_config);
    harness.start_fork_group(0.184);
    std::uint64_t feedback_revision = 1U;
    std::uint64_t sequence = 1U;
    int next_intent_ms = 100;
    int previous_pump_ms = 0;
    int pump_count = 0;
    for (int ms = 9 + callback_ms; ms <= 2000; ms += callback_ms) {
      harness.clock_->set(hw::MonotonicTime{} + std::chrono::milliseconds(ms));
      ASSERT_TRUE(harness.session_->observe_fork_height(0.184, ++feedback_revision));
      if (ms >= next_intent_ms) {
        ASSERT_EQ(harness.session_->submit({hw::IntentSource::kForkHeight,
          1U, ++sequence, hw::ForkHeightIntent{0.200, 0.005}}),
          hw::SubmitResult::kAccepted);
        next_intent_ms += 100;
      }
      const auto cycle = harness.session_->run_once(gates(), admission());
      ASSERT_FALSE(cycle.session_fault_latched);
      ASSERT_FALSE(cycle.fork_height.physical_review_required);
      if (cycle.write.has_value() && cycle.write->bus == hw::CanBusRole::kDriveLift &&
        cycle.write->frame.id == hw::kLiftCommandId)
      {
        EXPECT_EQ(cycle.write->frame.data[0], 32U);
        if (previous_pump_ms != 0) {
          // The 100 ms H0 and 60 ms H2 groups share one write per callback.
          // Six callback slots cover their maximum frame scheduling delay.
          EXPECT_LE(ms - previous_pump_ms, 60 + 6 * callback_ms);
        }
        previous_pump_ms = ms;
        ++pump_count;
      }
    }
    EXPECT_GT(pump_count, 10);
    EXPECT_GT(previous_pump_ms, 1900);
  }
}

TEST(CanOwnerSendSession, BusOffReceiveEntersPersistentParkWithoutExit)
{
  SessionHarness harness;
  harness.make_ready();
  harness.transport_->drive_lift_receives.push_back(
    bus_off(hw::CanBusRole::kDriveLift));

  const auto cycle = harness.session_->run_once(gates(), admission());
  ASSERT_EQ(cycle.receive_count, 2U);
  EXPECT_EQ(
    cycle.receives[1].kind, hw::TransportReceiveKind::kError);
  EXPECT_TRUE(cycle.receives[1].bus_off);
  EXPECT_NE(cycle.owner.health.persistent_reasons & hw::kDriveBusOff, 0U);
  EXPECT_EQ(cycle.owner.arbitration.kind, hw::DecisionKind::kPark);
  EXPECT_FALSE(cycle.session_fault_latched);
  EXPECT_FALSE(cycle.process_should_exit);
}

TEST(CanOwnerSendSession, NonTerminalOrdinaryBusErrorRemainsDiagnosticOnly)
{
  SessionHarness harness;
  harness.make_ready();
  harness.transport_->steering_receives.push_back(
    ordinary_bus_error(hw::CanBusRole::kSteering));

  const auto cycle = harness.session_->run_once(gates(), admission());
  ASSERT_EQ(cycle.receive_count, 2U);
  EXPECT_EQ(cycle.receives[0].kind, hw::TransportReceiveKind::kError);
  EXPECT_FALSE(cycle.receives[0].bus_off);
  EXPECT_FALSE(cycle.session_fault_latched);
  EXPECT_EQ(cycle.owner.health.persistent_reasons, 0U);
  EXPECT_FALSE(cycle.process_should_exit);
}

TEST(CanOwnerSendSession, ContradictoryReceiveFailsClosedWithoutExit)
{
  SessionHarness harness;
  harness.make_ready();
  auto contradictory = data(
    hw::CanBusRole::kDriveLift,
    hw::make_frame(hw::kSteeringFeedbackId, {0, 0, 0, 0, 0, 0, 0}));
  harness.transport_->steering_receives.push_back(contradictory);

  const auto cycle = harness.session_->run_once(gates(), admission());
  ASSERT_EQ(cycle.receive_count, 2U);
  EXPECT_EQ(cycle.receives[0].polled_bus, hw::CanBusRole::kSteering);
  EXPECT_EQ(cycle.receives[0].returned_bus, hw::CanBusRole::kDriveLift);
  EXPECT_TRUE(cycle.session_fault_latched);
  EXPECT_EQ(cycle.owner.arbitration.kind, hw::DecisionKind::kPark);
  EXPECT_FALSE(cycle.process_should_exit);
}

TEST(CanOwnerSendSession, ReceiveFloodCannotStarveOrMultiplyWrites)
{
  SessionHarness harness;
  harness.make_ready();
  for (std::size_t index = 0U; index < 2U; ++index) {
    harness.transport_->steering_receives.push_back(
      data(
        hw::CanBusRole::kSteering,
        hw::make_frame(hw::kControlPrefixId, {})));
    harness.transport_->drive_lift_receives.push_back(
      data(
        hw::CanBusRole::kDriveLift,
        hw::make_frame(0x321, {1, 2, 3})));
  }

  auto cycle = harness.session_->run_once(gates(), admission());
  EXPECT_EQ(cycle.receive_count, 2U);
  EXPECT_EQ(harness.transport_->receive_calls, 2U);
  EXPECT_EQ(harness.transport_->steering_receives.size(), 1U);
  EXPECT_EQ(harness.transport_->drive_lift_receives.size(), 1U);
  EXPECT_LE(harness.transport_->writes.size(), 1U);
  EXPECT_FALSE(cycle.session_fault_latched);

  const auto writes_before = harness.transport_->writes.size();
  cycle = harness.session_->run_once(gates(), admission());
  EXPECT_EQ(cycle.receive_count, 2U);
  EXPECT_EQ(harness.transport_->receive_calls, 4U);
  EXPECT_TRUE(harness.transport_->steering_receives.empty());
  EXPECT_TRUE(harness.transport_->drive_lift_receives.empty());
  EXPECT_LE(harness.transport_->writes.size() - writes_before, 1U);
  EXPECT_FALSE(cycle.session_fault_latched);
}

TEST(CanOwnerSendSession, SettlingForcesOneImmediateCompleteParkingGroup)
{
  SessionHarness harness;
  harness.start_fork_group();

  harness.clock_->set(hw::MonotonicTime{} + 12ms);
  auto cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  ASSERT_EQ(cycle.write->frame.id, hw::kLiftCommandId);
  harness.clock_->set(hw::MonotonicTime{} + 15ms);
  cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  ASSERT_EQ(cycle.write->frame.id, hw::kDriveCommandId);
  ASSERT_TRUE(cycle.drive_lift_completion.has_value());

  harness.clock_->set(hw::MonotonicTime{} + 16ms);
  ASSERT_TRUE(harness.session_->observe_fork_height(0.200, 2U));
  cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kParking);
  EXPECT_EQ(cycle.write->bus, hw::CanBusRole::kDriveLift);
  EXPECT_EQ(cycle.write->frame.id, hw::kControlPrefixId);
  EXPECT_EQ(cycle.fork_height.action, hw::DriveLiftAction::kStop);

  // PARK占用总线时隙不等于撤销升降目标，上层应检查精确请求回执。
  EXPECT_FALSE(cycle.owner.motion_intent_eligible);
  ASSERT_TRUE(cycle.fork_request.has_value());
  EXPECT_EQ(*cycle.fork_request, hw::ForkHeightRequestResult::kIdempotent);
  EXPECT_EQ(cycle.fork_height.state, hw::ForkHeightState::kSettling);

  // Stop is a transition, not a level-triggered reset: the next frames must
  // advance at the configured 3 ms gap instead of repeating the prefix.
  harness.clock_->set(hw::MonotonicTime{} + 17ms);
  cycle = harness.session_->run_once(gates(), admission());
  EXPECT_FALSE(cycle.write.has_value());

  harness.clock_->set(hw::MonotonicTime{} + 19ms);
  cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->frame.id, hw::kLiftCommandId);
  EXPECT_EQ(cycle.write->frame.data[0], 0U);

  harness.clock_->set(hw::MonotonicTime{} + 22ms);
  cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->frame.id, hw::kDriveCommandId);
  EXPECT_EQ(cycle.write->frame.data[2], 0x13U);
  EXPECT_FALSE(cycle.process_should_exit);
}

TEST(CanOwnerSendSession, TargetArrivalAtEveryLiftFramePhaseStopsAndSettles)
{
  // Real field failure: target feedback arrived after lift-up frame 1 but
  // before frame 2 (zero traction). Sweep both directions and all boundaries;
  // no phase may repump after reaching the target or turn success into a fault.
  for (const double initial_height : {0.190, 0.210}) {
    for (int target_ms = 10; target_ms <= 16; ++target_ms) {
      SCOPED_TRACE(initial_height);
      SCOPED_TRACE(target_ms);
      SessionHarness harness;
      harness.start_fork_group(initial_height);
      std::uint64_t feedback_revision = 1U;
      std::uint64_t sequence = 1U;
      int first_pump_stop_ms = 0;
      hw::CanOwnerSendCycleResult cycle;
      for (int ms = 10; ms <= 600; ++ms) {
        harness.clock_->set(hw::MonotonicTime{} + std::chrono::milliseconds(ms));
        if (ms == target_ms || ms % 100 == 0) {
          ASSERT_TRUE(harness.session_->observe_fork_height(0.200, ++feedback_revision));
        }
        if (ms % 100 == 0) {
          ASSERT_EQ(harness.session_->submit({hw::IntentSource::kForkHeight,
            1U, ++sequence, hw::ForkHeightIntent{0.200, 0.005}}),
            hw::SubmitResult::kAccepted);
        }
        cycle = harness.session_->run_once(gates(), admission());
        ASSERT_FALSE(cycle.session_fault_latched);
        ASSERT_FALSE(cycle.fork_height.physical_review_required);
        if (ms >= target_ms && cycle.write.has_value()) {
          if (cycle.write->frame.id == hw::kLiftCommandId) {
            EXPECT_EQ(cycle.write->frame.data[0], 0U);
            if (first_pump_stop_ms == 0) {
              first_pump_stop_ms = ms;
            }
          }
          if (cycle.write->frame.id == hw::kDriveCommandId) {
            EXPECT_EQ(cycle.write->frame.data[2], 0x13U);
          }
        }
      }
      EXPECT_EQ(cycle.fork_height.state, hw::ForkHeightState::kSucceeded);
      EXPECT_GT(first_pump_stop_ms, 0);
      EXPECT_LE(first_pump_stop_ms, target_ms + 9);
      EXPECT_FALSE(cycle.process_should_exit);
    }
  }
}

TEST(CanOwnerSendSession, SteeringHeartbeatCannotAbortSettlingLiftStopTail)
{
  SessionHarness harness;
  harness.start_fork_group();
  harness.clock_->set(hw::MonotonicTime{} + 12ms);
  auto cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  ASSERT_EQ(cycle.write->frame.id, hw::kLiftCommandId);

  // H0 becomes due while H2 has only its zero-traction tail left. A bus-slot
  // reservation must delay that tail without cancelling the absolute-height
  // operation. The target feedback is still fresh throughout the preemption.
  harness.clock_->set(hw::MonotonicTime{} + 66ms);
  ASSERT_TRUE(harness.session_->observe_fork_height(0.200, 2U));
  cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->bus, hw::CanBusRole::kSteering);
  EXPECT_FALSE(cycle.owner.motion_intent_eligible);
  EXPECT_FALSE(cycle.drive_lift_completion.has_value());
  EXPECT_EQ(cycle.fork_height.state, hw::ForkHeightState::kSettling);
  EXPECT_FALSE(cycle.fork_height.physical_review_required);

  harness.clock_->set(hw::MonotonicTime{} + 69ms);
  cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->bus, hw::CanBusRole::kSteering);

  harness.clock_->set(hw::MonotonicTime{} + 70ms);
  cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->frame.id, hw::kDriveCommandId);
  EXPECT_EQ(cycle.write->frame.data[2], 0x13U);
  ASSERT_TRUE(cycle.drive_lift_completion.has_value());
  EXPECT_EQ(cycle.drive_lift_completion->outcome, hw::DriveLiftGroupOutcome::kSucceeded);
  EXPECT_FALSE(cycle.fork_height.physical_review_required);
  EXPECT_FALSE(cycle.session_fault_latched);

  harness.clock_->set(hw::MonotonicTime{} + 71ms);
  cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kParking);
  EXPECT_EQ(cycle.write->bus, hw::CanBusRole::kDriveLift);
  EXPECT_EQ(cycle.write->frame.id, hw::kControlPrefixId);
}

TEST(CanOwnerSendSession, TargetArrivalDoesNotMaskGateLossOrTailSendFailure)
{
  for (int fault_case = 0; fault_case < 3; ++fault_case) {
    SCOPED_TRACE(fault_case);
    SessionHarness harness;
    harness.start_fork_group();
    harness.clock_->set(hw::MonotonicTime{} + 12ms);
    auto cycle = harness.session_->run_once(gates(), admission());
    ASSERT_TRUE(cycle.write.has_value());
    ASSERT_EQ(cycle.write->frame.id, hw::kLiftCommandId);
    harness.clock_->set(hw::MonotonicTime{} + 13ms);
    ASSERT_TRUE(harness.session_->observe_fork_height(0.200, 2U));
    cycle = harness.session_->run_once(gates(), admission());
    ASSERT_EQ(cycle.fork_height.state, hw::ForkHeightState::kSettling);
    ASSERT_FALSE(cycle.write.has_value());

    auto next_gates = gates();
    auto next_admission = admission();
    if (fault_case == 0) {
      next_gates.safety_permit_fresh = false;
      next_admission.safety_permit_fresh = false;
      next_admission.reversible_hold_reason =
        hw::ForkHeightOperationalHoldReason::kSafetyGate;
      harness.clock_->set(hw::MonotonicTime{} + 14ms);
    } else if (fault_case == 1) {
      harness.transport_->fail_on_write_index = harness.transport_->writes.size();
      harness.clock_->set(hw::MonotonicTime{} + 15ms);
    } else {
      // Stale target evidence cannot authorize finishing an old group.
      harness.clock_->set(hw::MonotonicTime{} + 300ms);
    }
    cycle = harness.session_->run_once(next_gates, next_admission);
    EXPECT_EQ(cycle.fork_height.state, hw::ForkHeightState::kManualReviewHold);
    EXPECT_TRUE(cycle.fork_height.physical_review_required);
    EXPECT_FALSE(cycle.process_should_exit);
    ASSERT_TRUE(cycle.write.has_value());
    if (fault_case == 1) {
      EXPECT_FALSE(cycle.write->transport_success);
      EXPECT_EQ(cycle.fork_height.fault, hw::ForkHeightFault::kSendFailure);
    } else {
      EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kParking);
    }
  }
}

TEST(CanOwnerSendSession, NonzeroSendFailureReachesHealthAndNeverRetriesGroup)
{
  SessionHarness harness;
  harness.start_fork_group();
  harness.transport_->fail_on_write_index = 6U;

  harness.clock_->set(hw::MonotonicTime{} + 12ms);
  auto cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_FALSE(cycle.write->transport_success);
  EXPECT_TRUE(cycle.write->receipt_accepted);
  ASSERT_TRUE(cycle.drive_lift_completion.has_value());
  EXPECT_EQ(
    cycle.drive_lift_completion->outcome,
    hw::DriveLiftGroupOutcome::kSendFailed);
  EXPECT_EQ(cycle.fork_height.fault, hw::ForkHeightFault::kSendFailure);
  EXPECT_FALSE(cycle.session_fault_latched);

  harness.clock_->set(hw::MonotonicTime{} + 13ms);
  cycle = harness.session_->run_once(gates(), admission());
  EXPECT_NE(cycle.owner.health.persistent_reasons & hw::kDriveSendFailure, 0U);
  EXPECT_EQ(cycle.owner.arbitration.kind, hw::DecisionKind::kPark);
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kParking);
  EXPECT_EQ(cycle.write->bus, hw::CanBusRole::kDriveLift);
  EXPECT_EQ(cycle.write->frame.id, hw::kControlPrefixId);
  EXPECT_FALSE(cycle.process_should_exit);

  harness.clock_->set(hw::MonotonicTime{} + 16ms);
  cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kParking);
  EXPECT_EQ(cycle.write->bus, hw::CanBusRole::kDriveLift);
  EXPECT_EQ(cycle.write->frame.id, hw::kLiftCommandId);
  EXPECT_EQ(cycle.write->frame.data[0], 0U);

  harness.clock_->set(hw::MonotonicTime{} + 19ms);
  cycle = harness.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kParking);
  EXPECT_EQ(cycle.write->bus, hw::CanBusRole::kDriveLift);
  EXPECT_EQ(cycle.write->frame.id, hw::kDriveCommandId);
  EXPECT_EQ(cycle.write->frame.data[2], 0x13U);
}

TEST(CanOwnerSendSession, GateLossClassifiesBeforeAndAfterLiftAction)
{
  SessionHarness before;
  before.start_fork_group();
  auto held_gates = gates();
  held_gates.safety_permit_fresh = false;
  auto held_admission = admission();
  held_admission.safety_permit_fresh = false;
  held_admission.reversible_hold_reason =
    hw::ForkHeightOperationalHoldReason::kSafetyGate;
  before.clock_->set(hw::MonotonicTime{} + 10ms);
  auto cycle = before.session_->run_once(held_gates, held_admission);
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kParking);
  EXPECT_EQ(cycle.write->bus, hw::CanBusRole::kDriveLift);
  EXPECT_EQ(cycle.write->frame.id, hw::kControlPrefixId);
  ASSERT_TRUE(cycle.drive_lift_completion.has_value());
  EXPECT_EQ(
    cycle.drive_lift_completion->outcome,
    hw::DriveLiftGroupOutcome::kAbortedBeforeAction);
  EXPECT_EQ(cycle.fork_height.state, hw::ForkHeightState::kOperationalHold);
  EXPECT_FALSE(cycle.fork_height.physical_review_required);

  SessionHarness after;
  after.start_fork_group();
  after.clock_->set(hw::MonotonicTime{} + 12ms);
  cycle = after.session_->run_once(gates(), admission());
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->frame.id, hw::kLiftCommandId);
  after.clock_->set(hw::MonotonicTime{} + 13ms);
  cycle = after.session_->run_once(held_gates, held_admission);
  ASSERT_TRUE(cycle.write.has_value());
  EXPECT_EQ(cycle.write->kind, hw::OwnerSessionWriteKind::kParking);
  EXPECT_EQ(cycle.write->bus, hw::CanBusRole::kDriveLift);
  EXPECT_EQ(cycle.write->frame.id, hw::kControlPrefixId);
  ASSERT_TRUE(cycle.drive_lift_completion.has_value());
  EXPECT_EQ(
    cycle.drive_lift_completion->outcome,
    hw::DriveLiftGroupOutcome::kAbortedAfterAction);
  EXPECT_EQ(cycle.fork_height.state, hw::ForkHeightState::kManualReviewHold);
  EXPECT_TRUE(cycle.fork_height.physical_review_required);
  EXPECT_FALSE(cycle.process_should_exit);
}

TEST(CanOwnerSendSession, LostPairOwnershipFailsClosedWithoutReopenOrExit)
{
  SessionHarness harness;
  harness.make_ready();
  harness.transport_->owns_pair_ = false;
  const auto cycle = harness.session_->run_once(gates(), admission());
  EXPECT_TRUE(cycle.session_fault_latched);
  EXPECT_EQ(cycle.owner.arbitration.kind, hw::DecisionKind::kPark);
  EXPECT_FALSE(cycle.write.has_value());
  EXPECT_FALSE(cycle.process_should_exit);
}

TEST(CanOwnerSendSession, SameDirectionSpeedChangesDoNotInsertParkingGroups)
{
  SessionHarness harness;
  harness.finish_handoff_parking(hw::ControlAuthority::kNavigation);

  std::vector<std::chrono::milliseconds> steering_target_times;
  std::vector<std::chrono::milliseconds> drive_action_times;
  std::uint64_t sequence = 0U;
  constexpr std::int64_t start_ms = 12;
  auto next_intent_at_ms = start_ms;
  for (std::int64_t elapsed_ms = start_ms;
    elapsed_ms <= start_ms + 300; elapsed_ms += 3)
  {
    harness.clock_->set(hw::MonotonicTime{} + std::chrono::milliseconds(elapsed_ms));
    if (elapsed_ms >= next_intent_at_ms) {
      const hw::IntentEnvelope intent{
        hw::IntentSource::kNavigation, 1U, ++sequence,
        hw::BaseMotionIntent{sequence % 2U == 0U ? 0.15 : 0.25, 0.0}};
      ASSERT_EQ(harness.session_->submit(intent), hw::SubmitResult::kAccepted);
      next_intent_at_ms += 100;
    }

    const auto cycle = harness.session_->run_once(gates(), admission());
    ASSERT_FALSE(cycle.session_fault_latched) << "时刻=" << elapsed_ms << "ms";
    if (cycle.encoded_base_motion.has_value() &&
      cycle.encoded_base_motion->steering_target_raw.has_value())
    {
      // 模拟执行器在下一周期回报本次目标；测试关注连续刷新时的60 ms节拍。
      ASSERT_TRUE(harness.session_->observe_steering_feedback(
          *cycle.encoded_base_motion->steering_target_raw));
    }
    if (!cycle.write.has_value()) {
      continue;
    }
    if (!drive_action_times.empty()) {
      EXPECT_NE(cycle.write->kind, hw::OwnerSessionWriteKind::kParking);
    }
    if (cycle.write->kind == hw::OwnerSessionWriteKind::kSteeringTarget &&
      cycle.write->frame.id == hw::kSteeringTargetId)
    {
      steering_target_times.emplace_back(elapsed_ms);
    }
    if (cycle.write->kind == hw::OwnerSessionWriteKind::kBaseNonzero &&
      cycle.write->frame.id == hw::kDriveCommandId)
    {
      drive_action_times.emplace_back(elapsed_ms);
    }
  }

  ASSERT_GE(steering_target_times.size(), 5U);
  ASSERT_GE(drive_action_times.size(), 4U);
  for (std::size_t index = 1U; index < steering_target_times.size(); ++index) {
    EXPECT_LE(steering_target_times[index] - steering_target_times[index - 1U], 63ms);
  }
  for (std::size_t index = 1U; index < drive_action_times.size(); ++index) {
    EXPECT_LE(drive_action_times[index] - drive_action_times[index - 1U], 63ms);
  }
}
