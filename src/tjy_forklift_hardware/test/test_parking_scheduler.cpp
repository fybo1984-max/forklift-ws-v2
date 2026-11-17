#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <stdexcept>
#include <vector>

#include "tjy_forklift_hardware/parking_scheduler.hpp"

namespace hw = tjy_forklift_hardware;
using namespace std::chrono_literals;

namespace
{

const hw::SchedulerTime kStart{};

hw::ParkingScheduleConfig config()
{
  return {3ms, 100ms, 60ms, 55442};
}

hw::ScheduledCanFrame take_and_ack(
  hw::ParkingHeartbeatScheduler & scheduler, hw::SchedulerTime time)
{
  auto item = scheduler.take_due(time);
  EXPECT_TRUE(item.has_value());
  if (!item.has_value()) {
    return {};
  }
  EXPECT_TRUE(scheduler.acknowledge_sent(item->token, time));
  return *item;
}

TEST(ParkingScheduler, RejectsInvalidTiming)
{
  auto invalid = config();
  invalid.frame_gap = 0ns;
  EXPECT_THROW(hw::ParkingHeartbeatScheduler(invalid, kStart), std::invalid_argument);
  invalid = config();
  invalid.drive_lift_period = 6ms;
  EXPECT_THROW(hw::ParkingHeartbeatScheduler(invalid, kStart), std::invalid_argument);
  invalid = config();
  invalid.steering_period = 3ms;
  EXPECT_THROW(hw::ParkingHeartbeatScheduler(invalid, kStart), std::invalid_argument);
}

TEST(ParkingScheduler, EmitsExactH2AndH0ParkingGroups)
{
  hw::ParkingHeartbeatScheduler scheduler(config(), kStart);
  const auto h2_prefix = take_and_ack(scheduler, kStart);
  EXPECT_EQ(h2_prefix.bus, hw::CanBusRole::kDriveLift);
  EXPECT_EQ(h2_prefix.frame, hw::make_frame(0x080, {}));
  const auto h0_target = take_and_ack(scheduler, kStart);
  EXPECT_EQ(h0_target.bus, hw::CanBusRole::kSteering);
  EXPECT_EQ(h0_target.frame, hw::build_steering_target(55442));

  const auto h2_lift = take_and_ack(scheduler, kStart + 3ms);
  EXPECT_EQ(h2_lift.frame, hw::make_frame(0x308, {0, 0, 0, 0, 0, 0, 0, 0}));
  const auto h0_heartbeat = take_and_ack(scheduler, kStart + 3ms);
  EXPECT_EQ(h0_heartbeat.frame, hw::make_frame(0x080, {}));
  const auto h2_stop = take_and_ack(scheduler, kStart + 6ms);
  EXPECT_EQ(h2_stop.frame, hw::make_frame(0x208, {0, 0, 0x13, 0, 0, 0, 0, 0}));

  EXPECT_FALSE(scheduler.take_due(kStart + 59ms).has_value());
  EXPECT_EQ(take_and_ack(scheduler, kStart + 60ms).bus, hw::CanBusRole::kDriveLift);
  EXPECT_EQ(take_and_ack(scheduler, kStart + 63ms).frame.id, 0x308);
  EXPECT_EQ(take_and_ack(scheduler, kStart + 66ms).frame.id, 0x208);
  EXPECT_EQ(take_and_ack(scheduler, kStart + 100ms).bus, hw::CanBusRole::kSteering);
}

TEST(ParkingScheduler, RestrictedBusSelectionDoesNotConsumeOtherBus)
{
  hw::ParkingHeartbeatScheduler scheduler(config(), kStart);

  auto frame = scheduler.take_due_for_bus(hw::CanBusRole::kSteering, kStart);
  ASSERT_TRUE(frame.has_value());
  EXPECT_EQ(frame->bus, hw::CanBusRole::kSteering);
  EXPECT_EQ(frame->frame.id, hw::kSteeringTargetId);
  ASSERT_TRUE(scheduler.acknowledge_sent(frame->token, kStart));
  EXPECT_TRUE(scheduler.group_in_progress(hw::CanBusRole::kSteering));
  EXPECT_FALSE(scheduler.group_in_progress(hw::CanBusRole::kDriveLift));

  frame = scheduler.take_due_for_bus(hw::CanBusRole::kDriveLift, kStart);
  ASSERT_TRUE(frame.has_value());
  EXPECT_EQ(frame->bus, hw::CanBusRole::kDriveLift);
  EXPECT_EQ(frame->frame.id, hw::kControlPrefixId);
  ASSERT_TRUE(scheduler.acknowledge_sent(frame->token, kStart));
  EXPECT_TRUE(scheduler.group_in_progress(hw::CanBusRole::kDriveLift));
}

TEST(ParkingScheduler, ForcedGroupStartsImmediatelyAndThenAdvancesNormally)
{
  hw::ParkingHeartbeatScheduler scheduler(config(), kStart);
  take_and_ack(scheduler, kStart);       // H2 prefix.
  take_and_ack(scheduler, kStart);       // H0 target.
  take_and_ack(scheduler, kStart + 3ms); // H2 zero lift.
  take_and_ack(scheduler, kStart + 3ms); // H0 prefix.
  take_and_ack(scheduler, kStart + 6ms); // H2 stop.

  ASSERT_TRUE(
    scheduler.force_group_due(
      hw::CanBusRole::kDriveLift, kStart + 20ms));
  auto frame = scheduler.take_due_for_bus(
    hw::CanBusRole::kDriveLift, kStart + 20ms);
  ASSERT_TRUE(frame.has_value());
  EXPECT_EQ(frame->frame.id, hw::kControlPrefixId);
  EXPECT_EQ(frame->frame_index, 0U);
  ASSERT_TRUE(scheduler.acknowledge_sent(frame->token, kStart + 20ms));

  EXPECT_FALSE(
    scheduler.take_due_for_bus(
      hw::CanBusRole::kDriveLift, kStart + 21ms).has_value());
  frame = scheduler.take_due_for_bus(
    hw::CanBusRole::kDriveLift, kStart + 23ms);
  ASSERT_TRUE(frame.has_value());
  EXPECT_EQ(frame->frame.id, hw::kLiftCommandId);
  EXPECT_EQ(frame->frame_index, 1U);
  ASSERT_TRUE(scheduler.acknowledge_sent(frame->token, kStart + 23ms));

  frame = scheduler.take_due_for_bus(
    hw::CanBusRole::kDriveLift, kStart + 26ms);
  ASSERT_TRUE(frame.has_value());
  EXPECT_EQ(frame->frame.id, hw::kDriveCommandId);
  EXPECT_EQ(frame->frame_index, 2U);
  ASSERT_TRUE(scheduler.acknowledge_sent(frame->token, kStart + 26ms));
  EXPECT_FALSE(scheduler.group_in_progress(hw::CanBusRole::kDriveLift));
}

TEST(ParkingScheduler, PendingItemCannotBeDuplicatedOrAcknowledgedEarly)
{
  hw::ParkingHeartbeatScheduler scheduler(config(), kStart);
  const auto pending = scheduler.take_due(kStart);
  ASSERT_TRUE(pending.has_value());
  EXPECT_TRUE(scheduler.has_pending());
  EXPECT_FALSE(scheduler.take_due(kStart + 1ms).has_value());
  EXPECT_FALSE(scheduler.acknowledge_sent(pending->token + 1U, kStart));
  EXPECT_TRUE(scheduler.acknowledge_sent(pending->token, kStart));
}

TEST(ParkingScheduler, TimeRegressionLatchesWithoutAdvancing)
{
  hw::ParkingHeartbeatScheduler scheduler(config(), kStart);
  const auto pending = scheduler.take_due(kStart + 100ms);
  ASSERT_TRUE(pending.has_value());
  EXPECT_FALSE(scheduler.acknowledge_sent(pending->token, kStart + 50ms));
  EXPECT_TRUE(scheduler.internal_fault_latched());
  EXPECT_TRUE(scheduler.has_pending());
  EXPECT_FALSE(scheduler.take_due(kStart + 101ms).has_value());
}

TEST(ParkingScheduler, CorrectTokenBeforeIssueTimeLatchesInternalFault)
{
  hw::ParkingHeartbeatScheduler scheduler(config(), kStart);
  const auto pending = scheduler.take_due(kStart);
  ASSERT_TRUE(pending.has_value());
  EXPECT_FALSE(scheduler.acknowledge_sent(pending->token, kStart - 1ns));
  EXPECT_TRUE(scheduler.internal_fault_latched());
  EXPECT_TRUE(scheduler.has_pending());
}

TEST(ParkingScheduler, PollTimeRegressionAlsoLatches)
{
  hw::ParkingHeartbeatScheduler scheduler(config(), kStart);
  ASSERT_TRUE(scheduler.take_due(kStart).has_value());
  EXPECT_FALSE(scheduler.take_due(kStart - 1ns).has_value());
  EXPECT_TRUE(scheduler.internal_fault_latched());
  EXPECT_FALSE(scheduler.take_due(kStart).has_value());
}

TEST(ParkingScheduler, LatePollingNeverBurstsCatchupFrames)
{
  hw::ParkingHeartbeatScheduler scheduler(config(), kStart);
  const auto first = take_and_ack(scheduler, kStart + 50ms);
  EXPECT_EQ(first.frame.id, 0x080);
  const auto steering = take_and_ack(scheduler, kStart + 50ms);
  EXPECT_EQ(steering.bus, hw::CanBusRole::kSteering);
  EXPECT_FALSE(scheduler.take_due(kStart + 52ms).has_value());
  EXPECT_EQ(take_and_ack(scheduler, kStart + 53ms).frame.id, 0x308);
  const auto h0_heartbeat = take_and_ack(scheduler, kStart + 53ms);
  EXPECT_EQ(h0_heartbeat.bus, hw::CanBusRole::kSteering);
  EXPECT_EQ(h0_heartbeat.frame.id, 0x080);
  EXPECT_FALSE(scheduler.take_due(kStart + 55ms).has_value());
  EXPECT_EQ(take_and_ack(scheduler, kStart + 56ms).frame.id, 0x208);
  EXPECT_FALSE(scheduler.take_due(kStart + 109ms).has_value());
  EXPECT_EQ(take_and_ack(scheduler, kStart + 110ms).frame.id, 0x080);
}

TEST(ParkingScheduler, SteeringTargetUpdateAppliesAtNextTargetFrame)
{
  hw::ParkingHeartbeatScheduler scheduler(config(), kStart);
  take_and_ack(scheduler, kStart);
  const auto old_target = scheduler.take_due(kStart);
  ASSERT_TRUE(old_target.has_value());
  scheduler.set_steering_hold_raw(-1);
  EXPECT_EQ(old_target->frame, hw::build_steering_target(55442));
  ASSERT_TRUE(scheduler.acknowledge_sent(old_target->token, kStart));
  take_and_ack(scheduler, kStart + 3ms);
  take_and_ack(scheduler, kStart + 3ms);
  take_and_ack(scheduler, kStart + 6ms);
  take_and_ack(scheduler, kStart + 60ms);
  take_and_ack(scheduler, kStart + 63ms);
  take_and_ack(scheduler, kStart + 66ms);
  const auto updated = take_and_ack(scheduler, kStart + 100ms);
  EXPECT_EQ(updated.frame, hw::build_steering_target(-1));
}

TEST(ParkingScheduler, SevereGroupOverrunWaitsAFullPeriodWithoutCatchup)
{
  hw::ParkingHeartbeatScheduler scheduler(config(), kStart);
  take_and_ack(scheduler, kStart);       // H2 prefix
  take_and_ack(scheduler, kStart);       // H0 target
  take_and_ack(scheduler, kStart + 3ms); // H2 lift
  take_and_ack(scheduler, kStart + 3ms); // H0 heartbeat
  const auto h2_stop = scheduler.take_due(kStart + 6ms);
  ASSERT_TRUE(h2_stop.has_value());
  ASSERT_EQ(h2_stop->bus, hw::CanBusRole::kDriveLift);
  ASSERT_TRUE(scheduler.acknowledge_sent(h2_stop->token, kStart + 103ms));

  // Service the overdue H0 group without changing H2's independent cadence.
  take_and_ack(scheduler, kStart + 103ms);
  take_and_ack(scheduler, kStart + 106ms);
  EXPECT_FALSE(scheduler.take_due(kStart + 162ms).has_value());
  const auto next_h2 = take_and_ack(scheduler, kStart + 163ms);
  EXPECT_EQ(next_h2.bus, hw::CanBusRole::kDriveLift);
  EXPECT_EQ(next_h2.frame.id, 0x080);
}

TEST(ParkingScheduler, ContinuesParkingForLongHold)
{
  hw::ParkingHeartbeatScheduler scheduler(config(), kStart);
  std::size_t frames = 0U;
  for (auto now = kStart; now <= kStart + 10s; now += 1ms) {
    while (auto item = scheduler.take_due(now)) {
      ASSERT_TRUE(scheduler.acknowledge_sent(item->token, now));
      ++frames;
    }
  }
  EXPECT_GT(frames, 600U);
  EXPECT_FALSE(scheduler.has_pending());
}

TEST(ParkingScheduler, FailedSendRestartsGroupAfterItsNormalPeriod)
{
  hw::ParkingHeartbeatScheduler scheduler(config(), kStart);
  const auto failed = scheduler.take_due(kStart);
  ASSERT_TRUE(failed.has_value());
  ASSERT_EQ(failed->bus, hw::CanBusRole::kDriveLift);
  ASSERT_TRUE(scheduler.acknowledge_failed(failed->token, kStart));
  EXPECT_FALSE(scheduler.has_pending());

  // H0 remains independent while the failed H2 stream waits one full period.
  const auto h0_target = take_and_ack(scheduler, kStart);
  EXPECT_EQ(h0_target.bus, hw::CanBusRole::kSteering);
  take_and_ack(scheduler, kStart + 3ms);
  EXPECT_FALSE(scheduler.take_due(kStart + 59ms).has_value());
  const auto retry = take_and_ack(scheduler, kStart + 60ms);
  EXPECT_EQ(retry.bus, hw::CanBusRole::kDriveLift);
  EXPECT_EQ(retry.frame.id, 0x080);
  EXPECT_EQ(retry.frame_index, 0U);
}

TEST(ParkingScheduler, FailureInsideGroupRestartsAtPrefixWithoutBurst)
{
  hw::ParkingHeartbeatScheduler scheduler(config(), kStart);
  take_and_ack(scheduler, kStart);  // H2 prefix succeeds.
  take_and_ack(scheduler, kStart);  // H0 target succeeds.
  const auto failed_lift = scheduler.take_due(kStart + 3ms);
  ASSERT_TRUE(failed_lift.has_value());
  ASSERT_EQ(failed_lift->bus, hw::CanBusRole::kDriveLift);
  ASSERT_EQ(failed_lift->frame.id, 0x308);
  ASSERT_TRUE(scheduler.acknowledge_failed(failed_lift->token, kStart + 3ms));

  take_and_ack(scheduler, kStart + 3ms);  // Independent H0 heartbeat.
  EXPECT_FALSE(scheduler.take_due(kStart + 62ms).has_value());
  const auto retry = take_and_ack(scheduler, kStart + 63ms);
  EXPECT_EQ(retry.bus, hw::CanBusRole::kDriveLift);
  EXPECT_EQ(retry.frame.id, 0x080);
  EXPECT_EQ(retry.frame_index, 0U);
}

TEST(ParkingScheduler, RepeatedFailuresRemainPeriodBounded)
{
  hw::ParkingHeartbeatScheduler scheduler(config(), kStart);
  auto attempt = scheduler.take_due(kStart);
  ASSERT_TRUE(attempt.has_value());
  ASSERT_TRUE(scheduler.acknowledge_failed(attempt->token, kStart));
  take_and_ack(scheduler, kStart);       // H0 target.
  take_and_ack(scheduler, kStart + 3ms); // H0 heartbeat.

  attempt = scheduler.take_due(kStart + 60ms);
  ASSERT_TRUE(attempt.has_value());
  ASSERT_TRUE(scheduler.acknowledge_failed(attempt->token, kStart + 60ms));
  take_and_ack(scheduler, kStart + 100ms);  // Independent H0 target.
  take_and_ack(scheduler, kStart + 103ms);  // Independent H0 heartbeat.
  EXPECT_FALSE(scheduler.take_due(kStart + 119ms).has_value());
  attempt = scheduler.take_due(kStart + 120ms);
  ASSERT_TRUE(attempt.has_value());
  EXPECT_EQ(attempt->frame.id, 0x080);
}

TEST(ParkingScheduler, InvalidFailureAcknowledgementCannotAdvanceSchedule)
{
  hw::ParkingHeartbeatScheduler scheduler(config(), kStart);
  const auto pending = scheduler.take_due(kStart);
  ASSERT_TRUE(pending.has_value());
  EXPECT_FALSE(scheduler.acknowledge_failed(pending->token + 1U, kStart));
  EXPECT_TRUE(scheduler.has_pending());
  EXPECT_FALSE(scheduler.acknowledge_failed(pending->token, kStart - 1ns));
  EXPECT_TRUE(scheduler.internal_fault_latched());
  EXPECT_TRUE(scheduler.has_pending());
}

TEST(ParkingScheduler, BootstrapSteeringStreamEmitsBareKeepaliveUntilCleared)
{
  hw::ParkingHeartbeatScheduler scheduler(config(), kStart);
  scheduler.set_steering_bootstrap(true);

  // The bootstrapping steering group is the single 080# keepalive, never the
  // H0 target: a guessed angle must not reach the vehicle.
  auto keepalive = scheduler.take_due_for_bus(hw::CanBusRole::kSteering, kStart);
  ASSERT_TRUE(keepalive.has_value());
  EXPECT_EQ(keepalive->bus, hw::CanBusRole::kSteering);
  EXPECT_EQ(keepalive->frame, hw::make_frame(hw::kControlPrefixId, {}));
  ASSERT_TRUE(scheduler.acknowledge_sent(keepalive->token, kStart));
  EXPECT_FALSE(scheduler.group_in_progress(hw::CanBusRole::kSteering));

  // The next keepalive waits for the steering heartbeat period.
  EXPECT_FALSE(
    scheduler.take_due_for_bus(hw::CanBusRole::kSteering, kStart + 99ms).has_value());
  keepalive = scheduler.take_due_for_bus(hw::CanBusRole::kSteering, kStart + 100ms);
  ASSERT_TRUE(keepalive.has_value());
  EXPECT_EQ(keepalive->frame, hw::make_frame(hw::kControlPrefixId, {}));
  ASSERT_TRUE(scheduler.acknowledge_sent(keepalive->token, kStart + 100ms));

  // Clearing the bootstrap restores the framed H0 group: measured target
  // first, then the keepalive.
  scheduler.set_steering_bootstrap(false);
  auto target = scheduler.take_due_for_bus(hw::CanBusRole::kSteering, kStart + 200ms);
  ASSERT_TRUE(target.has_value());
  EXPECT_EQ(target->frame, hw::build_steering_target(55442));
  ASSERT_TRUE(scheduler.acknowledge_sent(target->token, kStart + 200ms));
  auto heartbeat = scheduler.take_due_for_bus(hw::CanBusRole::kSteering, kStart + 203ms);
  ASSERT_TRUE(heartbeat.has_value());
  EXPECT_EQ(heartbeat->frame, hw::make_frame(hw::kControlPrefixId, {}));
  ASSERT_TRUE(scheduler.acknowledge_sent(heartbeat->token, kStart + 203ms));
}

TEST(ParkingScheduler, BootstrapChangeDoesNotExpandPendingSingleFrameGroup)
{
  hw::ParkingHeartbeatScheduler scheduler(config(), kStart);
  scheduler.set_steering_bootstrap(true);
  const auto keepalive = scheduler.take_due_for_bus(
    hw::CanBusRole::kSteering, kStart);
  ASSERT_TRUE(keepalive.has_value());
  EXPECT_EQ(keepalive->frame, hw::make_frame(hw::kControlPrefixId, {}));

  // 18F可在发送与确认之间到达；当前单帧组仍须按原模式结束。
  scheduler.set_steering_bootstrap(false);
  ASSERT_TRUE(scheduler.acknowledge_sent(keepalive->token, kStart));
  EXPECT_FALSE(scheduler.group_in_progress(hw::CanBusRole::kSteering));
  EXPECT_FALSE(scheduler.take_due_for_bus(
      hw::CanBusRole::kSteering, kStart + 3ms).has_value());

  const auto next = scheduler.take_due_for_bus(
    hw::CanBusRole::kSteering, kStart + 100ms);
  ASSERT_TRUE(next.has_value());
  EXPECT_EQ(next->frame, hw::build_steering_target(55442));
}

TEST(ParkingScheduler, BootstrapChangeDoesNotTruncatePendingTwoFrameGroup)
{
  hw::ParkingHeartbeatScheduler scheduler(config(), kStart);
  const auto target = scheduler.take_due_for_bus(
    hw::CanBusRole::kSteering, kStart);
  ASSERT_TRUE(target.has_value());
  EXPECT_EQ(target->frame, hw::build_steering_target(55442));

  scheduler.set_steering_bootstrap(true);
  ASSERT_TRUE(scheduler.acknowledge_sent(target->token, kStart));
  EXPECT_TRUE(scheduler.group_in_progress(hw::CanBusRole::kSteering));
  const auto keepalive = scheduler.take_due_for_bus(
    hw::CanBusRole::kSteering, kStart + 3ms);
  ASSERT_TRUE(keepalive.has_value());
  EXPECT_EQ(keepalive->frame, hw::make_frame(hw::kControlPrefixId, {}));
  ASSERT_TRUE(scheduler.acknowledge_sent(keepalive->token, kStart + 3ms));
  EXPECT_FALSE(scheduler.group_in_progress(hw::CanBusRole::kSteering));

  const auto next = scheduler.take_due_for_bus(
    hw::CanBusRole::kSteering, kStart + 100ms);
  ASSERT_TRUE(next.has_value());
  EXPECT_EQ(next->frame, hw::make_frame(hw::kControlPrefixId, {}));
}

}  // namespace
