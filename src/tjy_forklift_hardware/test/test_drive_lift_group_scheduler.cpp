#include <gtest/gtest.h>

#include <chrono>

#include "tjy_forklift_hardware/drive_lift_group_scheduler.hpp"

namespace hw = tjy_forklift_hardware;
using namespace std::chrono_literals;

namespace
{

constexpr hw::MonotonicTime kStart{};

hw::DriveLiftGroupScheduleConfig config()
{
  return {3ms, 60ms, 200U, 2000U, 32U, 32U};
}

hw::DriveLiftCommandIdentity lift(std::uint64_t sequence = 1U)
{
  return {7U, sequence, hw::DriveLiftAction::kLiftUp, 32U};
}

hw::ScheduledDriveLiftFrame take_and_ack(
  hw::DriveLiftGroupScheduler & scheduler, hw::MonotonicTime now)
{
  const auto frame = scheduler.take_due(now);
  EXPECT_TRUE(frame.has_value());
  if (!frame.has_value()) {
    return {};
  }
  EXPECT_EQ(
    scheduler.acknowledge_frame(
      frame->frame_token, frame->bus, frame->frame, true, now),
    hw::DriveLiftFrameAckResult::kAccepted);
  return *frame;
}

}  // namespace

TEST(DriveLiftGroupScheduler, BindsIdentityAndCompletesOnlyTheExactThreeFrameGroup)
{
  hw::DriveLiftGroupScheduler scheduler(config(), kStart);
  const auto accepted = scheduler.request(lift(), kStart);
  ASSERT_EQ(accepted.result, hw::DriveLiftGroupRequestResult::kAccepted);
  ASSERT_TRUE(accepted.binding.has_value());
  EXPECT_EQ(accepted.binding->identity, lift());
  const auto idempotent = scheduler.request(lift(), kStart);
  ASSERT_EQ(idempotent.result, hw::DriveLiftGroupRequestResult::kIdempotent);
  ASSERT_TRUE(idempotent.binding.has_value());
  EXPECT_EQ(idempotent.binding, accepted.binding);

  const auto prefix = take_and_ack(scheduler, kStart);
  EXPECT_EQ(prefix.bus, hw::CanBusRole::kDriveLift);
  EXPECT_EQ(prefix.group_token, accepted.binding->group_token);
  EXPECT_EQ(prefix.frame_index, 0U);
  EXPECT_EQ(prefix.frame, hw::make_frame(0x080, {}));
  EXPECT_EQ(prefix.identity, lift());
  EXPECT_FALSE(scheduler.take_due(kStart + 2ms).has_value());

  const auto action = take_and_ack(scheduler, kStart + 3ms);
  EXPECT_EQ(action.frame_index, 1U);
  EXPECT_EQ(action.frame, hw::make_frame(0x308, {32, 0, 0, 0, 0, 0, 0, 0}));
  const auto suffix = take_and_ack(scheduler, kStart + 6ms);
  EXPECT_EQ(suffix.frame_index, 2U);
  EXPECT_EQ(suffix.frame, hw::make_frame(0x208, {0, 0, 0x13, 0, 0, 0, 0, 0}));

  const auto completion = scheduler.take_completion();
  ASSERT_TRUE(completion.has_value());
  EXPECT_EQ(completion->group_token, prefix.group_token);
  EXPECT_EQ(completion->identity, lift());
  EXPECT_EQ(completion->outcome, hw::DriveLiftGroupOutcome::kSucceeded);
  EXPECT_EQ(completion->successful_frame_count, 3U);
  EXPECT_TRUE(completion->action_may_have_applied);
  EXPECT_FALSE(scheduler.active());
  EXPECT_FALSE(scheduler.fault_latched());

  EXPECT_EQ(
    scheduler.request(lift(), kStart + 6ms).result,
    hw::DriveLiftGroupRequestResult::kAccepted);
  EXPECT_FALSE(scheduler.take_due(kStart + 59ms).has_value());
  const auto repeated = scheduler.take_due(kStart + 60ms);
  ASSERT_TRUE(repeated.has_value());
  EXPECT_EQ(repeated->identity, lift());
}

TEST(DriveLiftGroupScheduler, SendFailureProducesOneBoundReceiptAndDisablesNonzeroOutput)
{
  hw::DriveLiftGroupScheduler scheduler(config(), kStart);
  const hw::DriveLiftCommandIdentity drive{
    3U, 9U, hw::DriveLiftAction::kForward, 1200U};
  ASSERT_EQ(
    scheduler.request(drive, kStart).result,
    hw::DriveLiftGroupRequestResult::kAccepted);
  take_and_ack(scheduler, kStart);
  take_and_ack(scheduler, kStart + 3ms);
  const auto action = scheduler.take_due(kStart + 6ms);
  ASSERT_TRUE(action.has_value());
  EXPECT_EQ(
    scheduler.acknowledge_frame(
      action->frame_token, action->bus, action->frame, false, kStart + 6ms),
    hw::DriveLiftFrameAckResult::kAccepted);

  const auto completion = scheduler.take_completion();
  ASSERT_TRUE(completion.has_value());
  EXPECT_EQ(completion->group_token, action->group_token);
  EXPECT_EQ(completion->identity, drive);
  EXPECT_EQ(completion->outcome, hw::DriveLiftGroupOutcome::kSendFailed);
  EXPECT_EQ(completion->successful_frame_count, 2U);
  EXPECT_TRUE(completion->action_may_have_applied);
  EXPECT_TRUE(scheduler.fault_latched());
  EXPECT_EQ(
    scheduler.request(
      {3U, 10U, hw::DriveLiftAction::kForward, 1200U}, kStart + 7ms).result,
    hw::DriveLiftGroupRequestResult::kRejectedFaultLatched);
}

TEST(DriveLiftGroupScheduler, HoldAbortDistinguishesBeforeAndAfterTheActionFrame)
{
  hw::DriveLiftGroupScheduler before(config(), kStart);
  ASSERT_EQ(
    before.request(lift(), kStart).result,
    hw::DriveLiftGroupRequestResult::kAccepted);
  take_and_ack(before, kStart);
  EXPECT_TRUE(before.abort_for_hold(kStart + 1ms));
  auto completion = before.take_completion();
  ASSERT_TRUE(completion.has_value());
  EXPECT_EQ(completion->outcome, hw::DriveLiftGroupOutcome::kAbortedBeforeAction);
  EXPECT_FALSE(completion->action_may_have_applied);
  EXPECT_FALSE(before.fault_latched());

  hw::DriveLiftGroupScheduler after(config(), kStart);
  ASSERT_EQ(
    after.request(lift(), kStart).result,
    hw::DriveLiftGroupRequestResult::kAccepted);
  take_and_ack(after, kStart);
  take_and_ack(after, kStart + 3ms);
  EXPECT_FALSE(after.abort_for_hold(kStart + 4ms));
  completion = after.take_completion();
  ASSERT_TRUE(completion.has_value());
  EXPECT_EQ(completion->outcome, hw::DriveLiftGroupOutcome::kAbortedAfterAction);
  EXPECT_TRUE(completion->action_may_have_applied);
  EXPECT_TRUE(after.fault_latched());

  hw::DriveLiftGroupScheduler issued(config(), kStart);
  ASSERT_EQ(
    issued.request(lift(), kStart).result,
    hw::DriveLiftGroupRequestResult::kAccepted);
  take_and_ack(issued, kStart);
  ASSERT_TRUE(issued.take_due(kStart + 3ms).has_value());
  EXPECT_FALSE(issued.abort_for_hold(kStart + 3ms));
  completion = issued.take_completion();
  ASSERT_TRUE(completion.has_value());
  EXPECT_TRUE(completion->action_may_have_applied);
  EXPECT_TRUE(issued.fault_latched());
}

TEST(DriveLiftGroupScheduler, LiftDownActionIsTheThirdFrame)
{
  const hw::DriveLiftCommandIdentity lower{
    7U, 1U, hw::DriveLiftAction::kLiftDown, 32U};
  hw::DriveLiftGroupScheduler before_action(config(), kStart);
  ASSERT_EQ(
    before_action.request(lower, kStart).result,
    hw::DriveLiftGroupRequestResult::kAccepted);
  take_and_ack(before_action, kStart);
  const auto zero_lift = take_and_ack(before_action, kStart + 3ms);
  EXPECT_EQ(zero_lift.frame, hw::make_frame(0x308, {0, 0, 0, 0, 0, 0, 0, 0}));
  EXPECT_TRUE(before_action.abort_for_hold(kStart + 4ms));
  auto completion = before_action.take_completion();
  ASSERT_TRUE(completion.has_value());
  EXPECT_EQ(completion->outcome, hw::DriveLiftGroupOutcome::kAbortedBeforeAction);
  EXPECT_FALSE(completion->action_may_have_applied);

  hw::DriveLiftGroupScheduler action_issued(config(), kStart);
  ASSERT_EQ(
    action_issued.request(lower, kStart).result,
    hw::DriveLiftGroupRequestResult::kAccepted);
  take_and_ack(action_issued, kStart);
  take_and_ack(action_issued, kStart + 3ms);
  const auto lower_frame = action_issued.take_due(kStart + 6ms);
  ASSERT_TRUE(lower_frame.has_value());
  EXPECT_EQ(lower_frame->frame.data[5], 32U);
  EXPECT_FALSE(action_issued.abort_for_hold(kStart + 6ms));
  completion = action_issued.take_completion();
  ASSERT_TRUE(completion.has_value());
  EXPECT_EQ(completion->outcome, hw::DriveLiftGroupOutcome::kAbortedAfterAction);
  EXPECT_TRUE(completion->action_may_have_applied);
}

TEST(DriveLiftGroupScheduler, EnforcesYamlDemandEnvelopeAndMonotonicIdentity)
{
  hw::DriveLiftGroupScheduler demand(config(), kStart);
  EXPECT_EQ(
    demand.request(
      {1U, 1U, hw::DriveLiftAction::kForward, 199U}, kStart).result,
    hw::DriveLiftGroupRequestResult::kRejectedInvalid);
  EXPECT_EQ(
    demand.request(
      {1U, 1U, hw::DriveLiftAction::kForward, 2001U}, kStart).result,
    hw::DriveLiftGroupRequestResult::kRejectedInvalid);
  EXPECT_EQ(
    demand.request(
      {1U, 1U, hw::DriveLiftAction::kLiftUp, 31U}, kStart).result,
    hw::DriveLiftGroupRequestResult::kRejectedInvalid);
  EXPECT_EQ(
    demand.request(
      {1U, 1U, hw::DriveLiftAction::kLiftDown, 33U}, kStart).result,
    hw::DriveLiftGroupRequestResult::kRejectedInvalid);
  EXPECT_FALSE(demand.fault_latched());

  hw::DriveLiftGroupScheduler replay(config(), kStart);
  ASSERT_EQ(
    replay.request(lift(2U), kStart).result,
    hw::DriveLiftGroupRequestResult::kAccepted);
  ASSERT_TRUE(replay.abort_for_hold(kStart));
  ASSERT_TRUE(replay.take_completion().has_value());
  EXPECT_EQ(
    replay.request(lift(1U), kStart).result,
    hw::DriveLiftGroupRequestResult::kRejectedConflict);
  EXPECT_TRUE(replay.fault_latched());

  hw::DriveLiftGroupScheduler changed(config(), kStart);
  ASSERT_EQ(
    changed.request(lift(), kStart).result,
    hw::DriveLiftGroupRequestResult::kAccepted);
  ASSERT_TRUE(changed.abort_for_hold(kStart));
  ASSERT_TRUE(changed.take_completion().has_value());
  EXPECT_EQ(
    changed.request(
      {7U, 1U, hw::DriveLiftAction::kLiftDown, 32U}, kStart).result,
    hw::DriveLiftGroupRequestResult::kRejectedConflict);
  EXPECT_TRUE(changed.fault_latched());

  hw::DriveLiftGroupScheduler epoch(config(), kStart);
  ASSERT_EQ(
    epoch.request(
      {8U, 1U, hw::DriveLiftAction::kLiftUp, 32U}, kStart).result,
    hw::DriveLiftGroupRequestResult::kAccepted);
  ASSERT_TRUE(epoch.abort_for_hold(kStart));
  ASSERT_TRUE(epoch.take_completion().has_value());
  EXPECT_EQ(
    epoch.request(
      {7U, 2U, hw::DriveLiftAction::kLiftUp, 32U}, kStart).result,
    hw::DriveLiftGroupRequestResult::kRejectedConflict);
  EXPECT_TRUE(epoch.fault_latched());
}

TEST(DriveLiftGroupScheduler, AcknowledgementBindsDriveLiftBusAndExactBytes)
{
  hw::DriveLiftGroupScheduler wrong_bus(config(), kStart);
  ASSERT_EQ(
    wrong_bus.request(lift(), kStart).result,
    hw::DriveLiftGroupRequestResult::kAccepted);
  const auto bus_frame = wrong_bus.take_due(kStart);
  ASSERT_TRUE(bus_frame.has_value());
  EXPECT_EQ(
    wrong_bus.acknowledge_frame(
      bus_frame->frame_token, hw::CanBusRole::kSteering,
      bus_frame->frame, true, kStart),
    hw::DriveLiftFrameAckResult::kRejected);
  EXPECT_TRUE(wrong_bus.fault_latched());

  hw::DriveLiftGroupScheduler wrong_bytes(config(), kStart);
  ASSERT_EQ(
    wrong_bytes.request(lift(), kStart).result,
    hw::DriveLiftGroupRequestResult::kAccepted);
  const auto byte_frame = wrong_bytes.take_due(kStart);
  ASSERT_TRUE(byte_frame.has_value());
  auto changed_frame = byte_frame->frame;
  changed_frame.data[7] = 1U;
  EXPECT_EQ(
    wrong_bytes.acknowledge_frame(
      byte_frame->frame_token, byte_frame->bus,
      changed_frame, true, kStart),
    hw::DriveLiftFrameAckResult::kRejected);
  EXPECT_TRUE(wrong_bytes.fault_latched());
}

TEST(DriveLiftGroupScheduler, TimePointOverflowFailsClosed)
{
  const auto near_max = hw::MonotonicTime::max() - 1ms;
  hw::DriveLiftGroupScheduler scheduler(config(), near_max);
  ASSERT_EQ(
    scheduler.request(lift(), near_max).result,
    hw::DriveLiftGroupRequestResult::kAccepted);
  const auto prefix = scheduler.take_due(near_max);
  ASSERT_TRUE(prefix.has_value());
  EXPECT_EQ(
    scheduler.acknowledge_frame(
      prefix->frame_token, prefix->bus, prefix->frame, true, near_max),
    hw::DriveLiftFrameAckResult::kRejected);
  EXPECT_TRUE(scheduler.fault_latched());
  const auto completion = scheduler.take_completion();
  ASSERT_TRUE(completion.has_value());
  EXPECT_EQ(completion->outcome, hw::DriveLiftGroupOutcome::kInternalFault);
}

TEST(DriveLiftGroupScheduler, ConflictsBadTokensAndTimeRegressionFailStationary)
{
  hw::DriveLiftGroupScheduler conflict(config(), kStart);
  EXPECT_EQ(
    conflict.request(
      {1U, 1U, hw::DriveLiftAction::kStop, 0U}, kStart).result,
    hw::DriveLiftGroupRequestResult::kRejectedInvalid);
  ASSERT_EQ(
    conflict.request(lift(), kStart).result,
    hw::DriveLiftGroupRequestResult::kAccepted);
  EXPECT_EQ(
    conflict.request(lift(2U), kStart).result,
    hw::DriveLiftGroupRequestResult::kRejectedConflict);
  EXPECT_TRUE(conflict.fault_latched());
  const auto conflict_result = conflict.take_completion();
  ASSERT_TRUE(conflict_result.has_value());
  EXPECT_EQ(conflict_result->outcome, hw::DriveLiftGroupOutcome::kInternalFault);

  hw::DriveLiftGroupScheduler token(config(), kStart);
  ASSERT_EQ(
    token.request(lift(), kStart).result,
    hw::DriveLiftGroupRequestResult::kAccepted);
  const auto frame = token.take_due(kStart);
  ASSERT_TRUE(frame.has_value());
  EXPECT_EQ(
    token.acknowledge_frame(
      frame->frame_token + 1U, frame->bus, frame->frame, true, kStart),
    hw::DriveLiftFrameAckResult::kRejected);
  EXPECT_TRUE(token.fault_latched());

  hw::DriveLiftGroupScheduler time(config(), kStart);
  ASSERT_EQ(
    time.request(lift(), kStart).result,
    hw::DriveLiftGroupRequestResult::kAccepted);
  EXPECT_FALSE(time.take_due(kStart - 1ns).has_value());
  EXPECT_TRUE(time.fault_latched());
}

TEST(DriveLiftGroupScheduler, RejectsUnsafeTiming)
{
  auto invalid = config();
  invalid.frame_gap = 0ms;
  EXPECT_THROW(hw::DriveLiftGroupScheduler(invalid, kStart), std::invalid_argument);
  invalid = config();
  invalid.group_period = 6ms;
  EXPECT_THROW(hw::DriveLiftGroupScheduler(invalid, kStart), std::invalid_argument);
  invalid = config();
  invalid.minimum_traction_demand = 0U;
  EXPECT_THROW(hw::DriveLiftGroupScheduler(invalid, kStart), std::invalid_argument);
  invalid = config();
  invalid.maximum_traction_demand = 199U;
  EXPECT_THROW(hw::DriveLiftGroupScheduler(invalid, kStart), std::invalid_argument);
  invalid = config();
  invalid.lift_down_demand = 256U;
  EXPECT_THROW(hw::DriveLiftGroupScheduler(invalid, kStart), std::invalid_argument);
}
