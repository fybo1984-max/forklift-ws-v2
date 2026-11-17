#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>

#include "tjy_forklift_hardware/steering_target_scheduler.hpp"

namespace hw = tjy_forklift_hardware;
using namespace std::chrono_literals;

namespace
{

const hw::MonotonicTime kStart{};

hw::SteeringTargetScheduleConfig config()
{
  return {3ms, 60ms, -3675578, 3786462};
}

hw::SteeringTargetIdentity identity(
  std::uint64_t sequence = 1U, std::int32_t raw = 55442)
{
  return {1U, sequence, raw};
}

}  // namespace

TEST(SteeringTargetScheduler, EmitsExactBoundPairAndCadence)
{
  hw::SteeringTargetScheduler scheduler(config(), kStart);
  const auto request = scheduler.request(identity(), kStart);
  ASSERT_EQ(request.result, hw::SteeringTargetRequestResult::kAccepted);
  ASSERT_TRUE(request.binding.has_value());
  EXPECT_EQ(request.binding->identity, identity());

  auto frame = scheduler.take_due(kStart);
  ASSERT_TRUE(frame.has_value());
  EXPECT_EQ(frame->bus, hw::CanBusRole::kSteering);
  EXPECT_EQ(frame->frame, hw::build_steering_target(55442));
  EXPECT_EQ(frame->frame_index, 0U);
  EXPECT_EQ(
    scheduler.acknowledge_frame(
      frame->frame_token, frame->bus, frame->frame, true, kStart),
    hw::SteeringTargetFrameAckResult::kAccepted);

  EXPECT_FALSE(scheduler.take_due(kStart + 2ms).has_value());
  frame = scheduler.take_due(kStart + 3ms);
  ASSERT_TRUE(frame.has_value());
  EXPECT_EQ(frame->frame, hw::make_frame(hw::kControlPrefixId, {}));
  EXPECT_EQ(frame->frame_index, 1U);
  EXPECT_EQ(
    scheduler.acknowledge_frame(
      frame->frame_token, frame->bus, frame->frame, true, kStart + 3ms),
    hw::SteeringTargetFrameAckResult::kAccepted);

  const auto completion = scheduler.take_completion();
  ASSERT_TRUE(completion.has_value());
  EXPECT_EQ(completion->outcome, hw::SteeringTargetOutcome::kSucceeded);
  EXPECT_EQ(completion->successful_frame_count, 2U);
  EXPECT_TRUE(completion->target_may_have_applied);

  ASSERT_EQ(
    scheduler.request(identity(), kStart + 3ms).result,
    hw::SteeringTargetRequestResult::kAccepted);
  EXPECT_FALSE(scheduler.take_due(kStart + 59ms).has_value());
  EXPECT_TRUE(scheduler.take_due(kStart + 60ms).has_value());
}

TEST(SteeringTargetScheduler, HigherSequenceMaySelectNewReviewedRawTarget)
{
  hw::SteeringTargetScheduler scheduler(config(), kStart);
  ASSERT_EQ(
    scheduler.request(identity(), kStart).result,
    hw::SteeringTargetRequestResult::kAccepted);
  auto frame = scheduler.take_due(kStart);
  ASSERT_TRUE(frame.has_value());
  ASSERT_EQ(
    scheduler.acknowledge_frame(
      frame->frame_token, frame->bus, frame->frame, true, kStart),
    hw::SteeringTargetFrameAckResult::kAccepted);
  frame = scheduler.take_due(kStart + 3ms);
  ASSERT_TRUE(frame.has_value());
  ASSERT_EQ(
    scheduler.acknowledge_frame(
      frame->frame_token, frame->bus, frame->frame, true, kStart + 3ms),
    hw::SteeringTargetFrameAckResult::kAccepted);
  ASSERT_TRUE(scheduler.take_completion().has_value());

  const auto changed = identity(2U, -1);
  const auto receipt = scheduler.request(changed, kStart + 4ms);
  ASSERT_EQ(receipt.result, hw::SteeringTargetRequestResult::kAccepted);
  frame = scheduler.take_due(kStart + 60ms);
  ASSERT_TRUE(frame.has_value());
  EXPECT_EQ(frame->identity, changed);
  EXPECT_EQ(frame->frame, hw::build_steering_target(-1));
}

TEST(SteeringTargetScheduler, SendFailureIsBoundAndPermanentlyDisablesTargets)
{
  hw::SteeringTargetScheduler scheduler(config(), kStart);
  ASSERT_EQ(
    scheduler.request(identity(), kStart).result,
    hw::SteeringTargetRequestResult::kAccepted);
  const auto frame = scheduler.take_due(kStart);
  ASSERT_TRUE(frame.has_value());
  EXPECT_EQ(
    scheduler.acknowledge_frame(
      frame->frame_token, frame->bus, frame->frame, false, kStart),
    hw::SteeringTargetFrameAckResult::kAccepted);

  const auto completion = scheduler.take_completion();
  ASSERT_TRUE(completion.has_value());
  EXPECT_EQ(completion->outcome, hw::SteeringTargetOutcome::kSendFailed);
  EXPECT_EQ(completion->successful_frame_count, 0U);
  EXPECT_TRUE(completion->target_may_have_applied);
  EXPECT_TRUE(scheduler.fault_latched());
  EXPECT_EQ(
    scheduler.request(identity(2U), kStart + 1ms).result,
    hw::SteeringTargetRequestResult::kRejectedFaultLatched);
}

TEST(SteeringTargetScheduler, HoldAbortClassifiesBeforeAndAfterTargetIssue)
{
  hw::SteeringTargetScheduler before(config(), kStart);
  ASSERT_EQ(
    before.request(identity(), kStart).result,
    hw::SteeringTargetRequestResult::kAccepted);
  EXPECT_TRUE(before.abort_for_hold(kStart + 1ms));
  const auto before_completion = before.take_completion();
  ASSERT_TRUE(before_completion.has_value());
  EXPECT_EQ(
    before_completion->outcome,
    hw::SteeringTargetOutcome::kAbortedBeforeTarget);
  EXPECT_FALSE(before_completion->target_may_have_applied);
  EXPECT_FALSE(before.fault_latched());

  hw::SteeringTargetScheduler after(config(), kStart);
  ASSERT_EQ(
    after.request(identity(), kStart).result,
    hw::SteeringTargetRequestResult::kAccepted);
  ASSERT_TRUE(after.take_due(kStart).has_value());
  EXPECT_TRUE(after.abort_for_hold(kStart + 1ms));
  const auto after_completion = after.take_completion();
  ASSERT_TRUE(after_completion.has_value());
  EXPECT_EQ(
    after_completion->outcome,
    hw::SteeringTargetOutcome::kAbortedAfterTarget);
  EXPECT_TRUE(after_completion->target_may_have_applied);
  EXPECT_FALSE(after.fault_latched());
  EXPECT_EQ(
    after.request(identity(2U), kStart + 2ms).result,
    hw::SteeringTargetRequestResult::kAccepted);
  EXPECT_FALSE(after.take_due(kStart + 60ms).has_value());
  EXPECT_TRUE(after.take_due(kStart + 61ms).has_value());
}

TEST(SteeringTargetScheduler, ReplacingUntouchedReservationPreservesCadence)
{
  hw::SteeringTargetScheduler scheduler(config(), kStart);

  ASSERT_EQ(
    scheduler.request(identity(), kStart).result,
    hw::SteeringTargetRequestResult::kAccepted);
  auto frame = scheduler.take_due(kStart);
  ASSERT_TRUE(frame.has_value());
  ASSERT_EQ(
    scheduler.acknowledge_frame(
      frame->frame_token, frame->bus, frame->frame, true, kStart),
    hw::SteeringTargetFrameAckResult::kAccepted);
  frame = scheduler.take_due(kStart + 3ms);
  ASSERT_TRUE(frame.has_value());
  ASSERT_EQ(
    scheduler.acknowledge_frame(
      frame->frame_token, frame->bus, frame->frame, true, kStart + 3ms),
    hw::SteeringTargetFrameAckResult::kAccepted);
  ASSERT_TRUE(scheduler.take_completion().has_value());

  ASSERT_EQ(
    scheduler.request(identity(2U), kStart + 4ms).result,
    hw::SteeringTargetRequestResult::kAccepted);
  ASSERT_TRUE(scheduler.abort_reserved_before_issue(kStart + 40ms));
  const auto completion = scheduler.take_completion();
  ASSERT_TRUE(completion.has_value());
  EXPECT_EQ(
    completion->outcome,
    hw::SteeringTargetOutcome::kAbortedBeforeTarget);

  ASSERT_EQ(
    scheduler.request(identity(3U), kStart + 40ms).result,
    hw::SteeringTargetRequestResult::kAccepted);
  EXPECT_FALSE(scheduler.take_due(kStart + 59ms).has_value());
  frame = scheduler.take_due(kStart + 60ms);
  ASSERT_TRUE(frame.has_value());
  EXPECT_EQ(frame->identity, identity(3U));
}

TEST(SteeringTargetScheduler, ReceiptBindsTokenBusBytesAndMonotonicTime)
{
  hw::SteeringTargetScheduler wrong_bus(config(), kStart);
  ASSERT_EQ(
    wrong_bus.request(identity(), kStart).result,
    hw::SteeringTargetRequestResult::kAccepted);
  auto frame = wrong_bus.take_due(kStart);
  ASSERT_TRUE(frame.has_value());
  EXPECT_EQ(
    wrong_bus.acknowledge_frame(
      frame->frame_token, hw::CanBusRole::kDriveLift,
      frame->frame, true, kStart),
    hw::SteeringTargetFrameAckResult::kRejected);
  EXPECT_TRUE(wrong_bus.fault_latched());

  hw::SteeringTargetScheduler changed_bytes(config(), kStart);
  ASSERT_EQ(
    changed_bytes.request(identity(), kStart).result,
    hw::SteeringTargetRequestResult::kAccepted);
  frame = changed_bytes.take_due(kStart);
  ASSERT_TRUE(frame.has_value());
  auto changed = frame->frame;
  changed.data[0] ^= 1U;
  EXPECT_EQ(
    changed_bytes.acknowledge_frame(
      frame->frame_token, frame->bus, changed, true, kStart),
    hw::SteeringTargetFrameAckResult::kRejected);
  EXPECT_TRUE(changed_bytes.fault_latched());

  hw::SteeringTargetScheduler time(config(), kStart);
  ASSERT_EQ(
    time.request(identity(), kStart).result,
    hw::SteeringTargetRequestResult::kAccepted);
  frame = time.take_due(kStart);
  ASSERT_TRUE(frame.has_value());
  EXPECT_EQ(
    time.acknowledge_frame(
      frame->frame_token, frame->bus, frame->frame, true, kStart - 1ns),
    hw::SteeringTargetFrameAckResult::kRejected);
  EXPECT_TRUE(time.fault_latched());
}

TEST(SteeringTargetScheduler, RejectsUnsafeConfigurationAndIdentityReplay)
{
  auto invalid = config();
  invalid.frame_gap = 0ns;
  EXPECT_THROW(
    static_cast<void>(hw::SteeringTargetScheduler(invalid, kStart)),
    std::invalid_argument);
  invalid = config();
  invalid.group_period = 3ms;
  EXPECT_THROW(
    static_cast<void>(hw::SteeringTargetScheduler(invalid, kStart)),
    std::invalid_argument);

  hw::SteeringTargetScheduler scheduler(config(), kStart);
  EXPECT_EQ(
    scheduler.request({0U, 1U, 0}, kStart).result,
    hw::SteeringTargetRequestResult::kRejectedInvalid);
  EXPECT_EQ(
    scheduler.request(identity(1U, 4000000), kStart).result,
    hw::SteeringTargetRequestResult::kRejectedInvalid);
  ASSERT_EQ(
    scheduler.request(identity(), kStart).result,
    hw::SteeringTargetRequestResult::kAccepted);
  EXPECT_EQ(
    scheduler.request(identity(1U, -1), kStart).result,
    hw::SteeringTargetRequestResult::kRejectedConflict);
  EXPECT_TRUE(scheduler.fault_latched());
}

TEST(SteeringTargetScheduler, TimePointOverflowFailsClosed)
{
  const auto start = hw::MonotonicTime::max() - 50ms;
  hw::SteeringTargetScheduler scheduler(config(), start);
  ASSERT_EQ(
    scheduler.request(identity(), start).result,
    hw::SteeringTargetRequestResult::kAccepted);
  auto frame = scheduler.take_due(start);
  ASSERT_TRUE(frame.has_value());
  ASSERT_EQ(
    scheduler.acknowledge_frame(
      frame->frame_token, frame->bus, frame->frame, true, start),
    hw::SteeringTargetFrameAckResult::kAccepted);
  frame = scheduler.take_due(start + 3ms);
  ASSERT_TRUE(frame.has_value());
  EXPECT_EQ(
    scheduler.acknowledge_frame(
      frame->frame_token, frame->bus, frame->frame, true, start + 3ms),
    hw::SteeringTargetFrameAckResult::kRejected);
  EXPECT_TRUE(scheduler.fault_latched());
}
