#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <limits>

#include "tjy_forklift_hardware/fork_height_controller.hpp"

namespace hw = tjy_forklift_hardware;
using namespace std::chrono_literals;

namespace
{

constexpr hw::MonotonicTime kStart{};

hw::ForkHeightControllerConfig config()
{
  return {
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
}

hw::ForkHeightAdmission admitted()
{
  return {true, true, true, true, true, true};
}

void expect_stopped(const hw::ForkHeightCommand & command)
{
  EXPECT_EQ(command.action, hw::DriveLiftAction::kStop);
  EXPECT_EQ(command.demand, 0U);
  EXPECT_FALSE(command.process_should_exit);
}

bool deliver_group(
  hw::ForkHeightController & controller, hw::DriveLiftAction action,
  bool success, hw::MonotonicTime completed_at, std::uint64_t token = 1U)
{
  const auto command = controller.step(admitted(), completed_at);
  const hw::DriveLiftCommandIdentity identity{
    command.authority_epoch, command.sequence, action, command.demand};
  const hw::DriveLiftGroupBinding binding{token, identity};
  if (!controller.bind_expected_group(binding, completed_at)) {
    return false;
  }
  return controller.accept_group_completion(
    {
      token, identity,
      success ? hw::DriveLiftGroupOutcome::kSucceeded :
      hw::DriveLiftGroupOutcome::kSendFailed,
      completed_at, static_cast<std::uint8_t>(success ? 3U : 0U), success});
}

}  // namespace

TEST(ForkHeightController, RaisesWithVerifiedDemandThenSettlesWithoutRepumping)
{
  hw::ForkHeightController controller(config());
  ASSERT_TRUE(controller.observe_height(0.190, 1U, kStart));
  ASSERT_EQ(
    controller.request({0.200, 0.005, 1U, 1U}, admitted(), kStart),
    hw::ForkHeightRequestResult::kAccepted);
  auto command = controller.step(admitted(), kStart);
  EXPECT_EQ(command.action, hw::DriveLiftAction::kLiftUp);
  EXPECT_EQ(command.demand, 32U);
  EXPECT_EQ(command.locked_direction, hw::ForkHeightDirection::kUp);
  ASSERT_TRUE(
    deliver_group(
      controller, hw::DriveLiftAction::kLiftUp, true, kStart + 1ms));

  ASSERT_TRUE(controller.observe_height(0.2001, 2U, kStart + 100ms));
  command = controller.step(admitted(), kStart + 100ms);
  EXPECT_EQ(command.state, hw::ForkHeightState::kSettling);
  expect_stopped(command);

  ASSERT_EQ(
    controller.request({0.200, 0.005, 1U, 2U}, admitted(), kStart + 240ms),
    hw::ForkHeightRequestResult::kLeaseRefreshed);
  ASSERT_TRUE(controller.observe_height(0.2001, 3U, kStart + 300ms));
  ASSERT_EQ(
    controller.request({0.200, 0.005, 1U, 3U}, admitted(), kStart + 480ms),
    hw::ForkHeightRequestResult::kLeaseRefreshed);
  ASSERT_TRUE(controller.observe_height(0.2002, 4U, kStart + 500ms));
  command = controller.step(admitted(), kStart + 600ms);
  EXPECT_EQ(command.state, hw::ForkHeightState::kSucceeded);
  EXPECT_TRUE(command.succeeded);
  EXPECT_TRUE(command.ever_commanded_motion);
  expect_stopped(command);
}

TEST(ForkHeightController, TransportRaisePreservesDownwardMarginAndRechecksSettledLoad)
{
  for (const double initial_height : {0.190, 0.19558, 0.1999}) {
    SCOPED_TRACE(initial_height);
    hw::ForkHeightController controller(config());
    ASSERT_TRUE(controller.observe_height(initial_height, 1U, kStart));
    ASSERT_EQ(controller.request({0.200, 0.005, 1U, 1U}, admitted(), kStart),
      hw::ForkHeightRequestResult::kAccepted);
    EXPECT_EQ(controller.step(admitted(), kStart).action, hw::DriveLiftAction::kLiftUp);
    ASSERT_TRUE(controller.observe_height(0.19995, 2U, kStart + 100ms));
    EXPECT_EQ(controller.step(admitted(), kStart + 100ms).action, hw::DriveLiftAction::kLiftUp);
    ASSERT_TRUE(controller.observe_height(0.2001, 3U, kStart + 200ms));
    const auto settled = controller.step(admitted(), kStart + 200ms);
    EXPECT_EQ(settled.state, hw::ForkHeightState::kSettling);
    expect_stopped(settled);
    // Passive settling consumes the existing acceptance margin without a
    // second pump cycle or a reversed lift direction in the same operation.
    ASSERT_TRUE(controller.observe_height(0.1998, 4U, kStart + 300ms));
    expect_stopped(controller.step(admitted(), kStart + 300ms));
  }
}

TEST(ForkHeightController, LowersWithLockedDirectionAndCanonicalTarget)
{
  hw::ForkHeightController controller(config());
  ASSERT_TRUE(controller.observe_height(0.106, 1U, kStart));
  ASSERT_EQ(
    controller.request({0.095721, 0.003, 8U, 1U}, admitted(), kStart),
    hw::ForkHeightRequestResult::kAccepted);
  EXPECT_EQ(controller.step(admitted(), kStart).action, hw::DriveLiftAction::kLiftDown);
  ASSERT_TRUE(
    deliver_group(
      controller, hw::DriveLiftAction::kLiftDown, true, kStart + 1ms));
  ASSERT_TRUE(controller.observe_height(0.098, 2U, kStart + 100ms));
  EXPECT_EQ(controller.step(admitted(), kStart + 100ms).state, hw::ForkHeightState::kSettling);
  expect_stopped(controller.step(admitted(), kStart + 100ms));
}

TEST(ForkHeightController, RejectsNonCanonicalTargetLooseToleranceAndIncompleteAdmission)
{
  hw::ForkHeightController controller(config());
  ASSERT_TRUE(controller.observe_height(0.100, 1U, kStart));
  EXPECT_EQ(
    controller.request({0.150, 0.003, 1U, 1U}, admitted(), kStart),
    hw::ForkHeightRequestResult::kRejectedInvalidRequest);
  EXPECT_EQ(
    controller.request({0.200, 0.006, 1U, 1U}, admitted(), kStart),
    hw::ForkHeightRequestResult::kRejectedInvalidRequest);
  auto blocked = admitted();
  blocked.stationary = false;
  EXPECT_EQ(
    controller.request({0.200, 0.005, 1U, 1U}, blocked, kStart),
    hw::ForkHeightRequestResult::kRejectedAdmission);
  EXPECT_EQ(controller.state(), hw::ForkHeightState::kIdle);
  expect_stopped(controller.step(admitted(), kStart));
}

TEST(ForkHeightController, ExactFreshnessBoundaryAndMotionTimeoutFailClosed)
{
  hw::ForkHeightController stale(config());
  ASSERT_TRUE(stale.observe_height(0.190, 1U, kStart));
  ASSERT_EQ(
    stale.request({0.200, 0.005, 1U, 1U}, admitted(), kStart),
    hw::ForkHeightRequestResult::kAccepted);
  auto held = stale.step(admitted(), kStart + 250ms);
  EXPECT_EQ(held.state, hw::ForkHeightState::kManualReviewHold);
  EXPECT_EQ(held.fault, hw::ForkHeightFault::kFeedbackStale);
  expect_stopped(held);
  EXPECT_EQ(
    stale.request({0.200, 0.005, 2U, 1U}, admitted(), kStart + 251ms),
    hw::ForkHeightRequestResult::kRejectedReviewRequired);

  auto timeout_config = config();
  timeout_config.motion_timeout = 1s;
  hw::ForkHeightController timed_out(timeout_config);
  ASSERT_TRUE(timed_out.observe_height(0.190, 1U, kStart));
  ASSERT_EQ(
    timed_out.request({0.200, 0.005, 1U, 1U}, admitted(), kStart),
    hw::ForkHeightRequestResult::kAccepted);
  ASSERT_TRUE(
    deliver_group(
      timed_out, hw::DriveLiftAction::kLiftUp, true, kStart));
  for (std::uint64_t revision = 2U; revision <= 5U; ++revision) {
    const auto offset = std::chrono::milliseconds(200 * (revision - 1U));
    ASSERT_TRUE(timed_out.observe_height(0.191, revision, kStart + offset));
    ASSERT_EQ(
      timed_out.request({0.200, 0.005, 1U, revision}, admitted(), kStart + offset),
      hw::ForkHeightRequestResult::kLeaseRefreshed);
  }
  held = timed_out.step(admitted(), kStart + 1s);
  EXPECT_EQ(held.fault, hw::ForkHeightFault::kMotionTimeout);
  expect_stopped(held);
}

TEST(ForkHeightController, FeedbackGapCannotBeHiddenByTheNextValidFrame)
{
  hw::ForkHeightController before_boundary(config());
  ASSERT_TRUE(before_boundary.observe_height(0.190, 1U, kStart));
  ASSERT_EQ(
    before_boundary.request({0.200, 0.005, 1U, 1U}, admitted(), kStart),
    hw::ForkHeightRequestResult::kAccepted);
  EXPECT_TRUE(before_boundary.observe_height(0.191, 2U, kStart + 249ms));
  EXPECT_EQ(
    before_boundary.step(admitted(), kStart + 249ms).action,
    hw::DriveLiftAction::kLiftUp);

  hw::ForkHeightController at_boundary(config());
  ASSERT_TRUE(at_boundary.observe_height(0.190, 1U, kStart));
  ASSERT_EQ(
    at_boundary.request({0.200, 0.005, 1U, 1U}, admitted(), kStart),
    hw::ForkHeightRequestResult::kAccepted);
  EXPECT_FALSE(at_boundary.observe_height(0.191, 2U, kStart + 250ms));
  auto held = at_boundary.step(admitted(), kStart + 250ms);
  EXPECT_EQ(held.fault, hw::ForkHeightFault::kFeedbackStale);
  expect_stopped(held);

  hw::ForkHeightController after_boundary(config());
  ASSERT_TRUE(after_boundary.observe_height(0.190, 1U, kStart));
  ASSERT_EQ(
    after_boundary.request({0.200, 0.005, 1U, 1U}, admitted(), kStart),
    hw::ForkHeightRequestResult::kAccepted);
  EXPECT_FALSE(after_boundary.observe_height(0.191, 2U, kStart + 251ms));
  held = after_boundary.step(admitted(), kStart + 251ms);
  EXPECT_EQ(held.fault, hw::ForkHeightFault::kFeedbackStale);
  expect_stopped(held);
}

TEST(ForkHeightController, OvershootNeverSelectsTheOppositePumpDirection)
{
  hw::ForkHeightController up(config());
  ASSERT_TRUE(up.observe_height(0.190, 1U, kStart));
  ASSERT_EQ(
    up.request({0.200, 0.005, 1U, 1U}, admitted(), kStart),
    hw::ForkHeightRequestResult::kAccepted);
  ASSERT_TRUE(deliver_group(up, hw::DriveLiftAction::kLiftUp, true, kStart));
  ASSERT_FALSE(up.observe_height(0.206, 2U, kStart + 20ms));
  auto held = up.step(admitted(), kStart + 20ms);
  EXPECT_EQ(held.fault, hw::ForkHeightFault::kOvershoot);
  expect_stopped(held);

  hw::ForkHeightController down(config());
  ASSERT_TRUE(down.observe_height(0.106, 1U, kStart));
  ASSERT_EQ(
    down.request({0.095721, 0.003, 1U, 1U}, admitted(), kStart),
    hw::ForkHeightRequestResult::kAccepted);
  ASSERT_TRUE(deliver_group(down, hw::DriveLiftAction::kLiftDown, true, kStart));
  ASSERT_FALSE(down.observe_height(0.092, 2U, kStart + 20ms));
  held = down.step(admitted(), kStart + 20ms);
  EXPECT_EQ(held.fault, hw::ForkHeightFault::kOvershoot);
  expect_stopped(held);
}

TEST(ForkHeightController, SettleMovementResetsWindowButNeverRestartsPump)
{
  hw::ForkHeightController controller(config());
  ASSERT_TRUE(controller.observe_height(0.190, 1U, kStart));
  ASSERT_EQ(
    controller.request({0.200, 0.005, 1U, 1U}, admitted(), kStart),
    hw::ForkHeightRequestResult::kAccepted);
  ASSERT_TRUE(
    deliver_group(
      controller, hw::DriveLiftAction::kLiftUp, true, kStart));
  ASSERT_TRUE(controller.observe_height(0.2001, 2U, kStart + 100ms));
  ASSERT_EQ(
    controller.request({0.200, 0.005, 1U, 2U}, admitted(), kStart + 240ms),
    hw::ForkHeightRequestResult::kLeaseRefreshed);
  ASSERT_TRUE(controller.observe_height(0.2031, 3U, kStart + 300ms));
  auto command = controller.step(admitted(), kStart + 300ms);
  EXPECT_EQ(command.state, hw::ForkHeightState::kSettling);
  expect_stopped(command);
  ASSERT_EQ(
    controller.request({0.200, 0.005, 1U, 3U}, admitted(), kStart + 480ms),
    hw::ForkHeightRequestResult::kLeaseRefreshed);
  ASSERT_TRUE(controller.observe_height(0.2033, 4U, kStart + 500ms));
  ASSERT_TRUE(controller.observe_height(0.2035, 5U, kStart + 700ms));
  ASSERT_EQ(
    controller.request({0.200, 0.005, 1U, 4U}, admitted(), kStart + 720ms),
    hw::ForkHeightRequestResult::kLeaseRefreshed);
  command = controller.step(admitted(), kStart + 800ms);
  EXPECT_EQ(command.state, hw::ForkHeightState::kSucceeded);
  expect_stopped(command);

  hw::ForkHeightController asymmetric(config());
  ASSERT_TRUE(asymmetric.observe_height(0.190, 1U, kStart));
  ASSERT_EQ(
    asymmetric.request({0.200, 0.005, 1U, 1U}, admitted(), kStart),
    hw::ForkHeightRequestResult::kAccepted);
  ASSERT_TRUE(asymmetric.observe_height(0.2001, 2U, kStart + 100ms));
  // Once the pump has stopped, the admitted +10 mm settle band is wider than
  // the +5 mm control band. A stable passive drift remains stopped; it never
  // causes a reverse command.
  ASSERT_TRUE(asymmetric.observe_height(0.206, 3U, kStart + 120ms));
  command = asymmetric.step(admitted(), kStart + 120ms);
  EXPECT_EQ(command.state, hw::ForkHeightState::kSettling);
  expect_stopped(command);

  hw::ForkHeightController drift(config());
  ASSERT_TRUE(drift.observe_height(0.190, 1U, kStart));
  ASSERT_EQ(
    drift.request({0.200, 0.005, 1U, 1U}, admitted(), kStart),
    hw::ForkHeightRequestResult::kAccepted);
  ASSERT_TRUE(drift.observe_height(0.2001, 2U, kStart + 100ms));
  ASSERT_FALSE(drift.observe_height(0.194, 3U, kStart + 120ms));
  command = drift.step(admitted(), kStart + 120ms);
  EXPECT_EQ(command.state, hw::ForkHeightState::kManualReviewHold);
  expect_stopped(command);
}

TEST(ForkHeightController, SlowCumulativeSettleDriftCannotDeclareStable)
{
  // Every 100 ms sample moves less than 2 mm, but the window moves 3.6 mm.
  // This remains inside the transport band and must restart stability timing,
  // without repumping or reversing the lift direction.
  hw::ForkHeightController controller(config());
  ASSERT_TRUE(controller.observe_height(0.200, 1U, kStart));
  ASSERT_EQ(controller.request({0.200, 0.005, 1U, 1U}, admitted(), kStart),
    hw::ForkHeightRequestResult::kAlreadyAtTarget);
  for (unsigned i = 1; i <= 5; ++i) {
    const auto now = kStart + i * 100ms;
    ASSERT_TRUE(controller.observe_height(0.200 - std::min(i, 4U) * 0.0009, i + 1U, now));
    ASSERT_EQ(controller.request({0.200, 0.005, 1U, i + 1U}, admitted(), now),
      hw::ForkHeightRequestResult::kLeaseRefreshed);
    const auto command = controller.step(admitted(), now);
    EXPECT_EQ(command.state, hw::ForkHeightState::kSettling);
    expect_stopped(command);
  }
  for (unsigned i = 6; i <= 8; ++i) {
    const auto now = kStart + i * 100ms;
    ASSERT_TRUE(controller.observe_height(0.1964, i + 1U, now));
    ASSERT_EQ(controller.request({0.200, 0.005, 1U, i + 1U}, admitted(), now),
      hw::ForkHeightRequestResult::kLeaseRefreshed);
    const auto command = controller.step(admitted(), now);
    EXPECT_EQ(command.state, i < 8U ? hw::ForkHeightState::kSettling :
      hw::ForkHeightState::kSucceeded);
    expect_stopped(command);
  }
}

TEST(ForkHeightController, SequenceRefreshCannotRetargetOrRestartCompletedOperation)
{
  hw::ForkHeightController controller(config());
  ASSERT_TRUE(controller.observe_height(0.190, 1U, kStart));
  ASSERT_EQ(
    controller.request({0.200, 0.005, 5U, 10U}, admitted(), kStart),
    hw::ForkHeightRequestResult::kAccepted);
  EXPECT_EQ(
    controller.request({0.200, 0.005, 5U, 10U}, admitted(), kStart),
    hw::ForkHeightRequestResult::kIdempotent);
  EXPECT_EQ(
    controller.request({0.200, 0.005, 5U, 11U}, admitted(), kStart),
    hw::ForkHeightRequestResult::kLeaseRefreshed);
  EXPECT_EQ(
    controller.request({0.095721, 0.003, 5U, 12U}, admitted(), kStart),
    hw::ForkHeightRequestResult::kRejectedReviewRequired);
  EXPECT_EQ(controller.fault(), hw::ForkHeightFault::kRequestConflict);
  expect_stopped(controller.step(admitted(), kStart));
}

TEST(ForkHeightController, OperationalHoldNeedsNewSequenceAndFreshAdmissionToResume)
{
  hw::ForkHeightController controller(config());
  ASSERT_TRUE(controller.observe_height(0.190, 1U, kStart));
  ASSERT_EQ(
    controller.request({0.200, 0.005, 2U, 1U}, admitted(), kStart),
    hw::ForkHeightRequestResult::kAccepted);
  ASSERT_TRUE(
    controller.enter_operational_hold(
      hw::ForkHeightOperationalHoldReason::kObstacle, kStart + 10ms));
  expect_stopped(controller.step(admitted(), kStart + 10ms));

  auto blocked = admitted();
  blocked.safety_permit_fresh = false;
  blocked.reversible_hold_reason = hw::ForkHeightOperationalHoldReason::kSafetyGate;
  EXPECT_EQ(
    controller.request({0.200, 0.005, 2U, 2U}, blocked, kStart + 20ms),
    hw::ForkHeightRequestResult::kLeaseRefreshed);
  EXPECT_EQ(controller.state(), hw::ForkHeightState::kOperationalHold);
  EXPECT_EQ(
    controller.request({0.200, 0.005, 2U, 2U}, admitted(), kStart + 30ms),
    hw::ForkHeightRequestResult::kIdempotent);
  EXPECT_EQ(controller.state(), hw::ForkHeightState::kOperationalHold);
  EXPECT_EQ(
    controller.request({0.200, 0.005, 2U, 3U}, admitted(), kStart + 40ms),
    hw::ForkHeightRequestResult::kLeaseRefreshed);
  EXPECT_EQ(controller.state(), hw::ForkHeightState::kMovingUp);
  EXPECT_EQ(controller.step(admitted(), kStart + 40ms).action, hw::DriveLiftAction::kLiftUp);
}

TEST(ForkHeightController, HoldReclassifiesLatestHeightBeforeAnyResume)
{
  hw::ForkHeightController reached(config());
  ASSERT_TRUE(reached.observe_height(0.190, 1U, kStart));
  ASSERT_EQ(
    reached.request({0.200, 0.005, 1U, 1U}, admitted(), kStart),
    hw::ForkHeightRequestResult::kAccepted);
  ASSERT_TRUE(
    reached.enter_operational_hold(
      hw::ForkHeightOperationalHoldReason::kObstacle, kStart + 10ms));
  ASSERT_TRUE(reached.observe_height(0.200, 2U, kStart + 20ms));
  ASSERT_EQ(
    reached.request({0.200, 0.005, 1U, 2U}, admitted(), kStart + 30ms),
    hw::ForkHeightRequestResult::kLeaseRefreshed);
  auto stopped = reached.step(admitted(), kStart + 30ms);
  EXPECT_EQ(stopped.state, hw::ForkHeightState::kSettling);
  expect_stopped(stopped);

  hw::ForkHeightController up_overshoot(config());
  ASSERT_TRUE(up_overshoot.observe_height(0.190, 1U, kStart));
  ASSERT_EQ(
    up_overshoot.request({0.200, 0.005, 1U, 1U}, admitted(), kStart),
    hw::ForkHeightRequestResult::kAccepted);
  ASSERT_TRUE(
    up_overshoot.enter_operational_hold(
      hw::ForkHeightOperationalHoldReason::kObstacle, kStart + 10ms));
  EXPECT_FALSE(up_overshoot.observe_height(0.206, 2U, kStart + 20ms));
  EXPECT_EQ(up_overshoot.fault(), hw::ForkHeightFault::kOvershoot);

  hw::ForkHeightController down_overshoot(config());
  ASSERT_TRUE(down_overshoot.observe_height(0.106, 1U, kStart));
  ASSERT_EQ(
    down_overshoot.request({0.095721, 0.003, 1U, 1U}, admitted(), kStart),
    hw::ForkHeightRequestResult::kAccepted);
  ASSERT_TRUE(
    down_overshoot.enter_operational_hold(
      hw::ForkHeightOperationalHoldReason::kSafetyGate, kStart + 10ms));
  EXPECT_FALSE(down_overshoot.observe_height(0.092, 2U, kStart + 20ms));
  EXPECT_EQ(down_overshoot.fault(), hw::ForkHeightFault::kOvershoot);

  hw::ForkHeightController settling_drift(config());
  ASSERT_TRUE(settling_drift.observe_height(0.200, 1U, kStart));
  ASSERT_EQ(
    settling_drift.request({0.200, 0.005, 1U, 1U}, admitted(), kStart),
    hw::ForkHeightRequestResult::kAlreadyAtTarget);
  ASSERT_TRUE(
    settling_drift.enter_operational_hold(
      hw::ForkHeightOperationalHoldReason::kSafetyGate, kStart + 10ms));
  EXPECT_FALSE(settling_drift.observe_height(0.194, 2U, kStart + 20ms));
  EXPECT_EQ(settling_drift.fault(), hw::ForkHeightFault::kOvershoot);
}

TEST(ForkHeightController, ActiveMalformedReplayOrEpochChangeLatchesStop)
{
  const auto expect_conflict = [](const hw::ForkHeightRequest & conflicting) {
      hw::ForkHeightController controller(config());
      EXPECT_TRUE(controller.observe_height(0.190, 1U, kStart));
      EXPECT_EQ(
        controller.request({0.200, 0.005, 7U, 10U}, admitted(), kStart),
        hw::ForkHeightRequestResult::kAccepted);
      EXPECT_EQ(
        controller.request(conflicting, admitted(), kStart + 1ms),
        hw::ForkHeightRequestResult::kRejectedReviewRequired);
      EXPECT_EQ(controller.fault(), hw::ForkHeightFault::kRequestConflict);
      expect_stopped(controller.step(admitted(), kStart + 1ms));
    };

  expect_conflict({0.150, 0.003, 7U, 11U});
  expect_conflict({0.200, 0.006, 7U, 11U});
  expect_conflict({0.200, 0.005, 7U, 9U});
  expect_conflict({0.200, 0.005, 8U, 1U});
}

TEST(ForkHeightController, IntentAndAdmissionAreSupervisedEveryCycle)
{
  hw::ForkHeightController expired(config());
  ASSERT_TRUE(expired.observe_height(0.190, 1U, kStart));
  ASSERT_EQ(
    expired.request({0.200, 0.005, 1U, 1U}, admitted(), kStart),
    hw::ForkHeightRequestResult::kAccepted);
  ASSERT_TRUE(expired.observe_height(0.191, 2U, kStart + 240ms));
  auto held = expired.step(admitted(), kStart + 250ms);
  EXPECT_EQ(held.state, hw::ForkHeightState::kOperationalHold);
  ASSERT_TRUE(held.operational_hold_reason.has_value());
  EXPECT_EQ(
    *held.operational_hold_reason,
    hw::ForkHeightOperationalHoldReason::kIntentLease);
  expect_stopped(held);
  ASSERT_EQ(
    expired.request({0.200, 0.005, 1U, 2U}, admitted(), kStart + 260ms),
    hw::ForkHeightRequestResult::kLeaseRefreshed);
  EXPECT_EQ(
    expired.step(admitted(), kStart + 260ms).action,
    hw::DriveLiftAction::kLiftUp);

  hw::ForkHeightController reversible(config());
  ASSERT_TRUE(reversible.observe_height(0.190, 1U, kStart));
  ASSERT_EQ(
    reversible.request({0.200, 0.005, 1U, 1U}, admitted(), kStart),
    hw::ForkHeightRequestResult::kAccepted);
  auto gate_hold = admitted();
  gate_hold.reversible_hold_reason = hw::ForkHeightOperationalHoldReason::kSafetyGate;
  held = reversible.step(gate_hold, kStart + 10ms);
  EXPECT_EQ(held.state, hw::ForkHeightState::kOperationalHold);
  EXPECT_EQ(held.operational_hold_reason, gate_hold.reversible_hold_reason);
  expect_stopped(held);

  hw::ForkHeightController irreversible(config());
  ASSERT_TRUE(irreversible.observe_height(0.190, 1U, kStart));
  ASSERT_EQ(
    irreversible.request({0.200, 0.005, 1U, 1U}, admitted(), kStart),
    hw::ForkHeightRequestResult::kAccepted);
  auto faulted = admitted();
  faulted.irreversible_fault = true;
  held = irreversible.step(faulted, kStart + 10ms);
  EXPECT_EQ(held.state, hw::ForkHeightState::kManualReviewHold);
  EXPECT_EQ(held.fault, hw::ForkHeightFault::kHardwareFault);
  expect_stopped(held);
}

TEST(ForkHeightController, RequestEventCannotSwallowATransientAdmissionFailure)
{
  hw::ForkHeightController irreversible(config());
  ASSERT_TRUE(irreversible.observe_height(0.190, 1U, kStart));
  ASSERT_EQ(
    irreversible.request({0.200, 0.005, 1U, 1U}, admitted(), kStart),
    hw::ForkHeightRequestResult::kAccepted);
  auto faulted = admitted();
  faulted.irreversible_fault = true;
  EXPECT_EQ(
    irreversible.request({0.200, 0.005, 1U, 2U}, faulted, kStart + 1ms),
    hw::ForkHeightRequestResult::kRejectedReviewRequired);
  EXPECT_EQ(irreversible.fault(), hw::ForkHeightFault::kHardwareFault);
  expect_stopped(irreversible.step(admitted(), kStart + 1ms));

  hw::ForkHeightController reversible(config());
  ASSERT_TRUE(reversible.observe_height(0.190, 1U, kStart));
  ASSERT_EQ(
    reversible.request({0.200, 0.005, 1U, 1U}, admitted(), kStart),
    hw::ForkHeightRequestResult::kAccepted);
  auto obstacle = admitted();
  obstacle.reversible_hold_reason = hw::ForkHeightOperationalHoldReason::kObstacle;
  EXPECT_EQ(
    reversible.request({0.200, 0.005, 1U, 2U}, obstacle, kStart + 1ms),
    hw::ForkHeightRequestResult::kLeaseRefreshed);
  auto held = reversible.step(admitted(), kStart + 1ms);
  EXPECT_EQ(held.state, hw::ForkHeightState::kOperationalHold);
  expect_stopped(held);

  hw::ForkHeightController unclassified(config());
  ASSERT_TRUE(unclassified.observe_height(0.190, 1U, kStart));
  ASSERT_EQ(
    unclassified.request({0.200, 0.005, 1U, 1U}, admitted(), kStart),
    hw::ForkHeightRequestResult::kAccepted);
  auto missing_gate = admitted();
  missing_gate.controller_fault_clear = false;
  EXPECT_EQ(
    unclassified.request({0.200, 0.005, 1U, 2U}, missing_gate, kStart + 1ms),
    hw::ForkHeightRequestResult::kRejectedReviewRequired);
  EXPECT_EQ(unclassified.fault(), hw::ForkHeightFault::kHardwareFault);

  hw::ForkHeightController precedence(config());
  ASSERT_TRUE(precedence.observe_height(0.190, 1U, kStart));
  ASSERT_EQ(
    precedence.request({0.200, 0.005, 1U, 1U}, admitted(), kStart),
    hw::ForkHeightRequestResult::kAccepted);
  auto contradictory = admitted();
  contradictory.reversible_hold_reason = hw::ForkHeightOperationalHoldReason::kObstacle;
  contradictory.irreversible_fault = true;
  EXPECT_EQ(
    precedence.request({0.200, 0.005, 1U, 2U}, contradictory, kStart + 1ms),
    hw::ForkHeightRequestResult::kRejectedReviewRequired);
  EXPECT_EQ(precedence.fault(), hw::ForkHeightFault::kHardwareFault);
}

TEST(ForkHeightController, EqualSequenceDoesNotRenewTheIntentLease)
{
  hw::ForkHeightController controller(config());
  ASSERT_TRUE(controller.observe_height(0.190, 1U, kStart));
  ASSERT_EQ(
    controller.request({0.200, 0.005, 1U, 1U}, admitted(), kStart),
    hw::ForkHeightRequestResult::kAccepted);
  ASSERT_TRUE(controller.observe_height(0.191, 2U, kStart + 240ms));
  EXPECT_EQ(
    controller.request({0.200, 0.005, 1U, 1U}, admitted(), kStart + 249ms),
    hw::ForkHeightRequestResult::kIdempotent);
  const auto held = controller.step(admitted(), kStart + 250ms);
  EXPECT_EQ(held.state, hw::ForkHeightState::kOperationalHold);
  EXPECT_EQ(
    held.operational_hold_reason,
    hw::ForkHeightOperationalHoldReason::kIntentLease);
  expect_stopped(held);
}

TEST(ForkHeightController, SendFailureAndCancelAfterMotionLatchManualReview)
{
  hw::ForkHeightController failed(config());
  ASSERT_TRUE(failed.observe_height(0.190, 1U, kStart));
  ASSERT_EQ(
    failed.request({0.200, 0.005, 1U, 1U}, admitted(), kStart),
    hw::ForkHeightRequestResult::kAccepted);
  EXPECT_FALSE(
    deliver_group(
      failed, hw::DriveLiftAction::kLiftUp, false, kStart + 1ms));
  EXPECT_EQ(failed.fault(), hw::ForkHeightFault::kSendFailure);
  expect_stopped(failed.step(admitted(), kStart + 1ms));

  hw::ForkHeightController cancelled(config());
  ASSERT_TRUE(cancelled.observe_height(0.190, 1U, kStart));
  ASSERT_EQ(
    cancelled.request({0.200, 0.005, 1U, 1U}, admitted(), kStart),
    hw::ForkHeightRequestResult::kAccepted);
  ASSERT_TRUE(
    deliver_group(
      cancelled, hw::DriveLiftAction::kLiftUp, true, kStart + 1ms));
  EXPECT_FALSE(cancelled.cancel(1U, kStart + 2ms));
  EXPECT_EQ(cancelled.fault(), hw::ForkHeightFault::kCancelledAfterMotion);
  expect_stopped(cancelled.step(admitted(), kStart + 2ms));

  hw::ForkHeightController wrong_group(config());
  ASSERT_TRUE(wrong_group.observe_height(0.190, 1U, kStart));
  ASSERT_EQ(
    wrong_group.request({0.200, 0.005, 1U, 1U}, admitted(), kStart),
    hw::ForkHeightRequestResult::kAccepted);
  EXPECT_FALSE(
    deliver_group(
      wrong_group, hw::DriveLiftAction::kStop, true, kStart + 1ms));
  EXPECT_EQ(wrong_group.fault(), hw::ForkHeightFault::kHardwareFault);
}

TEST(ForkHeightController, ExactGroupBindingClassifiesAbortAndRejectsStaleCompletion)
{
  const auto prepare = [](hw::ForkHeightController & controller, std::uint64_t token) {
      EXPECT_TRUE(controller.observe_height(0.190, 1U, kStart));
      EXPECT_EQ(
        controller.request({0.200, 0.005, 4U, 7U}, admitted(), kStart),
        hw::ForkHeightRequestResult::kAccepted);
      const hw::DriveLiftGroupBinding binding{
        token, {4U, 7U, hw::DriveLiftAction::kLiftUp, 32U}};
      EXPECT_TRUE(controller.bind_expected_group(binding, kStart));
      return binding;
    };

  hw::ForkHeightController before(config());
  const auto before_binding = prepare(before, 10U);
  ASSERT_TRUE(
    before.enter_operational_hold(
      hw::ForkHeightOperationalHoldReason::kObstacle, kStart + 1ms));
  EXPECT_TRUE(
    before.accept_group_completion(
  {
    before_binding.group_token, before_binding.identity,
    hw::DriveLiftGroupOutcome::kAbortedBeforeAction,
    kStart + 1ms, 1U, false}));
  EXPECT_FALSE(before.expected_group().has_value());
  EXPECT_FALSE(before.step(admitted(), kStart + 1ms).ever_commanded_motion);

  hw::ForkHeightController after(config());
  const auto after_binding = prepare(after, 11U);
  ASSERT_TRUE(
    after.enter_operational_hold(
      hw::ForkHeightOperationalHoldReason::kObstacle, kStart + 1ms));
  EXPECT_FALSE(
    after.accept_group_completion(
  {
    after_binding.group_token, after_binding.identity,
    hw::DriveLiftGroupOutcome::kAbortedAfterAction,
    kStart + 1ms, 1U, true}));
  EXPECT_EQ(after.state(), hw::ForkHeightState::kManualReviewHold);
  EXPECT_EQ(after.fault(), hw::ForkHeightFault::kHardwareFault);

  hw::ForkHeightController stale(config());
  const auto stale_binding = prepare(stale, 12U);
  EXPECT_FALSE(
    stale.accept_group_completion(
  {
    stale_binding.group_token + 1U, stale_binding.identity,
    hw::DriveLiftGroupOutcome::kSucceeded,
    kStart + 1ms, 3U, true}));
  EXPECT_EQ(stale.state(), hw::ForkHeightState::kManualReviewHold);
}

TEST(ForkHeightController, InvalidFeedbackOrderAndTimeNeverClearAutomatically)
{
  hw::ForkHeightController revision(config());
  ASSERT_TRUE(revision.observe_height(0.190, 4U, kStart));
  ASSERT_FALSE(revision.observe_height(0.191, 4U, kStart + 1ms));
  EXPECT_EQ(revision.fault(), hw::ForkHeightFault::kFeedbackRevisionRegression);
  EXPECT_FALSE(revision.observe_height(0.191, 5U, kStart + 2ms));
  EXPECT_EQ(revision.state(), hw::ForkHeightState::kManualReviewHold);

  hw::ForkHeightController time(config());
  ASSERT_TRUE(time.observe_height(0.190, 1U, kStart + 10ms));
  EXPECT_FALSE(time.observe_height(0.191, 2U, kStart + 9ms));
  EXPECT_EQ(time.fault(), hw::ForkHeightFault::kTimeRegression);
  expect_stopped(time.step(admitted(), kStart + 10ms));

  hw::ForkHeightController invalid(config());
  EXPECT_FALSE(
    invalid.observe_height(
      std::numeric_limits<double>::quiet_NaN(), 1U, kStart));
  EXPECT_EQ(invalid.fault(), hw::ForkHeightFault::kFeedbackOutOfRange);
}

TEST(ForkHeightController, AlreadyAtTargetNeverCommandsMotion)
{
  hw::ForkHeightController controller(config());
  ASSERT_TRUE(controller.observe_height(0.200, 1U, kStart));
  EXPECT_EQ(
    controller.request({0.200, 0.005, 1U, 1U}, admitted(), kStart),
    hw::ForkHeightRequestResult::kAlreadyAtTarget);
  expect_stopped(controller.step(admitted(), kStart));
  ASSERT_TRUE(controller.observe_height(0.200, 2U, kStart + 200ms));
  ASSERT_EQ(
    controller.request({0.200, 0.005, 1U, 2U}, admitted(), kStart + 240ms),
    hw::ForkHeightRequestResult::kLeaseRefreshed);
  ASSERT_TRUE(controller.observe_height(0.200, 3U, kStart + 400ms));
  ASSERT_EQ(
    controller.request({0.200, 0.005, 1U, 3U}, admitted(), kStart + 480ms),
    hw::ForkHeightRequestResult::kLeaseRefreshed);
  auto command = controller.step(admitted(), kStart + 500ms);
  EXPECT_TRUE(command.succeeded);
  EXPECT_FALSE(command.ever_commanded_motion);
  expect_stopped(command);
}

TEST(ForkHeightController, RejectsUnsafeConfiguration)
{
  auto invalid = config();
  invalid.lift_up_demand = 0U;
  EXPECT_THROW(hw::ForkHeightController{invalid}, std::invalid_argument);
  invalid = config();
  invalid.settle_duration = 31s;
  EXPECT_THROW(hw::ForkHeightController{invalid}, std::invalid_argument);
  invalid = config();
  invalid.settle_stability_delta_m = 0.004;
  EXPECT_THROW(hw::ForkHeightController{invalid}, std::invalid_argument);
  invalid = config();
  invalid.lift_down_demand = 256U;
  EXPECT_THROW(hw::ForkHeightController{invalid}, std::invalid_argument);
  invalid = config();
  invalid.intent_timeout = 0ms;
  EXPECT_THROW(hw::ForkHeightController{invalid}, std::invalid_argument);
}
