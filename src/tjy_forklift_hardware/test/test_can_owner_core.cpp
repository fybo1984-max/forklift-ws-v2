#include <gtest/gtest.h>

#include <chrono>

#include "tjy_forklift_hardware/can_owner_core.hpp"

namespace hw = tjy_forklift_hardware;
using namespace std::chrono_literals;

namespace
{

const hw::MonotonicTime kStart{};

hw::CanOwnerCoreConfig config()
{
  return {
    {100ms},
    {0U, {}},
    {3ms, 100ms, 60ms, 0},
    -4000000,
    4000000};
}

hw::LinkSnapshot link(hw::CanBusRole bus)
{
  return {bus, hw::CanLinkState::kErrorActive, {}};
}

hw::OwnerExternalGates ready_gates()
{
  return {true, true, true, true, 0U, 0U};
}

void make_ready(hw::CanOwnerCore & core)
{
  ASSERT_TRUE(core.observe_link(link(hw::CanBusRole::kDriveLift), kStart));
  ASSERT_TRUE(core.observe_link(link(hw::CanBusRole::kSteering), kStart));
  ASSERT_TRUE(core.observe_steering_feedback(55442, kStart));
  ASSERT_TRUE(core.arm_feedback_monitoring(kStart));
}

TEST(CanOwnerCore, ColdStartBootsSteeringKeepaliveUntilMeasuredSteering)
{
  auto cold = config();
  // Keep the drive/lift bus quiet after its first group so this test can
  // observe the steering bootstrap and hand-off without H2 interference.
  cold.parking.drive_lift_period = 600ms;
  hw::CanOwnerCore core(cold);
  auto decision = core.step(ready_gates(), kStart);
  EXPECT_EQ(decision.arbitration.kind, hw::DecisionKind::kPark);
  EXPECT_TRUE(decision.gates.dual_owner_ready);
  ASSERT_TRUE(decision.parking_frame.has_value());
  EXPECT_EQ(decision.parking_frame->bus, hw::CanBusRole::kDriveLift);
  EXPECT_EQ(decision.parking_frame->frame, hw::make_frame(0x080, {}));
  EXPECT_FALSE(decision.motion_intent_eligible);
  EXPECT_FALSE(decision.process_should_exit);

  ASSERT_TRUE(core.complete_parking_attempt(
      decision.parking_frame->token, decision.parking_frame->bus,
      decision.parking_frame->frame, true, kStart));
  decision = core.step(ready_gates(), kStart + 3ms);
  ASSERT_TRUE(decision.parking_frame.has_value());
  EXPECT_EQ(decision.parking_frame->bus, hw::CanBusRole::kDriveLift);
  EXPECT_EQ(decision.parking_frame->frame, hw::make_frame(0x308, {0, 0, 0, 0, 0, 0, 0, 0}));
  ASSERT_TRUE(core.complete_parking_attempt(
      decision.parking_frame->token, decision.parking_frame->bus,
      decision.parking_frame->frame, true, kStart + 3ms));
  decision = core.step(ready_gates(), kStart + 6ms);
  ASSERT_TRUE(decision.parking_frame.has_value());
  EXPECT_EQ(decision.parking_frame->bus, hw::CanBusRole::kDriveLift);
  EXPECT_EQ(decision.parking_frame->frame, hw::make_frame(0x208, {0, 0, 0x13, 0, 0, 0, 0, 0}));
  ASSERT_TRUE(core.complete_parking_attempt(
      decision.parking_frame->token, decision.parking_frame->bus,
      decision.parking_frame->frame, true, kStart + 6ms));

  // The drive/lift group is idle until its next period, so the steering bus
  // carries the 080# bootstrap keepalive: the steering controller reports
  // 0x18F only while that keepalive flows on the 1 M bus.
  decision = core.step(ready_gates(), kStart + 9ms);
  ASSERT_TRUE(decision.parking_frame.has_value());
  EXPECT_EQ(decision.parking_frame->bus, hw::CanBusRole::kSteering);
  EXPECT_EQ(decision.parking_frame->frame, hw::make_frame(0x080, {}));
  ASSERT_TRUE(core.complete_parking_attempt(
      decision.parking_frame->token, decision.parking_frame->bus,
      decision.parking_frame->frame, true, kStart + 9ms));

  // The first measured steering angle clears the bootstrap, and the next
  // steering frame is the H0 target carrying that measured raw value.
  ASSERT_TRUE(core.observe_steering_feedback(55442, kStart + 9ms));
  decision = core.step(ready_gates(), kStart + 109ms);
  ASSERT_TRUE(decision.parking_frame.has_value());
  EXPECT_EQ(decision.parking_frame->bus, hw::CanBusRole::kSteering);
  EXPECT_EQ(decision.parking_frame->frame, hw::build_steering_target(55442));
}

TEST(CanOwnerCore, FailedParkingSendLatchesHoldAndRetriesWithoutExit)
{
  hw::CanOwnerCore core(config());
  make_ready(core);
  auto decision = core.step(ready_gates(), kStart);
  ASSERT_TRUE(decision.parking_frame.has_value());
  ASSERT_EQ(decision.parking_frame->bus, hw::CanBusRole::kDriveLift);
  ASSERT_TRUE(
    core.complete_parking_attempt(
      decision.parking_frame->token, decision.parking_frame->bus,
      decision.parking_frame->frame, false, kStart));

  decision = core.step(ready_gates(), kStart);
  EXPECT_NE(decision.health.persistent_reasons & hw::kDriveSendFailure, 0U);
  EXPECT_NE(decision.gates.hard_hold_mask & hw::kHardwareHealthHold, 0U);
  EXPECT_FALSE(decision.motion_intent_eligible);
  EXPECT_FALSE(decision.process_should_exit);
  ASSERT_TRUE(decision.parking_frame.has_value());
  EXPECT_EQ(decision.parking_frame->bus, hw::CanBusRole::kSteering);
}

TEST(CanOwnerCore, OutstandingParkingFrameBlocksOtherwiseEligibleMotion)
{
  hw::CanOwnerCore core(config());
  make_ready(core);
  ASSERT_TRUE(core.set_authority(hw::ControlAuthority::kNavigation, 1U));

  auto decision = core.step(ready_gates(), kStart);
  ASSERT_TRUE(decision.parking_frame.has_value());
  ASSERT_TRUE(
    core.complete_parking_attempt(
      decision.parking_frame->token, decision.parking_frame->bus,
      decision.parking_frame->frame, true, kStart));

  // Once an H2 group has started, finish its remaining two frames before
  // issuing H0. This prevents any later nonzero H2 transaction from inheriting
  // a stranded parking prefix.
  decision = core.step(ready_gates(), kStart);
  EXPECT_FALSE(decision.parking_frame.has_value());
  EXPECT_FALSE(decision.motion_intent_eligible);
  decision = core.step(ready_gates(), kStart + 3ms);
  ASSERT_TRUE(decision.parking_frame.has_value());
  ASSERT_TRUE(
    core.complete_parking_attempt(
      decision.parking_frame->token, decision.parking_frame->bus,
      decision.parking_frame->frame, true, kStart + 3ms));
  decision = core.step(ready_gates(), kStart + 6ms);
  ASSERT_TRUE(decision.parking_frame.has_value());
  ASSERT_TRUE(
    core.complete_parking_attempt(
      decision.parking_frame->token, decision.parking_frame->bus,
      decision.parking_frame->frame, true, kStart + 6ms));

  // The next evaluation issues H0. A new intent may be accepted, but cannot
  // pass while that exact frame still has no synchronous send receipt.
  decision = core.step(ready_gates(), kStart + 6ms);
  ASSERT_TRUE(decision.parking_frame.has_value());
  const auto outstanding = *decision.parking_frame;
  const hw::IntentEnvelope intent{
    hw::IntentSource::kNavigation, 1U, 1U,
    hw::BaseMotionIntent{0.1, 0.0}};
  ASSERT_EQ(core.submit(intent, kStart + 7ms), hw::SubmitResult::kAccepted);
  decision = core.step(ready_gates(), kStart + 7ms);
  EXPECT_EQ(decision.arbitration.kind, hw::DecisionKind::kBaseMotion);
  EXPECT_FALSE(decision.motion_intent_eligible);

  ASSERT_TRUE(
    core.complete_parking_attempt(
      outstanding.token, outstanding.bus, outstanding.frame, true, kStart + 7ms));
  decision = core.step(ready_gates(), kStart + 10ms);
  ASSERT_TRUE(decision.parking_frame.has_value());
  ASSERT_TRUE(
    core.complete_parking_attempt(
      decision.parking_frame->token, decision.parking_frame->bus,
      decision.parking_frame->frame, true, kStart + 10ms));
  decision = core.step(ready_gates(), kStart + 11ms);
  EXPECT_EQ(decision.arbitration.kind, hw::DecisionKind::kBaseMotion);
  EXPECT_TRUE(decision.motion_intent_eligible);
}

TEST(CanOwnerCore, InvalidSteeringFeedbackFailsClosed)
{
  auto bounded = config();
  bounded.steering_hold_min_raw = -10;
  bounded.steering_hold_max_raw = 10;
  hw::CanOwnerCore core(bounded);
  EXPECT_FALSE(core.observe_steering_feedback(11, kStart));
  EXPECT_TRUE(core.core_fault_latched());
  const auto decision = core.step(ready_gates(), kStart);
  EXPECT_NE(decision.gates.hard_hold_mask & hw::kOwnerCoreFault, 0U);
  EXPECT_FALSE(decision.process_should_exit);
}

TEST(CanOwnerCore, ParkingReceiptBindsBusAndBytesAndNonparkingFailureEntersHealthHold)
{
  hw::CanOwnerCore wrong_receipt(config());
  make_ready(wrong_receipt);
  auto decision = wrong_receipt.step(ready_gates(), kStart);
  ASSERT_TRUE(decision.parking_frame.has_value());
  auto changed = decision.parking_frame->frame;
  changed.data[7] = 1U;
  EXPECT_FALSE(
    wrong_receipt.complete_parking_attempt(
      decision.parking_frame->token, decision.parking_frame->bus,
      changed, true, kStart));
  EXPECT_TRUE(wrong_receipt.core_fault_latched());
  decision = wrong_receipt.step(ready_gates(), kStart);
  EXPECT_NE(decision.health.persistent_reasons & hw::kDriveSendFailure, 0U);
  EXPECT_FALSE(decision.process_should_exit);

  hw::CanOwnerCore nonparking(config());
  make_ready(nonparking);
  EXPECT_TRUE(
    nonparking.record_nonparking_send_result(
      hw::CanBusRole::kDriveLift, false, kStart));
  decision = nonparking.step(ready_gates(), kStart);
  EXPECT_NE(decision.health.persistent_reasons & hw::kDriveSendFailure, 0U);
  EXPECT_NE(decision.gates.hard_hold_mask & hw::kHardwareHealthHold, 0U);
  EXPECT_FALSE(decision.process_should_exit);
}


TEST(CanOwnerCore, BusRestrictedSteeringPreparationStaysMotionEligible)
{
  hw::CanOwnerCore core(config());
  // Cold start exactly as the vehicle boots: links observed, feedback
  // monitoring not armed yet and no measured steering angle, so the steering
  // stream is still bootstrapping on the bare 080# keepalive.
  ASSERT_TRUE(core.observe_link(link(hw::CanBusRole::kDriveLift), kStart));
  ASSERT_TRUE(core.observe_link(link(hw::CanBusRole::kSteering), kStart));
  ASSERT_TRUE(core.set_authority(hw::ControlAuthority::kDocking, 1U));

  // Finish the first H2 parking group so no H2 frame is mid-flight.
  for (const auto at : {kStart, kStart + 3ms, kStart + 6ms}) {
    auto decision = core.step(ready_gates(), at);
    ASSERT_TRUE(decision.parking_frame.has_value());
    EXPECT_EQ(decision.parking_frame->bus, hw::CanBusRole::kDriveLift);
    ASSERT_TRUE(
      core.complete_parking_attempt(
        decision.parking_frame->token, decision.parking_frame->bus,
        decision.parking_frame->frame, true, at));
  }

  // The authority handoff cycle consumes the first intent; only the next
  // sequence may start the H0 cycle stream.
  const hw::IntentEnvelope intent{
    hw::IntentSource::kDocking, 1U, 1U,
    hw::SteeringPreparationIntent{0.25}};
  ASSERT_EQ(core.submit(intent, kStart + 7ms), hw::SubmitResult::kAccepted);
  auto decision = core.step(ready_gates(), kStart + 7ms, hw::CanBusRole::kDriveLift);
  EXPECT_EQ(decision.arbitration.kind, hw::DecisionKind::kPark);
  EXPECT_EQ(decision.arbitration.blocker, hw::DecisionBlocker::kAuthorityHandoff);

  // The send session restricts parking to drive/lift while one-shot startup
  // writes are pending; a steering-preparation arbitration must stay eligible
  // so the commanded H0 target group is not blocked by that restriction.
  const hw::IntentEnvelope admitted{
    hw::IntentSource::kDocking, 1U, 2U,
    hw::SteeringPreparationIntent{0.25}};
  ASSERT_EQ(core.submit(admitted, kStart + 8ms), hw::SubmitResult::kAccepted);
  decision = core.step(ready_gates(), kStart + 8ms, hw::CanBusRole::kDriveLift);
  EXPECT_EQ(decision.arbitration.kind, hw::DecisionKind::kSteeringPreparation);
  EXPECT_TRUE(decision.motion_intent_eligible);
  EXPECT_FALSE(decision.parking_frame.has_value());

  // A park arbitration under the same restriction must not become eligible.
  hw::CanOwnerCore parked(config());
  ASSERT_TRUE(parked.observe_link(link(hw::CanBusRole::kDriveLift), kStart));
  ASSERT_TRUE(parked.observe_link(link(hw::CanBusRole::kSteering), kStart));
  const auto park_decision =
    parked.step(ready_gates(), kStart, hw::CanBusRole::kDriveLift);
  EXPECT_EQ(park_decision.arbitration.kind, hw::DecisionKind::kPark);
  EXPECT_FALSE(park_decision.motion_intent_eligible);
  ASSERT_TRUE(park_decision.parking_frame.has_value());
  EXPECT_EQ(park_decision.parking_frame->bus, hw::CanBusRole::kDriveLift);
}

}  // namespace
