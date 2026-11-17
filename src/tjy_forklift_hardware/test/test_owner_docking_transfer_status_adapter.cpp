#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <variant>

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_hardware/hardware_runtime_config.hpp"
#include "tjy_forklift_hardware/owner_docking_transfer_status_adapter.hpp"

namespace
{

using Adapter = tjy_forklift_hardware::OwnerDockingTransferStatusAdapter;
using Binding = tjy_forklift_hardware::OwnerDockingTransferBinding;
using Operation = tjy_forklift_hardware::OwnerDockingTransferOperation;
using State = tjy_forklift_hardware::OwnerDockingTransferStatusState;
using Cycle = tjy_forklift_hardware::CanOwnerRuntimeCycle;
using TimePoint = Adapter::TimePoint;

TimePoint at_ms(std::int64_t value)
{
  return TimePoint{} + std::chrono::milliseconds(value);
}

tjy_forklift_hardware::HardwareRuntimeConfig runtime_config()
{
  return tjy_forklift_hardware::make_hardware_runtime_config(
    tjy_forklift_config::parse_vehicle_configuration_file(
      TJY_VEHICLE_CONFIG_PATH));
}

Binding binding(
  Operation operation, std::uint64_t epoch = 10U,
  std::uint64_t token = 4U, std::uint64_t sequence = 21U,
  std::uint64_t owner_epoch = 100U, std::uint64_t authority_token = 200U)
{
  Binding output;
  output.mission_epoch = epoch;
  output.action_token = token;
  output.owner_authority_epoch = owner_epoch;
  output.authority_token = authority_token;
  output.operation = operation;
  output.initial_intent_sequence = sequence;
  if (operation == Operation::kLiftToTransport) {
    output.target_height_m = 0.200;
    output.target_tolerance_m = 0.005;
  } else if (operation == Operation::kLowerToDropoff) {
    output.target_height_m = 0.095721;
    output.target_tolerance_m = 0.003;
  }
  return output;
}

Cycle cycle_for(
  const Binding & action, std::uint64_t feedback_revision,
  std::int64_t time_ms, bool eligible = true)
{
  using namespace tjy_forklift_hardware;
  Cycle cycle;
  cycle.owner.cycle_executed = true;
  cycle.owner.observed_at = at_ms(time_ms);
  cycle.owner.feedback_monitoring_armed = true;
  cycle.owner.session.emplace();
  auto & session = *cycle.owner.session;
  session.owner.motion_intent_eligible = eligible;
  session.owner.arbitration.blocker = DecisionBlocker::kNone;
  session.owner.arbitration.authority_epoch = action.owner_authority_epoch;
  session.owner.arbitration.sequence = action.initial_intent_sequence;
  session.feedback.revision = feedback_revision;
  session.feedback.traction = TractionFeedback{0, 0.0};
  session.feedback.fork_height = ForkHeightFeedback{19982U, 0.096, true, false};
  session.feedback.controller_fault = ControllerFaultFeedback{0U, false};
  session.owner.health.persistent_reasons = 0U;
  session.owner.health.transient_reasons = 0U;
  session.owner.health.transient_stale_feedback_mask = 0U;
  session.owner.health.persistent_stale_feedback_mask = 0U;

  if (action.operation == Operation::kLiftToTransport ||
    action.operation == Operation::kLowerToDropoff)
  {
    session.owner.arbitration.authority = ControlAuthority::kForkHeight;
    session.owner.arbitration.kind = DecisionKind::kForkHeight;
    session.owner.arbitration.payload = ForkHeightIntent{
      action.target_height_m, action.target_tolerance_m};
    session.fork_request = ForkHeightRequestResult::kAccepted;
    session.fork_height.authority_epoch = action.owner_authority_epoch;
    session.fork_height.sequence = action.initial_intent_sequence;
    session.fork_height.target_height_m = action.target_height_m;
    session.fork_height.measured_height_m = 0.096;
  } else {
    session.owner.arbitration.authority = ControlAuthority::kDocking;
    session.owner.arbitration.kind = DecisionKind::kBaseMotion;
    session.owner.arbitration.payload = BaseMotionIntent{-0.04, 0.0};
    session.encoded_base_motion.emplace();
  }
  return cycle;
}

Cycle park_cycle_for(
  const Binding & action, std::uint64_t feedback_revision,
  std::int64_t time_ms)
{
  auto cycle = cycle_for(action, feedback_revision, time_ms);
  auto & session = *cycle.owner.session;
  session.owner.motion_intent_eligible = false;
  session.owner.arbitration.kind = tjy_forklift_hardware::DecisionKind::kPark;
  session.owner.arbitration.blocker =
    tjy_forklift_hardware::DecisionBlocker::kExplicitPark;
  session.owner.arbitration.payload = tjy_forklift_hardware::ParkIntent{};
  session.encoded_base_motion.reset();
  return cycle;
}

TEST(OwnerDockingTransferStatusAdapter, StartsInactiveAndNeverRunsByConstruction)
{
  Adapter adapter(runtime_config());
  EXPECT_EQ(State::kInactive, adapter.snapshot().state);
  const auto action = binding(Operation::kInsert);
  EXPECT_FALSE(adapter.bind_action(action, cycle_for(action, 1U, 2)));
  EXPECT_FALSE(adapter.snapshot().process_should_exit);
}

TEST(OwnerDockingTransferStatusAdapter, BindingRequiresExactAcceptedOwnerDecision)
{
  Adapter adapter(runtime_config());
  ASSERT_TRUE(adapter.set_active(true, at_ms(1)));
  const auto action = binding(Operation::kInsert);
  EXPECT_FALSE(adapter.bind_action(action, cycle_for(action, 1U, 2, false)));
  EXPECT_EQ(State::kAwaitingBinding, adapter.snapshot().state);

  auto wrong = cycle_for(action, 1U, 3);
  ++wrong.owner.session->owner.arbitration.sequence;
  EXPECT_FALSE(adapter.bind_action(action, wrong));
  EXPECT_EQ(State::kAwaitingBinding, adapter.snapshot().state);

  ASSERT_TRUE(adapter.bind_action(action, cycle_for(action, 1U, 4)));
  EXPECT_EQ(State::kAwaitingFreshFeedback, adapter.snapshot().state);
}

TEST(OwnerDockingTransferStatusAdapter, BaseActionMayBindAndRemainFreshAcrossPark)
{
  Adapter adapter(runtime_config());
  ASSERT_TRUE(adapter.set_active(true, at_ms(1)));
  const auto action = binding(Operation::kInsert);

  // 动作先在PARK下取得身份与零位移基线，之后才允许直线插叉。
  ASSERT_TRUE(adapter.bind_action(action, park_cycle_for(action, 1U, 2)));
  ASSERT_TRUE(adapter.observe_owner_cycle(park_cycle_for(action, 2U, 3)));
  ASSERT_TRUE(adapter.snapshot().message.has_value());
  EXPECT_TRUE(adapter.snapshot().message->lift_moving_known);
  EXPECT_FALSE(adapter.snapshot().message->lift_moving);

  // 障碍保持或动作完成后的PARK仍属于同一动作，不应误锁为身份故障。
  ASSERT_TRUE(adapter.observe_owner_cycle(park_cycle_for(action, 3U, 4)));
  EXPECT_NE(State::kFault, adapter.snapshot().state);
}

TEST(OwnerDockingTransferStatusAdapter, RecentCachedCycleCanBindAfterAnEarlyTimerTick)
{
  Adapter adapter(runtime_config());
  ASSERT_TRUE(adapter.set_active(true, at_ms(1)));
  const auto action = binding(Operation::kInsert);
  const auto accepted = park_cycle_for(action, 10U, 10);
  // 任务线程读的是上一个真实Owner周期；提前到达的timer只检查租约。
  EXPECT_NE(State::kFault, adapter.tick(at_ms(11)).state);
  ASSERT_TRUE(adapter.bind_action(action, accepted));
  ASSERT_TRUE(adapter.observe_owner_cycle(park_cycle_for(action, 11U, 13)));
  EXPECT_TRUE(adapter.snapshot().message->feedback_consistent);
}

TEST(OwnerDockingTransferStatusAdapter, ExpiredCachedCycleCannotBindOrPoisonNextAttempt)
{
  Adapter adapter(runtime_config());
  ASSERT_TRUE(adapter.set_active(true, at_ms(1)));
  const auto action = binding(Operation::kInsert);
  static_cast<void>(adapter.tick(at_ms(1000)));
  EXPECT_FALSE(adapter.bind_action(action, park_cycle_for(action, 10U, 2)));
  EXPECT_NE(State::kFault, adapter.snapshot().state);
  EXPECT_TRUE(adapter.bind_action(action, park_cycle_for(action, 11U, 1001)));
}

TEST(OwnerDockingTransferStatusAdapter, FasterOwnerTicksDoNotReplayOrRenewCanFeedback)
{
  Adapter adapter(runtime_config());
  ASSERT_TRUE(adapter.set_active(true, at_ms(1)));
  const auto action = binding(Operation::kInsert);
  ASSERT_TRUE(adapter.bind_action(action, park_cycle_for(action, 10U, 2)));
  ASSERT_TRUE(adapter.observe_owner_cycle(park_cycle_for(action, 11U, 5)));
  static_cast<void>(adapter.observe_owner_cycle(park_cycle_for(action, 11U, 8)));
  EXPECT_NE(State::kFault, adapter.snapshot().state);
  EXPECT_EQ(at_ms(5), adapter.snapshot().observed_at);
  EXPECT_EQ(State::kStale, adapter.tick(at_ms(300)).state);
  ASSERT_TRUE(adapter.observe_owner_cycle(park_cycle_for(action, 12U, 301)));
  EXPECT_TRUE(adapter.snapshot().message->feedback_consistent);
}

TEST(OwnerDockingTransferStatusAdapter, OperationalParkKeepsFreshPhysicalEvidenceWithoutAuthorizingMotion)
{
  using Blocker = tjy_forklift_hardware::DecisionBlocker;
  for (const auto blocker : {Blocker::kHardHold, Blocker::kSafetyPermitStale,
      Blocker::kGateTransition, Blocker::kNoFreshIntent, Blocker::kStationaryRequired})
  {
    Adapter adapter(runtime_config());
    ASSERT_TRUE(adapter.set_active(true, at_ms(1)));
    const auto action = binding(Operation::kInsert);
    ASSERT_TRUE(adapter.bind_action(action, park_cycle_for(action, 10U, 2)));
    ASSERT_TRUE(adapter.observe_owner_cycle(park_cycle_for(action, 11U, 5)));
    auto held = park_cycle_for(action, 12U, 8);
    held.owner.session->owner.arbitration.blocker = blocker;
    // 仲裁器普通保持不引用运动意图，sequence按协议为0。
    held.owner.session->owner.arbitration.sequence = 0U;
    ASSERT_TRUE(adapter.observe_owner_cycle(held));
    EXPECT_EQ(State::kFreshIncomplete, adapter.snapshot().state);
    EXPECT_TRUE(adapter.snapshot().message->feedback_consistent);
    EXPECT_TRUE(adapter.snapshot().message->lift_moving_known);
    EXPECT_FALSE(adapter.snapshot().message->lift_moving);
    EXPECT_FALSE(adapter.snapshot().message->fork_contact_known);
    EXPECT_FALSE(adapter.snapshot().message->fork_inserted_known);
    EXPECT_EQ(action.mission_epoch, adapter.snapshot().message->mission_epoch);
    EXPECT_EQ(action.action_token, adapter.snapshot().message->action_token);
    EXPECT_EQ(12U, adapter.snapshot().message->feedback_revision);
    EXPECT_EQ(at_ms(8), adapter.snapshot().observed_at);
    // 停车不生成新意图，也不把无变化的CAN帧刷新为新物理证据。
    held.owner.observed_at = at_ms(9);
    EXPECT_FALSE(adapter.observe_owner_cycle(held));
    EXPECT_EQ(at_ms(8), adapter.snapshot().observed_at);
    ASSERT_TRUE(adapter.observe_owner_cycle(park_cycle_for(action, 13U, 11)));
    EXPECT_TRUE(adapter.snapshot().message->feedback_consistent);
  }
}

TEST(OwnerDockingTransferStatusAdapter, OperationalParkCannotHideBadSourceOrIdentity)
{
  using namespace tjy_forklift_hardware;
  for (int failure = 0; failure < 5; ++failure) {
    SCOPED_TRACE(failure);
    Adapter adapter(runtime_config());
    ASSERT_TRUE(adapter.set_active(true, at_ms(1)));
    const auto action = binding(Operation::kInsert);
    ASSERT_TRUE(adapter.bind_action(action, park_cycle_for(action, 10U, 2)));
    ASSERT_TRUE(adapter.observe_owner_cycle(park_cycle_for(action, 11U, 5)));
    auto held = park_cycle_for(action, 12U, 8);
    held.owner.session->owner.arbitration.blocker = DecisionBlocker::kHardHold;
    held.owner.session->owner.arbitration.sequence = 0U;
    if (failure == 0) {
      held.owner.session->owner.health.transient_stale_feedback_mask = 1U;
    } else if (failure == 1) {
      ++held.owner.session->owner.arbitration.authority_epoch;
    } else if (failure == 2) {
      held.owner.session->owner.arbitration.authority = ControlAuthority::kNavigation;
    } else if (failure == 3) {
      held.owner.session->feedback.revision = 10U;
    } else {
      held.owner.session->feedback.controller_fault->active = true;
    }
    EXPECT_FALSE(adapter.observe_owner_cycle(held));
    EXPECT_FALSE(adapter.snapshot().message->feedback_consistent);
    EXPECT_TRUE(adapter.snapshot().task_preserved);
    EXPECT_FALSE(adapter.snapshot().process_should_exit);
  }
}

TEST(OwnerDockingTransferStatusAdapter, ParkDoesNotResetSequenceFloorOrRenewStaleCan)
{
  using namespace tjy_forklift_hardware;
  for (const auto operation : {Operation::kInsert, Operation::kWithdraw}) {
    Adapter adapter(runtime_config());
    ASSERT_TRUE(adapter.set_active(true, at_ms(1)));
    const auto action = binding(operation);
    ASSERT_TRUE(adapter.bind_action(action, park_cycle_for(action, 10U, 2)));
    ASSERT_TRUE(adapter.observe_owner_cycle(cycle_for(action, 11U, 5)));
    auto held = park_cycle_for(action, 12U, 8);
    held.owner.session->owner.arbitration.blocker = DecisionBlocker::kHardHold;
    held.owner.session->owner.arbitration.sequence = 0U;
    ASSERT_TRUE(adapter.observe_owner_cycle(held));
    held.owner.observed_at = at_ms(100);
    EXPECT_FALSE(adapter.observe_owner_cycle(held));
    EXPECT_EQ(State::kStale, adapter.tick(at_ms(300)).state);
    EXPECT_FALSE(adapter.snapshot().message->feedback_consistent);
    held.owner.observed_at = at_ms(301);
    held.owner.session->feedback.revision = 13U;
    ASSERT_TRUE(adapter.observe_owner_cycle(held));
    auto regressed = cycle_for(action, 14U, 302);
    --regressed.owner.session->owner.arbitration.sequence;
    EXPECT_FALSE(adapter.observe_owner_cycle(regressed));
    EXPECT_EQ(State::kFault, adapter.snapshot().state);
  }
}

TEST(OwnerDockingTransferStatusAdapter, RepeatedActivationDoesNotDropActiveBinding)
{
  Adapter adapter(runtime_config());
  ASSERT_TRUE(adapter.set_active(true, at_ms(1)));
  const auto action = binding(Operation::kInsert);
  ASSERT_TRUE(adapter.bind_action(action, cycle_for(action, 1U, 2)));
  ASSERT_TRUE(adapter.set_active(true, at_ms(3)));
  EXPECT_EQ(State::kAwaitingFreshFeedback, adapter.snapshot().state);
  EXPECT_TRUE(adapter.observe_owner_cycle(cycle_for(action, 2U, 4)));
}

TEST(OwnerDockingTransferStatusAdapter, ForkBindingRequiresDecodedForkFeedback)
{
  Adapter adapter(runtime_config());
  ASSERT_TRUE(adapter.set_active(true, at_ms(1)));
  const auto action = binding(Operation::kLiftToTransport);
  auto missing = cycle_for(action, 1U, 2);
  missing.owner.session->feedback.fork_height.reset();
  EXPECT_FALSE(adapter.bind_action(action, missing));
  EXPECT_EQ(State::kAwaitingBinding, adapter.snapshot().state);
}

TEST(OwnerDockingTransferStatusAdapter, NewDecodedSnapshotKeepsUnsupportedFactsUnknown)
{
  Adapter adapter(runtime_config());
  ASSERT_TRUE(adapter.set_active(true, at_ms(1)));
  const auto action = binding(Operation::kInsert);
  ASSERT_TRUE(adapter.bind_action(action, cycle_for(action, 10U, 2)));
  EXPECT_FALSE(adapter.observe_owner_cycle(cycle_for(action, 10U, 3)));
  EXPECT_FALSE(adapter.snapshot().message.has_value());

  ASSERT_TRUE(adapter.observe_owner_cycle(cycle_for(action, 11U, 4)));
  const auto snapshot = adapter.snapshot();
  ASSERT_TRUE(snapshot.message.has_value());
  EXPECT_EQ(action.mission_epoch, snapshot.message->mission_epoch);
  EXPECT_EQ(action.action_token, snapshot.message->action_token);
  EXPECT_EQ(11U, snapshot.message->feedback_revision);
  EXPECT_FALSE(snapshot.message->fork_contact_known);
  EXPECT_FALSE(snapshot.message->fork_contact);
  EXPECT_FALSE(snapshot.message->fork_inserted_known);
  EXPECT_FALSE(snapshot.message->fork_inserted);
  EXPECT_TRUE(snapshot.message->lift_moving_known);
  EXPECT_FALSE(snapshot.message->target_height_reached_known);
  EXPECT_TRUE(snapshot.message->feedback_consistent);
  EXPECT_FALSE(snapshot.fork_contact_known);
  EXPECT_FALSE(snapshot.fork_inserted_known);
  EXPECT_TRUE(snapshot.lift_moving_known);
  EXPECT_FALSE(snapshot.target_height_reached_known);
  EXPECT_EQ(State::kFreshIncomplete, snapshot.state);
}

TEST(OwnerDockingTransferStatusAdapter, LiftStateUsesExactOwnerControllerIdentity)
{
  using namespace tjy_forklift_hardware;
  Adapter adapter(runtime_config());
  ASSERT_TRUE(adapter.set_active(true, at_ms(1)));
  const auto action = binding(Operation::kLiftToTransport);
  ASSERT_TRUE(adapter.bind_action(action, cycle_for(action, 20U, 2, false)));

  auto moving = cycle_for(action, 21U, 3);
  moving.owner.session->fork_request.reset();
  moving.owner.session->fork_height.state = ForkHeightState::kMovingUp;
  moving.owner.session->fork_height.action = DriveLiftAction::kLiftUp;
  moving.owner.session->fork_height.ever_commanded_motion = true;
  ASSERT_TRUE(adapter.observe_owner_cycle(moving));
  ASSERT_TRUE(adapter.snapshot().message.has_value());
  EXPECT_TRUE(adapter.snapshot().message->lift_moving_known);
  EXPECT_TRUE(adapter.snapshot().message->lift_moving);
  EXPECT_TRUE(adapter.snapshot().message->target_height_reached_known);
  EXPECT_FALSE(adapter.snapshot().message->target_height_reached);

  auto reached = cycle_for(action, 22U, 4, false);
  reached.owner.session->fork_request.reset();
  reached.owner.session->fork_height.state = ForkHeightState::kSucceeded;
  reached.owner.session->fork_height.succeeded = true;
  reached.owner.session->fork_height.ever_commanded_motion = true;
  reached.owner.session->fork_height.measured_height_m = 0.200;
  reached.owner.session->feedback.fork_height =
    ForkHeightFeedback{21847U, 0.200, true, false};
  ASSERT_TRUE(adapter.observe_owner_cycle(reached));
  EXPECT_FALSE(adapter.snapshot().message->lift_moving);
  EXPECT_TRUE(adapter.snapshot().message->target_height_reached);
  // Height success does not manufacture pallet contact or insertion, while
  // the independently-known height subset remains internally consistent.
  EXPECT_FALSE(adapter.snapshot().message->fork_contact_known);
  EXPECT_FALSE(adapter.snapshot().message->fork_inserted_known);
  EXPECT_TRUE(adapter.snapshot().message->feedback_consistent);
}

TEST(OwnerDockingTransferStatusAdapter, WrongControllerIdentityFailsClosed)
{
  Adapter adapter(runtime_config());
  ASSERT_TRUE(adapter.set_active(true, at_ms(1)));
  const auto action = binding(Operation::kLowerToDropoff);
  ASSERT_TRUE(adapter.bind_action(action, cycle_for(action, 30U, 2)));
  auto wrong = cycle_for(action, 31U, 3);
  ++wrong.owner.session->fork_height.authority_epoch;
  EXPECT_FALSE(adapter.observe_owner_cycle(wrong));
  EXPECT_EQ(State::kFault, adapter.snapshot().state);
  EXPECT_FALSE(adapter.snapshot().process_should_exit);
}

TEST(OwnerDockingTransferStatusAdapter, FeedbackReplayAndClockRegressionAreSticky)
{
  Adapter replay(runtime_config());
  ASSERT_TRUE(replay.set_active(true, at_ms(1)));
  const auto action = binding(Operation::kApproach);
  ASSERT_TRUE(replay.bind_action(action, cycle_for(action, 40U, 2)));
  ASSERT_TRUE(replay.observe_owner_cycle(cycle_for(action, 41U, 3)));
  EXPECT_FALSE(replay.observe_owner_cycle(cycle_for(action, 40U, 4)));
  EXPECT_EQ(State::kFault, replay.snapshot().state);
  EXPECT_FALSE(replay.snapshot().message->source_unavailable);

  Adapter clock(runtime_config());
  ASSERT_TRUE(clock.set_active(true, at_ms(10)));
  EXPECT_EQ(State::kFault, clock.tick(at_ms(9)).state);
}

TEST(OwnerDockingTransferStatusAdapter, StaleSourcePreservesTaskAndProcess)
{
  Adapter adapter(runtime_config());
  ASSERT_TRUE(adapter.set_active(true, at_ms(1)));
  const auto action = binding(Operation::kWithdraw);
  ASSERT_TRUE(adapter.bind_action(action, cycle_for(action, 50U, 2)));
  ASSERT_TRUE(adapter.observe_owner_cycle(cycle_for(action, 51U, 3)));
  const auto stale = adapter.tick(at_ms(300));
  EXPECT_EQ(State::kStale, stale.state);
  EXPECT_TRUE(stale.message->source_unavailable);
  EXPECT_TRUE(stale.task_preserved);
  EXPECT_FALSE(stale.process_should_exit);
  ASSERT_TRUE(stale.message.has_value());
  EXPECT_FALSE(stale.message->feedback_consistent);
  EXPECT_FALSE(stale.message->lift_moving_known);
  EXPECT_FALSE(stale.message->target_height_reached_known);
}

TEST(OwnerDockingTransferStatusAdapter, HealthGapCannotPublishConsistentPhysicalState)
{
  using tjy_forklift_hardware::FeedbackChannel;
  Adapter adapter(runtime_config());
  ASSERT_TRUE(adapter.set_active(true, at_ms(1)));
  const auto action = binding(Operation::kInsert);
  ASSERT_TRUE(adapter.bind_action(action, cycle_for(action, 60U, 2)));
  ASSERT_TRUE(adapter.observe_owner_cycle(cycle_for(action, 61U, 3)));
  auto stale = cycle_for(action, 62U, 4);
  stale.owner.session->owner.health.transient_stale_feedback_mask =
    1U << static_cast<std::uint8_t>(FeedbackChannel::kTraction);
  EXPECT_FALSE(adapter.observe_owner_cycle(stale));
  EXPECT_EQ(State::kSourceUnavailable, adapter.snapshot().state);
  ASSERT_TRUE(adapter.snapshot().message.has_value());
  EXPECT_FALSE(adapter.snapshot().message->feedback_consistent);
  EXPECT_FALSE(adapter.snapshot().message->lift_moving_known);
  EXPECT_FALSE(adapter.snapshot().process_should_exit);
}

TEST(OwnerDockingTransferStatusAdapter, ExactReleaseAndMonotonicActionIdentityAreRequired)
{
  Adapter adapter(runtime_config());
  ASSERT_TRUE(adapter.set_active(true, at_ms(1)));
  const auto first = binding(Operation::kInsert, 70U, 2U, 8U);
  ASSERT_TRUE(adapter.bind_action(first, cycle_for(first, 70U, 2)));
  EXPECT_FALSE(adapter.release_action({70U, 3U}, at_ms(3)));
  ASSERT_TRUE(adapter.release_action({70U, 2U}, at_ms(4)));
  EXPECT_EQ(State::kAwaitingBinding, adapter.snapshot().state);
  EXPECT_TRUE(adapter.release_action({70U, 2U}, at_ms(5)));
  EXPECT_FALSE(adapter.bind_action(first, cycle_for(first, 71U, 5)));

  const auto next = binding(Operation::kWithdraw, 70U, 3U, 9U, 101U, 201U);
  EXPECT_TRUE(adapter.bind_action(next, cycle_for(next, 72U, 6)));
}

TEST(OwnerDockingTransferStatusAdapter, RegrantMayReuseActionWithNewOwnerCapability)
{
  Adapter adapter(runtime_config());
  ASSERT_TRUE(adapter.set_active(true, at_ms(1)));
  const auto first = binding(Operation::kApproach, 80U, 4U, 10U, 110U, 210U);
  ASSERT_TRUE(adapter.bind_action(first, cycle_for(first, 80U, 2)));
  ASSERT_TRUE(adapter.release_action({80U, 4U}, at_ms(3)));

  const auto rebound = binding(Operation::kApproach, 80U, 4U, 10U, 111U, 211U);
  EXPECT_TRUE(adapter.bind_action(rebound, cycle_for(rebound, 81U, 4)));
}

TEST(OwnerDockingTransferStatusAdapter, ForkGoalMustUseYamlOwnedTargetAndTolerance)
{
  Adapter adapter(runtime_config());
  ASSERT_TRUE(adapter.set_active(true, at_ms(1)));
  auto action = binding(Operation::kLiftToTransport);
  action.target_height_m = 0.19;
  EXPECT_FALSE(adapter.bind_action(action, cycle_for(action, 1U, 2)));
  EXPECT_EQ(State::kAwaitingBinding, adapter.snapshot().state);
}

}  // namespace

TEST(OwnerDockingTransferStatusAdapter, AcceptedMotionPreparationKeepsFreshPhysicalFeedback)
{
  Adapter adapter(runtime_config());
  ASSERT_TRUE(adapter.set_active(true, at_ms(1)));
  const auto action = binding(Operation::kWithdraw);
  ASSERT_TRUE(adapter.bind_action(action, park_cycle_for(action, 100U, 2)));
  ASSERT_TRUE(adapter.observe_owner_cycle(park_cycle_for(action, 101U, 3)));
  auto preparing = cycle_for(action, 102U, 4, false);
  preparing.owner.session->owner.arbitration.sequence += 1U;
  preparing.owner.session->encoded_base_motion.reset();
  // Round4 lost its physical stream at this exact PARK->motion boundary.
  // H2/steering preparation gates output while CAN facts remain fresh.
  ASSERT_TRUE(adapter.observe_owner_cycle(preparing));
  ASSERT_TRUE(adapter.snapshot().message);
  EXPECT_TRUE(adapter.snapshot().message->feedback_consistent);
  EXPECT_TRUE(adapter.snapshot().message->lift_moving_known);
  EXPECT_FALSE(adapter.snapshot().message->lift_moving);
  EXPECT_EQ(adapter.snapshot().message->feedback_revision, 102U);
  auto moving = cycle_for(action, 103U, 5);
  moving.owner.session->owner.arbitration.sequence += 2U;
  EXPECT_TRUE(adapter.observe_owner_cycle(moving));
  EXPECT_EQ(adapter.snapshot().state, State::kFreshIncomplete);
}
