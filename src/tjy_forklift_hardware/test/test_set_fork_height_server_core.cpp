#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <variant>

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_hardware/set_fork_height_server_core.hpp"

namespace
{

namespace hw = tjy_forklift_hardware;
using Action = tjy_forklift_interfaces::action::SetForkHeight;
using Core = hw::SetForkHeightActionServerCore;
using Heartbeat = hw::SetForkHeightIntentHeartbeat;
using State = hw::SetForkHeightServerState;
using TimePoint = Core::TimePoint;

constexpr std::uint64_t kOwnerEpoch = 100U;
constexpr std::uint64_t kAuthorityToken = 200U;

TimePoint at_ms(std::int64_t value)
{
  return TimePoint{} + std::chrono::milliseconds(value);
}

hw::HardwareRuntimeConfig runtime_config()
{
  return hw::make_hardware_runtime_config(
    tjy_forklift_config::parse_vehicle_configuration_file(
      TJY_VEHICLE_CONFIG_PATH));
}

Action::Goal goal(
  double target_m = 0.200, double tolerance_m = 0.005,
  std::uint64_t epoch = 10U, std::uint64_t token = 4U)
{
  Action::Goal output;
  output.mission_epoch = epoch;
  output.action_token = token;
  output.target_height_m = target_m;
  output.tolerance_m = tolerance_m;
  return output;
}

bool accept_bound_goal(
  Core & core, const Action::Goal & action_goal, TimePoint now)
{
  return core.accept_goal(action_goal, now) && core.bind_owner_authority(
    {{action_goal.mission_epoch, action_goal.action_token},
      kOwnerEpoch, kAuthorityToken}, now);
}

tjy_forklift_interfaces::msg::HardwareFeedback feedback(
  std::uint64_t epoch, std::uint64_t revision,
  double height_m = 0.096)
{
  using Message = tjy_forklift_interfaces::msg::HardwareFeedback;
  Message output;
  output.header.frame_id = "base_footprint";
  output.authority_ack_valid = true;
  output.accepted_authority = Message::AUTHORITY_FORK_HEIGHT;
  output.accepted_authority_epoch = epoch;
  output.fork_height_valid = true;
  output.fork_height_m = height_m;
  output.controller_fault_valid = true;
  output.controller_fault_code = 0U;
  output.feedback_revision = revision;
  output.health_revision = revision;
  return output;
}

hw::CanOwnerRuntimeCycle cycle_for(
  const Heartbeat & heartbeat, std::uint64_t feedback_revision,
  std::int64_t time_ms, hw::ForkHeightState state = hw::ForkHeightState::kMovingUp,
  double measured_height_m = 0.096)
{
  hw::CanOwnerRuntimeCycle cycle;
  cycle.owner.cycle_executed = true;
  cycle.owner.observed_at = at_ms(time_ms);
  cycle.owner.feedback_monitoring_armed = true;
  cycle.owner.session.emplace();
  auto & session = *cycle.owner.session;
  session.owner.motion_intent_eligible = true;
  session.owner.arbitration.blocker = hw::DecisionBlocker::kNone;
  session.owner.arbitration.authority = hw::ControlAuthority::kForkHeight;
  session.owner.arbitration.authority_epoch = heartbeat.intent.authority_epoch;
  session.owner.arbitration.sequence = heartbeat.intent.sequence;
  session.owner.arbitration.kind = hw::DecisionKind::kForkHeight;
  session.owner.arbitration.payload = heartbeat.intent.payload;
  session.feedback.revision = feedback_revision;
  session.feedback.traction = hw::TractionFeedback{0, 0.0};
  session.feedback.fork_height = hw::ForkHeightFeedback{
    19982U, measured_height_m, true, false};
  session.feedback.controller_fault = hw::ControllerFaultFeedback{0U, false};
  session.fork_request = hw::ForkHeightRequestResult::kAccepted;
  session.fork_height.state = state;
  session.fork_height.action = state == hw::ForkHeightState::kMovingDown ?
    hw::DriveLiftAction::kLiftDown :
    (state == hw::ForkHeightState::kMovingUp ?
    hw::DriveLiftAction::kLiftUp : hw::DriveLiftAction::kStop);
  session.fork_height.authority_epoch = heartbeat.intent.authority_epoch;
  session.fork_height.sequence = heartbeat.intent.sequence;
  session.fork_height.target_height_m = heartbeat.binding.target_height_m;
  session.fork_height.measured_height_m = measured_height_m;
  session.fork_height.ever_commanded_motion = true;
  if (state == hw::ForkHeightState::kSucceeded) {
    session.fork_height.succeeded = true;
  }
  return cycle;
}

hw::CanOwnerRuntimeCycle park_cycle_for(
  const Heartbeat & heartbeat, std::int64_t time_ms)
{
  hw::CanOwnerRuntimeCycle cycle;
  cycle.owner.cycle_executed = true;
  cycle.owner.observed_at = at_ms(time_ms);
  cycle.owner.session.emplace();
  auto & decision = cycle.owner.session->owner.arbitration;
  decision.authority = hw::ControlAuthority::kForkHeight;
  decision.authority_epoch = heartbeat.intent.authority_epoch;
  decision.sequence = heartbeat.intent.sequence;
  decision.kind = hw::DecisionKind::kPark;
  decision.blocker = hw::DecisionBlocker::kExplicitPark;
  decision.payload = hw::ParkIntent{};
  return cycle;
}

TEST(SetForkHeightActionServerCore, StartsInactiveAndAcceptsOnlyYamlGoals)
{
  Core core(runtime_config());
  EXPECT_EQ(State::kInactive, core.snapshot().state);
  EXPECT_FALSE(core.accept_goal(goal(), at_ms(1)));
  ASSERT_TRUE(core.set_lifecycle_active(true, at_ms(2)));

  EXPECT_FALSE(core.accept_goal(goal(0.19, 0.005), at_ms(3)));
  EXPECT_FALSE(core.accept_goal(goal(0.200, 0.004), at_ms(4)));
  EXPECT_TRUE(core.accept_goal(goal(), at_ms(5)));
  EXPECT_FALSE(core.snapshot().required_authority.has_value());
  EXPECT_EQ(State::kAwaitingAuthorityBinding, core.snapshot().state);
  ASSERT_TRUE(core.bind_owner_authority(
      {{10U, 4U}, kOwnerEpoch, kAuthorityToken}, at_ms(6)));
  const auto snapshot = core.snapshot();
  ASSERT_TRUE(snapshot.required_authority.has_value());
  EXPECT_EQ(hw::ControlAuthority::kForkHeight,
    snapshot.required_authority->first);
  EXPECT_EQ(kOwnerEpoch, snapshot.required_authority->second);
  EXPECT_EQ(State::kAwaitingAuthorityAck, snapshot.state);
  EXPECT_FALSE(snapshot.process_should_exit);
}

TEST(SetForkHeightActionServerCore, ExactAckProducesSynchronizedLeasedHeartbeat)
{
  Core core(runtime_config());
  ASSERT_TRUE(core.set_lifecycle_active(true, at_ms(1)));
  ASSERT_TRUE(accept_bound_goal(core, goal(), at_ms(2)));
  ASSERT_TRUE(core.observe_hardware_feedback(feedback(kOwnerEpoch, 10U), at_ms(3)));
  core.tick(at_ms(3));
  const auto heartbeat = core.take_intent_heartbeat();
  ASSERT_TRUE(heartbeat.has_value());
  EXPECT_FALSE(heartbeat->park);
  EXPECT_EQ(hw::IntentSource::kForkHeight, heartbeat->intent.source);
  EXPECT_EQ(kOwnerEpoch, heartbeat->intent.authority_epoch);
  EXPECT_GT(heartbeat->intent.sequence, 0U);
  const auto * fork = std::get_if<hw::ForkHeightIntent>(&heartbeat->intent.payload);
  ASSERT_NE(nullptr, fork);
  EXPECT_DOUBLE_EQ(0.200, fork->target_height_m);
  EXPECT_EQ(10U, heartbeat->binding.mission_epoch);
  EXPECT_EQ(heartbeat->intent.authority_epoch,
    heartbeat->binding.owner_authority_epoch);
  EXPECT_EQ(kAuthorityToken, heartbeat->binding.authority_token);
  EXPECT_EQ(heartbeat->intent.sequence,
    heartbeat->binding.initial_intent_sequence);
  EXPECT_EQ(4U, heartbeat->binding.action_token);
  EXPECT_EQ(hw::OwnerDockingTransferOperation::kLiftToTransport,
    heartbeat->binding.operation);
  EXPECT_EQ(at_ms(253), heartbeat->lease_expires_at);
}

TEST(SetForkHeightActionServerCore, OwnerFaultCannotHideBehindPendingParkReceipt)
{
  Core core(runtime_config());
  ASSERT_TRUE(core.set_lifecycle_active(true, at_ms(1)));
  ASSERT_TRUE(accept_bound_goal(core, goal(), at_ms(2)));
  // A missing initial sample creates the same PARK barrier as a transient
  // stationary hold in production. A permanent owner fault must supersede it.
  core.tick(at_ms(3));
  const auto park = core.take_intent_heartbeat();
  ASSERT_TRUE(park.has_value());
  ASSERT_TRUE(park->park);
  auto cycle = park_cycle_for(*park, 4);
  cycle.owner.session->owner.arbitration.blocker = hw::DecisionBlocker::kHardHold;
  cycle.owner.session->session_fault_latched = true;
  core.observe_owner_cycle(cycle);
  EXPECT_EQ(State::kFaultHold, core.snapshot().state);
  EXPECT_FALSE(core.snapshot().process_should_exit);
  // Neither a later healthy-looking sample nor an exact PARK acknowledgement
  // may clear the irreversible failure or replay the height command.
  core.observe_hardware_feedback(feedback(kOwnerEpoch, 11U), at_ms(5));
  core.observe_owner_cycle(park_cycle_for(*park, 6));
  core.tick(at_ms(300));
  EXPECT_EQ(State::kFaultHold, core.snapshot().state);
  const auto next = core.take_intent_heartbeat();
  ASSERT_TRUE(next.has_value());
  EXPECT_TRUE(next->park);
}

TEST(SetForkHeightActionServerCore, PhysicalReviewIsReportedBeforeExactHeartbeatMatch)
{
  Core core(runtime_config());
  ASSERT_TRUE(core.set_lifecycle_active(true, at_ms(1)));
  ASSERT_TRUE(accept_bound_goal(core, goal(), at_ms(2)));
  ASSERT_TRUE(core.observe_hardware_feedback(feedback(kOwnerEpoch, 10U), at_ms(3)));
  core.tick(at_ms(3));
  const auto heartbeat = core.take_intent_heartbeat();
  ASSERT_TRUE(heartbeat.has_value());
  auto cycle = cycle_for(*heartbeat, 11U, 4, hw::ForkHeightState::kManualReviewHold);
  cycle.owner.session->fork_height.physical_review_required = true;
  cycle.owner.session->owner.arbitration.kind = hw::DecisionKind::kPark;
  cycle.owner.session->owner.arbitration.blocker = hw::DecisionBlocker::kHardHold;
  cycle.owner.session->owner.arbitration.sequence = 0U;
  core.observe_owner_cycle(cycle);
  EXPECT_EQ(State::kFaultHold, core.snapshot().state);
}

TEST(SetForkHeightActionServerCore, OldAuthorityFailureAndOrdinaryStationaryHoldDoNotLatchFault)
{
  Core core(runtime_config());
  ASSERT_TRUE(core.set_lifecycle_active(true, at_ms(1)));
  ASSERT_TRUE(accept_bound_goal(core, goal(), at_ms(2)));
  ASSERT_TRUE(core.observe_hardware_feedback(feedback(kOwnerEpoch, 10U), at_ms(3)));
  core.tick(at_ms(3));
  const auto heartbeat = core.take_intent_heartbeat();
  ASSERT_TRUE(heartbeat.has_value());
  auto cycle = cycle_for(*heartbeat, 11U, 4);
  cycle.owner.session->owner.arbitration.authority_epoch = kOwnerEpoch - 1U;
  cycle.owner.session->session_fault_latched = true;
  core.observe_owner_cycle(cycle);
  EXPECT_NE(State::kFaultHold, core.snapshot().state);
  cycle = cycle_for(*heartbeat, 12U, 5, hw::ForkHeightState::kOperationalHold);
  cycle.owner.session->owner.arbitration.kind = hw::DecisionKind::kPark;
  cycle.owner.session->owner.arbitration.blocker = hw::DecisionBlocker::kStationaryRequired;
  core.observe_owner_cycle(cycle);
  EXPECT_EQ(State::kOperationalHold, core.snapshot().state);
}

TEST(SetForkHeightActionServerCore, WrongAckAndStaleFeedbackProduceParkHold)
{
  using Message = tjy_forklift_interfaces::msg::HardwareFeedback;
  Core wrong(runtime_config());
  ASSERT_TRUE(wrong.set_lifecycle_active(true, at_ms(1)));
  ASSERT_TRUE(accept_bound_goal(wrong, goal(), at_ms(2)));
  auto bad = feedback(kOwnerEpoch, 1U);
  bad.accepted_authority = Message::AUTHORITY_DOCKING;
  EXPECT_FALSE(wrong.observe_hardware_feedback(bad, at_ms(3)));
  wrong.tick(at_ms(3));
  EXPECT_EQ(State::kOperationalHold, wrong.snapshot().state);
  EXPECT_TRUE(wrong.snapshot().task_preserved);
  ASSERT_TRUE(wrong.take_intent_heartbeat().has_value());
  EXPECT_TRUE(wrong.snapshot().park_required);
  EXPECT_FALSE(wrong.snapshot().process_should_exit);

  Core stale(runtime_config());
  ASSERT_TRUE(stale.set_lifecycle_active(true, at_ms(1)));
  ASSERT_TRUE(accept_bound_goal(stale, goal(), at_ms(2)));
  ASSERT_TRUE(stale.observe_hardware_feedback(feedback(kOwnerEpoch, 1U), at_ms(3)));
  stale.tick(at_ms(3));
  ASSERT_TRUE(stale.take_intent_heartbeat().has_value());
  stale.tick(at_ms(300));
  EXPECT_EQ(State::kOperationalHold, stale.snapshot().state);
  const auto park = stale.take_intent_heartbeat();
  ASSERT_TRUE(park.has_value());
  EXPECT_TRUE(park->park);
  EXPECT_TRUE(std::holds_alternative<hw::ParkIntent>(park->intent.payload));
}

TEST(SetForkHeightActionServerCore, SuccessRequiresExactOwnerControllerAndFreshHeight)
{
  Core core(runtime_config());
  ASSERT_TRUE(core.set_lifecycle_active(true, at_ms(1)));
  ASSERT_TRUE(accept_bound_goal(core, goal(), at_ms(2)));
  ASSERT_TRUE(core.observe_hardware_feedback(feedback(kOwnerEpoch, 10U), at_ms(3)));
  core.tick(at_ms(3));
  const auto first = core.take_intent_heartbeat();
  ASSERT_TRUE(first.has_value());
  ASSERT_TRUE(core.observe_owner_cycle(cycle_for(*first, 10U, 4)));
  EXPECT_EQ(State::kExecuting, core.snapshot().state);
  EXPECT_FALSE(core.snapshot().result.has_value());

  ASSERT_TRUE(core.observe_hardware_feedback(
    feedback(kOwnerEpoch, 11U, 0.200), at_ms(120)));
  core.tick(at_ms(130));
  const auto second = core.take_intent_heartbeat();
  ASSERT_TRUE(second.has_value());
  EXPECT_GT(second->intent.sequence, first->intent.sequence);
  auto succeeded = cycle_for(
    *second, 11U, 131, hw::ForkHeightState::kSucceeded, 0.200);
  succeeded.owner.session->fork_request =
    hw::ForkHeightRequestResult::kLeaseRefreshed;
  ASSERT_TRUE(core.observe_owner_cycle(succeeded));

  const auto snapshot = core.snapshot();
  EXPECT_EQ(State::kSucceeded, snapshot.state);
  ASSERT_TRUE(snapshot.feedback.has_value());
  EXPECT_EQ(10U, snapshot.feedback->mission_epoch);
  EXPECT_EQ(4U, snapshot.feedback->action_token);
  EXPECT_TRUE(snapshot.feedback->transfer_status.lift_moving_known);
  EXPECT_TRUE(snapshot.feedback->transfer_status.target_height_reached_known);
  EXPECT_TRUE(snapshot.feedback->transfer_status.target_height_reached);
  EXPECT_TRUE(snapshot.feedback->transfer_status.feedback_consistent);
  EXPECT_FALSE(snapshot.feedback->transfer_status.fork_contact_known);
  EXPECT_FALSE(snapshot.feedback->transfer_status.fork_inserted_known);
  ASSERT_TRUE(snapshot.result.has_value());
  EXPECT_TRUE(snapshot.result->success);
  EXPECT_DOUBLE_EQ(0.200, snapshot.result->final_height_m);
}

TEST(SetForkHeightActionServerCore, RejectsMismatchedSameRevisionHeightSnapshot)
{
  Core core(runtime_config());
  ASSERT_TRUE(core.set_lifecycle_active(true, at_ms(1)));
  ASSERT_TRUE(accept_bound_goal(core, goal(), at_ms(2)));
  ASSERT_TRUE(core.observe_hardware_feedback(feedback(kOwnerEpoch, 10U), at_ms(3)));
  core.tick(at_ms(3));
  const auto first = core.take_intent_heartbeat();
  ASSERT_TRUE(first.has_value());
  ASSERT_TRUE(core.observe_owner_cycle(cycle_for(*first, 10U, 4)));

  ASSERT_TRUE(core.observe_hardware_feedback(
    feedback(kOwnerEpoch, 11U, 0.200), at_ms(120)));
  core.tick(at_ms(130));
  const auto second = core.take_intent_heartbeat();
  ASSERT_TRUE(second.has_value());
  auto inconsistent = cycle_for(
    *second, 11U, 131, hw::ForkHeightState::kSucceeded, 0.200);
  inconsistent.owner.session->feedback.fork_height->height_m = 0.199;

  EXPECT_FALSE(core.observe_owner_cycle(inconsistent));
  EXPECT_EQ(State::kOperationalHold, core.snapshot().state);
  EXPECT_FALSE(core.snapshot().result.has_value());
  EXPECT_TRUE(core.snapshot().park_required);
  EXPECT_FALSE(core.snapshot().process_should_exit);
}

TEST(SetForkHeightActionServerCore, RejectedPhysicalCycleCannotAdvanceExecution)
{
  Core core(runtime_config());
  ASSERT_TRUE(core.set_lifecycle_active(true, at_ms(1)));
  ASSERT_TRUE(accept_bound_goal(core, goal(), at_ms(2)));
  ASSERT_TRUE(core.observe_hardware_feedback(feedback(kOwnerEpoch, 10U), at_ms(3)));
  core.tick(at_ms(3));
  const auto first = core.take_intent_heartbeat();
  ASSERT_TRUE(first.has_value());

  auto unavailable = cycle_for(*first, 10U, 4);
  unavailable.owner.feedback_monitoring_armed = false;
  EXPECT_FALSE(core.observe_owner_cycle(unavailable));
  EXPECT_EQ(State::kOperationalHold, core.snapshot().state);
  EXPECT_TRUE(core.snapshot().park_required);
  const auto park = core.take_intent_heartbeat();
  ASSERT_TRUE(park.has_value());
  EXPECT_TRUE(park->park);
}

TEST(SetForkHeightActionServerCore, ParkHeartbeatRenewsOnlyAfterLeaseExpiry)
{
  using Message = tjy_forklift_interfaces::msg::HardwareFeedback;
  Core core(runtime_config());
  ASSERT_TRUE(core.set_lifecycle_active(true, at_ms(1)));
  ASSERT_TRUE(accept_bound_goal(core, goal(), at_ms(2)));
  auto wrong_authority = feedback(kOwnerEpoch, 1U);
  wrong_authority.accepted_authority = Message::AUTHORITY_DOCKING;
  EXPECT_FALSE(core.observe_hardware_feedback(wrong_authority, at_ms(3)));

  const auto first = core.take_intent_heartbeat();
  ASSERT_TRUE(first.has_value());
  ASSERT_TRUE(first->park);
  core.tick(at_ms(252));
  EXPECT_FALSE(core.take_intent_heartbeat().has_value());

  core.tick(at_ms(253));
  const auto renewed = core.take_intent_heartbeat();
  ASSERT_TRUE(renewed.has_value());
  EXPECT_TRUE(renewed->park);
  EXPECT_GT(renewed->intent.sequence, first->intent.sequence);
  EXPECT_EQ(at_ms(503), renewed->lease_expires_at);

  EXPECT_TRUE(core.observe_owner_cycle(park_cycle_for(*renewed, 254)));
  core.tick(at_ms(378));
  EXPECT_FALSE(core.take_intent_heartbeat().has_value());
  core.tick(at_ms(379));
  const auto acknowledged_renewal = core.take_intent_heartbeat();
  ASSERT_TRUE(acknowledged_renewal.has_value());
  EXPECT_TRUE(acknowledged_renewal->park);
  EXPECT_GT(acknowledged_renewal->intent.sequence, renewed->intent.sequence);
}

TEST(SetForkHeightActionServerCore, LifecycleInterruptionBlocksAutomaticReplay)
{
  Core core(runtime_config());
  ASSERT_TRUE(core.set_lifecycle_active(true, at_ms(1)));
  ASSERT_TRUE(accept_bound_goal(core, goal(), at_ms(2)));
  ASSERT_TRUE(core.observe_hardware_feedback(feedback(kOwnerEpoch, 10U), at_ms(3)));
  core.tick(at_ms(3));
  const auto motion = core.take_intent_heartbeat();
  ASSERT_TRUE(motion.has_value());
  EXPECT_FALSE(motion->park);

  ASSERT_TRUE(core.set_lifecycle_active(false, at_ms(4)));
  const auto park = core.take_intent_heartbeat();
  ASSERT_TRUE(park.has_value());
  EXPECT_TRUE(park->park);
  ASSERT_TRUE(core.set_lifecycle_active(true, at_ms(5)));
  EXPECT_FALSE(core.observe_hardware_feedback(feedback(kOwnerEpoch, 11U), at_ms(6)));
  EXPECT_EQ(State::kOperationalHold, core.snapshot().state);
  EXPECT_TRUE(core.snapshot().task_preserved);
  EXPECT_FALSE(core.snapshot().process_should_exit);
  core.tick(at_ms(100));
  EXPECT_FALSE(core.take_intent_heartbeat().has_value());
}

TEST(SetForkHeightActionServerCore, CancelDeactivateAndClockRegressionNeverExit)
{
  Core cancelled(runtime_config());
  ASSERT_TRUE(cancelled.set_lifecycle_active(true, at_ms(1)));
  ASSERT_TRUE(accept_bound_goal(cancelled, goal(), at_ms(2)));
  EXPECT_TRUE(cancelled.cancel_goal({10U, 4U}, at_ms(3)));
  EXPECT_EQ(State::kCancelledHold, cancelled.snapshot().state);
  EXPECT_TRUE(cancelled.snapshot().park_required);
  EXPECT_TRUE(cancelled.snapshot().task_preserved);
  EXPECT_FALSE(cancelled.snapshot().process_should_exit);

  Core deactivated(runtime_config());
  ASSERT_TRUE(deactivated.set_lifecycle_active(true, at_ms(1)));
  ASSERT_TRUE(accept_bound_goal(deactivated, goal(), at_ms(2)));
  EXPECT_TRUE(deactivated.set_lifecycle_active(false, at_ms(3)));
  EXPECT_EQ(State::kOperationalHold, deactivated.snapshot().state);
  EXPECT_TRUE(deactivated.snapshot().park_required);
  EXPECT_FALSE(deactivated.snapshot().process_should_exit);

  Core clock(runtime_config());
  ASSERT_TRUE(clock.set_lifecycle_active(true, at_ms(10)));
  clock.tick(at_ms(9));
  EXPECT_EQ(State::kFaultHold, clock.snapshot().state);
  EXPECT_TRUE(clock.snapshot().park_required);
  EXPECT_FALSE(clock.snapshot().process_should_exit);
}

}  // namespace
