#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <deque>
#include <memory>
#include <optional>
#include <utility>
#include <variant>
#include <vector>

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_hardware/set_fork_height_action_runtime.hpp"

namespace
{

namespace hw = tjy_forklift_hardware;
using Action = tjy_forklift_interfaces::action::SetForkHeight;
using Runtime = hw::SetForkHeightActionRuntime;
using State = hw::SetForkHeightServerState;
using TimePoint = Runtime::TimePoint;

constexpr std::uint64_t kOwnerEpoch = 100U;
constexpr std::uint64_t kAuthorityToken = 200U;

TimePoint at_ms(std::int64_t value)
{
  return TimePoint{} + std::chrono::milliseconds(value);
}

hw::HardwareRuntimeConfig hardware_config()
{
  return hw::make_hardware_runtime_config(
    tjy_forklift_config::parse_vehicle_configuration_file(
      TJY_VEHICLE_CONFIG_PATH));
}

Action::Goal goal(std::uint64_t epoch = 10U, std::uint64_t token = 4U)
{
  Action::Goal output;
  output.mission_epoch = epoch;
  output.action_token = token;
  output.target_height_m = 0.200;
  output.tolerance_m = 0.005;
  return output;
}

hw::SetForkHeightOwnerAuthorityBinding binding_for(const Action::Goal & action_goal)
{
  return {{action_goal.mission_epoch, action_goal.action_token},
    kOwnerEpoch, kAuthorityToken};
}

tjy_forklift_interfaces::msg::HardwareFeedback feedback(
  std::uint64_t revision, double height_m = 0.096)
{
  using Message = tjy_forklift_interfaces::msg::HardwareFeedback;
  Message output;
  output.header.frame_id = "base_footprint";
  output.authority_ack_valid = true;
  output.accepted_authority = Message::AUTHORITY_FORK_HEIGHT;
  output.accepted_authority_epoch = kOwnerEpoch;
  output.fork_height_valid = true;
  output.fork_height_m = height_m;
  output.controller_fault_valid = true;
  output.controller_fault_code = 0U;
  output.feedback_revision = revision;
  output.health_revision = revision;
  return output;
}

hw::CanOwnerRuntimeCycle cycle_for(
  const hw::SetForkHeightIntentHeartbeat & heartbeat,
  std::uint64_t feedback_revision, std::int64_t time_ms,
  hw::ForkHeightState state = hw::ForkHeightState::kMovingUp,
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
    session.fork_request = hw::ForkHeightRequestResult::kLeaseRefreshed;
  }
  return cycle;
}

class FakeOwner final : public hw::SetForkHeightOwnerBackend
{
public:
  bool submit_heartbeat(const hw::SetForkHeightIntentHeartbeat & heartbeat) override
  {
    heartbeats.push_back(heartbeat);
    if (reject_next_submission) {
      reject_next_submission = false;
      return false;
    }
    return true;
  }

  void request_hold(hw::OwnerDockingActionIdentity identity) noexcept override
  {
    holds.push_back(identity);
  }

  bool release_action(hw::OwnerDockingActionIdentity identity) noexcept override
  {
    releases.push_back(identity);
    return release_succeeds;
  }

  std::optional<hw::SetForkHeightOwnerObservation> take_observation() noexcept override
  {
    if (observations.empty()) {
      return std::nullopt;
    }
    auto output = observations.front();
    observations.pop_front();
    return output;
  }

  bool reject_next_submission{false};
  bool release_succeeds{true};
  std::deque<hw::SetForkHeightOwnerObservation> observations;
  std::vector<hw::SetForkHeightIntentHeartbeat> heartbeats;
  std::vector<hw::OwnerDockingActionIdentity> holds;
  std::vector<hw::OwnerDockingActionIdentity> releases;
};

TEST(SetForkHeightActionRuntime, DisabledOrMissingSoleOwnerCannotActivate)
{
  auto backend = std::make_shared<FakeOwner>();
  Runtime disabled(hardware_config(), false, backend);
  EXPECT_FALSE(disabled.enabled_by_config());
  EXPECT_TRUE(disabled.backend_available());
  EXPECT_FALSE(disabled.set_lifecycle_active(true, at_ms(1)));
  EXPECT_EQ(State::kInactive, disabled.snapshot().state);

  Runtime missing(hardware_config(), true);
  EXPECT_TRUE(missing.enabled_by_config());
  EXPECT_FALSE(missing.backend_available());
  EXPECT_FALSE(missing.set_lifecycle_active(true, at_ms(1)));
  EXPECT_EQ(State::kInactive, missing.snapshot().state);
}

TEST(SetForkHeightActionRuntime, ExactBindingAckAndNewOwnerCyclesCompleteGoal)
{
  const auto action_goal = goal();
  auto backend = std::make_shared<FakeOwner>();
  Runtime runtime(hardware_config(), true, backend);
  ASSERT_TRUE(runtime.set_lifecycle_active(true, at_ms(1)));
  ASSERT_TRUE(runtime.can_accept_goal(action_goal));
  ASSERT_TRUE(runtime.accept_goal(action_goal, at_ms(2)));
  ASSERT_TRUE(runtime.bind_owner_authority(binding_for(action_goal), at_ms(3)));

  backend->observations.push_back({feedback(10U), std::nullopt});
  EXPECT_EQ(State::kAwaitingOwnerCycle, runtime.tick(at_ms(4)).state);
  ASSERT_EQ(1U, backend->heartbeats.size());
  EXPECT_FALSE(backend->heartbeats.back().park);
  EXPECT_EQ(kOwnerEpoch, backend->heartbeats.back().intent.authority_epoch);

  backend->observations.push_back(
    {std::nullopt, cycle_for(backend->heartbeats.back(), 10U, 5)});
  EXPECT_EQ(State::kExecuting, runtime.tick(at_ms(5)).state);

  backend->observations.push_back({feedback(11U, 0.200), std::nullopt});
  runtime.tick(at_ms(120));
  runtime.tick(at_ms(130));
  ASSERT_EQ(2U, backend->heartbeats.size());
  EXPECT_FALSE(backend->heartbeats.back().park);
  EXPECT_GT(
    backend->heartbeats.back().intent.sequence,
    backend->heartbeats.front().intent.sequence);

  auto completed_cycle = cycle_for(
    backend->heartbeats.back(), 11U, 131, hw::ForkHeightState::kSucceeded, 0.200);
  // 真实Owner到位时只发PARK、没有非零发送时隙，仍必须认领完成回执。
  completed_cycle.owner.session->owner.motion_intent_eligible = false;
  backend->observations.push_back({std::nullopt, completed_cycle});
  const auto done = runtime.tick(at_ms(131));
  EXPECT_EQ(State::kSucceeded, done.state);
  ASSERT_TRUE(done.result.has_value());
  EXPECT_TRUE(done.result->success);
  EXPECT_DOUBLE_EQ(0.200, done.result->final_height_m);
  EXPECT_FALSE(done.process_should_exit);
  EXPECT_TRUE(runtime.release_goal(
      {action_goal.mission_epoch, action_goal.action_token}, at_ms(132)));
  ASSERT_EQ(1U, backend->releases.size());
  EXPECT_EQ(action_goal.mission_epoch, backend->releases.front().mission_epoch);
  EXPECT_EQ(action_goal.action_token, backend->releases.front().action_token);
}

TEST(SetForkHeightActionRuntime, CombinedOwnerFrameUsesOneSourceTime)
{
  const auto action_goal = goal();
  auto backend = std::make_shared<FakeOwner>();
  Runtime runtime(hardware_config(), true, backend);
  ASSERT_TRUE(runtime.set_lifecycle_active(true, at_ms(1)));
  ASSERT_TRUE(runtime.accept_goal(action_goal, at_ms(2)));
  ASSERT_TRUE(runtime.bind_owner_authority(binding_for(action_goal), at_ms(3)));

  // 复现现场线程时序：4 ms生成的Owner帧在5 ms任务回调中同时携带反馈和回执。
  // 两者必须都按4 ms处理，不能先把反馈记成5 ms再把回执记成4 ms。
  backend->observations.push_back(
    {feedback(10U), cycle_for({}, 10U, 4)});
  const auto current = runtime.tick(at_ms(5));
  EXPECT_NE(State::kFaultHold, current.state);
  EXPECT_NE(current.detail, "steady clock regressed");
}

TEST(SetForkHeightActionRuntime, OwnerFrameCreatedBeforeBindingIsIgnored)
{
  const auto action_goal = goal();
  auto backend = std::make_shared<FakeOwner>();
  Runtime runtime(hardware_config(), true, backend);
  ASSERT_TRUE(runtime.set_lifecycle_active(true, at_ms(1)));
  ASSERT_TRUE(runtime.accept_goal(action_goal, at_ms(2)));
  ASSERT_TRUE(runtime.bind_owner_authority(binding_for(action_goal), at_ms(4)));

  // Owner线程在绑定前3 ms生成、绑定后5 ms才被消费的最后一帧不属于本动作。
  backend->observations.push_back(
    {feedback(10U), cycle_for({}, 10U, 3)});
  const auto current = runtime.tick(at_ms(5));
  EXPECT_NE(State::kFaultHold, current.state);
  EXPECT_NE(current.detail, "steady clock regressed");
}

TEST(SetForkHeightActionRuntime, OwnerThreadMayAdvanceDuringTaskCallback)
{
  auto backend = std::make_shared<FakeOwner>();
  Runtime runtime(hardware_config(), true, backend);
  ASSERT_TRUE(runtime.set_lifecycle_active(true, at_ms(1)));
  ASSERT_TRUE(runtime.accept_goal(goal(), at_ms(2)));
  ASSERT_TRUE(runtime.bind_owner_authority(binding_for(goal()), at_ms(3)));
  // 回调先取now=5，随后Owner线程产出6 ms帧；不是steady_clock倒退。
  backend->observations.push_back({feedback(10U), cycle_for({}, 10U, 6)});
  EXPECT_NE(State::kFaultHold, runtime.tick(at_ms(5)).state);
  EXPECT_TRUE(runtime.cancel_goal({10U, 4U}, at_ms(5)));
  EXPECT_EQ(State::kCancelledHold, runtime.snapshot().state);
}

TEST(SetForkHeightActionRuntime, DelayedFrameCannotRegressClockOrRefreshStaleFeedback)
{
  auto backend = std::make_shared<FakeOwner>();
  Runtime runtime(hardware_config(), true, backend);
  ASSERT_TRUE(runtime.set_lifecycle_active(true, at_ms(1)));
  ASSERT_TRUE(runtime.accept_goal(goal(), at_ms(2)));
  ASSERT_TRUE(runtime.bind_owner_authority(binding_for(goal()), at_ms(3)));
  backend->observations.push_back({feedback(10U), cycle_for({}, 10U, 4)});
  runtime.tick(at_ms(10));
  backend->observations.push_back({feedback(11U), cycle_for({}, 11U, 9)});
  const auto delayed = runtime.tick(at_ms(300));
  EXPECT_NE(State::kFaultHold, delayed.state);
  EXPECT_EQ(State::kOperationalHold, delayed.state);
  EXPECT_TRUE(delayed.park_required);
  EXPECT_EQ("hardware feedback lease expired", delayed.detail);
}

TEST(SetForkHeightActionRuntime, WrongAckNeverDispatchesMotionAndSendsPark)
{
  using Message = tjy_forklift_interfaces::msg::HardwareFeedback;
  const auto action_goal = goal();
  auto backend = std::make_shared<FakeOwner>();
  Runtime runtime(hardware_config(), true, backend);
  ASSERT_TRUE(runtime.set_lifecycle_active(true, at_ms(1)));
  ASSERT_TRUE(runtime.accept_goal(action_goal, at_ms(2)));
  ASSERT_TRUE(runtime.bind_owner_authority(binding_for(action_goal), at_ms(3)));
  auto wrong = feedback(10U);
  wrong.accepted_authority = Message::AUTHORITY_DOCKING;
  backend->observations.push_back({wrong, std::nullopt});

  const auto held = runtime.tick(at_ms(4));
  EXPECT_EQ(State::kOperationalHold, held.state);
  EXPECT_TRUE(held.park_required);
  EXPECT_TRUE(held.task_preserved);
  ASSERT_EQ(1U, backend->heartbeats.size());
  EXPECT_TRUE(backend->heartbeats.back().park);
  EXPECT_TRUE(std::holds_alternative<hw::ParkIntent>(
      backend->heartbeats.back().intent.payload));
}

TEST(SetForkHeightActionRuntime, SubmissionFailureCancelsIdentityAndKeepsParking)
{
  const auto action_goal = goal();
  auto backend = std::make_shared<FakeOwner>();
  Runtime runtime(hardware_config(), true, backend);
  ASSERT_TRUE(runtime.set_lifecycle_active(true, at_ms(1)));
  ASSERT_TRUE(runtime.accept_goal(action_goal, at_ms(2)));
  ASSERT_TRUE(runtime.bind_owner_authority(binding_for(action_goal), at_ms(3)));
  backend->reject_next_submission = true;
  backend->observations.push_back({feedback(10U), std::nullopt});

  const auto failed = runtime.tick(at_ms(4));
  EXPECT_EQ(State::kCancelledHold, failed.state);
  EXPECT_TRUE(failed.park_required);
  EXPECT_TRUE(failed.task_preserved);
  EXPECT_FALSE(failed.process_should_exit);
  ASSERT_EQ(1U, backend->holds.size());
  runtime.tick(at_ms(5));
  ASSERT_GE(backend->heartbeats.size(), 2U);
  EXPECT_TRUE(backend->heartbeats.back().park);
  EXPECT_FALSE(runtime.set_lifecycle_active(true, at_ms(6)));
  EXPECT_FALSE(runtime.accept_goal(action_goal, at_ms(7)));
}

TEST(SetForkHeightActionRuntime, CancelAndDeactivateHoldWithoutReplayingMotion)
{
  for (const bool cancel : {false, true}) {
    const auto action_goal = goal(12U, cancel ? 8U : 9U);
    auto backend = std::make_shared<FakeOwner>();
    Runtime runtime(hardware_config(), true, backend);
    ASSERT_TRUE(runtime.set_lifecycle_active(true, at_ms(1)));
    ASSERT_TRUE(runtime.accept_goal(action_goal, at_ms(2)));
    ASSERT_TRUE(runtime.bind_owner_authority(binding_for(action_goal), at_ms(3)));
    backend->observations.push_back({feedback(10U), std::nullopt});
    runtime.tick(at_ms(4));
    ASSERT_FALSE(backend->heartbeats.empty());
    ASSERT_FALSE(backend->heartbeats.back().park);

    if (cancel) {
      EXPECT_TRUE(runtime.cancel_goal(
          {action_goal.mission_epoch, action_goal.action_token}, at_ms(5)));
    } else {
      EXPECT_TRUE(runtime.set_lifecycle_active(false, at_ms(5)));
    }
    runtime.tick(at_ms(6));
    ASSERT_FALSE(backend->holds.empty());
    ASSERT_TRUE(backend->heartbeats.back().park);
    const auto parked_count = backend->heartbeats.size();
    runtime.tick(at_ms(7));
    EXPECT_EQ(parked_count, backend->heartbeats.size());
    EXPECT_FALSE(runtime.snapshot().process_should_exit);
    EXPECT_TRUE(runtime.snapshot().task_preserved);
  }
}

}  // namespace
