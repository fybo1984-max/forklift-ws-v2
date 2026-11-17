#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <thread>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp>

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_hardware/can_owner_lifecycle_node.hpp"

namespace
{

namespace hw = tjy_forklift_hardware;
using namespace std::chrono_literals;
using CallbackReturn =
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

struct FakeClockState
{
  hw::MonotonicTime now{};
  bool real_time{};
};

class FakeClock final : public hw::MonotonicClockSource
{
public:
  explicit FakeClock(std::shared_ptr<FakeClockState> state)
  : state_(std::move(state)) {}

  hw::MonotonicTime now() noexcept override
  {
    return state_->real_time ? std::chrono::steady_clock::now() : state_->now;
  }

private:
  std::shared_ptr<FakeClockState> state_;
};

struct FakeTransportState
{
  std::mutex mutex;
  std::deque<hw::TransportReceiveResult> steering;
  std::deque<hw::TransportReceiveResult> drive_lift;
  std::vector<std::pair<hw::CanBusRole, hw::CanFrame>> writes;
};

class FakeTransport final : public hw::OwnedCanTransport
{
public:
  explicit FakeTransport(std::shared_ptr<FakeTransportState> state)
  : state_(std::move(state)) {}

  bool owns_pair() const noexcept override
  {
    return true;
  }

  hw::TransportSendResult send(
    hw::CanBusRole bus, const hw::CanFrame & frame) noexcept override
  {
    const std::lock_guard<std::mutex> lock(state_->mutex);
    state_->writes.emplace_back(bus, frame);
    return {true, 0};
  }

  hw::TransportReceiveResult receive(hw::CanBusRole bus) noexcept override
  {
    const std::lock_guard<std::mutex> lock(state_->mutex);
    auto & queue = bus == hw::CanBusRole::kSteering ?
      state_->steering : state_->drive_lift;
    if (!queue.empty()) {
      const auto result = queue.front();
      queue.pop_front();
      return result;
    }
    hw::TransportReceiveResult output;
    output.kind = hw::TransportReceiveKind::kWouldBlock;
    output.bus = bus;
    return output;
  }

private:
  std::shared_ptr<FakeTransportState> state_;
};

class FakeLinkMonitor final : public hw::OwnedCanLinkMonitor
{
public:
  bool valid() const noexcept override
  {
    return true;
  }

  hw::CanLinkMonitorReceiveResult receive() noexcept override
  {
    hw::CanLinkMonitorReceiveResult output;
    output.kind = hw::CanLinkMonitorReceiveKind::kSnapshots;
    output.snapshots[0] = {
      hw::CanBusRole::kSteering, hw::CanLinkState::kErrorActive, {}};
    output.snapshots[1] = {
      hw::CanBusRole::kDriveLift, hw::CanLinkState::kErrorActive, {}};
    output.count = 2U;
    return output;
  }
};

class FakeAuthorityEpochs final : public hw::AuthorityEpochPersistence
{
public:
  bool ready() const noexcept override
  {
    return true;
  }

  std::uint64_t high_watermark() const noexcept override
  {
    return high_watermark_;
  }

  bool advance_to(std::uint64_t epoch) noexcept override
  {
    if (epoch <= high_watermark_) {
      return false;
    }
    high_watermark_ = epoch;
    return true;
  }

  bool fault_latched() const noexcept override
  {
    return false;
  }

private:
  std::uint64_t high_watermark_{1U};
};

hw::TransportReceiveResult data(
  hw::CanBusRole bus, const hw::CanFrame & frame)
{
  hw::TransportReceiveResult output;
  output.kind = hw::TransportReceiveKind::kData;
  output.bus = bus;
  output.frame = frame;
  return output;
}

struct RuntimeHarness
{
  std::shared_ptr<FakeClockState> clock = std::make_shared<FakeClockState>();
  std::shared_ptr<FakeTransportState> transport =
    std::make_shared<FakeTransportState>();
};

std::unique_ptr<hw::CanOwnerRuntime> make_runtime(
  const hw::HardwareRuntimeConfig & config,
  const RuntimeHarness & harness)
{
  {
    const std::lock_guard<std::mutex> lock(harness.transport->mutex);
    harness.transport->steering.push_back(data(
        hw::CanBusRole::kSteering,
        hw::make_frame(hw::kSteeringFeedbackId, {0, 0, 0x92, 0xD8, 0, 0, 0})));
    harness.transport->steering.push_back(data(
        hw::CanBusRole::kSteering,
        hw::make_frame(hw::kForkHeightPdoId, {0x0E, 0x4E, 0, 0, 0, 0})));
    harness.transport->drive_lift.push_back(data(
        hw::CanBusRole::kDriveLift,
        hw::make_frame(hw::kTractionFeedbackId, {0, 0, 0, 0, 0, 0, 0, 0})));
    harness.transport->drive_lift.push_back(data(
        hw::CanBusRole::kDriveLift,
        hw::make_frame(hw::kFaultFeedbackId, {0, 0, 0, 0, 0, 0, 0, 0})));
  }

  auto session = std::make_unique<hw::CanOwnerSendSession>(
    hw::make_can_owner_send_session_config(config),
    std::make_unique<FakeTransport>(harness.transport),
    std::make_unique<FakeClock>(harness.clock));
  auto event_loop = std::make_unique<hw::CanOwnerEventLoop>(
    hw::make_can_owner_event_loop_config(config), std::move(session));
  return std::make_unique<hw::CanOwnerRuntime>(
    std::make_unique<FakeLinkMonitor>(), std::move(event_loop),
    std::make_unique<FakeAuthorityEpochs>(), config.operating_mode);
}

std::size_t write_count(const RuntimeHarness & harness)
{
  const std::lock_guard<std::mutex> lock(harness.transport->mutex);
  return harness.transport->writes.size();
}

class CanOwnerLifecycleNodeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    if (!rclcpp::ok()) {
      int argc = 0;
      char ** argv = nullptr;
      rclcpp::init(argc, argv);
    }
  }

  static void TearDownTestSuite()
  {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }

  static hw::HardwareRuntimeConfig config(
    hw::CanOwnerOperatingMode mode = hw::CanOwnerOperatingMode::kProduction)
  {
    return hw::make_hardware_runtime_config(
      tjy_forklift_config::parse_vehicle_configuration_file(
        TJY_VEHICLE_CONFIG_PATH), mode);
  }

  static void spin_cycles(
    rclcpp::executors::SingleThreadedExecutor & executor,
    const std::shared_ptr<FakeClockState> & clock,
    std::size_t count)
  {
    for (std::size_t index = 0U; index < count; ++index) {
      clock->now += 3ms;
      std::this_thread::sleep_for(4ms);
      executor.spin_some();
    }
  }
};

TEST_F(CanOwnerLifecycleNodeTest, DeactivationKeepsParkingAndRejectsCleanup)
{
  const auto values = config();
  RuntimeHarness harness;
  auto node = std::make_shared<hw::CanOwnerLifecycleNode>(
    values,
    [&harness](const hw::HardwareRuntimeConfig & input) {
      hw::CanOwnerRuntimeOpenResult output;
      output.runtime = make_runtime(input, harness);
      return output;
    });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());

  CallbackReturn callback = CallbackReturn::ERROR;
  static_cast<void>(node->configure(callback));
  ASSERT_EQ(CallbackReturn::SUCCESS, callback);
  callback = CallbackReturn::ERROR;
  static_cast<void>(node->activate(callback));
  ASSERT_EQ(CallbackReturn::SUCCESS, callback);

  spin_cycles(executor, harness.clock, 12U);
  auto observation = node->latest_direct_observation();
  ASSERT_TRUE(observation.has_value());
  EXPECT_TRUE(observation->lifecycle_active);
  EXPECT_FALSE(observation->terminal_hold_latched);

  callback = CallbackReturn::ERROR;
  static_cast<void>(node->deactivate(callback));
  ASSERT_EQ(CallbackReturn::SUCCESS, callback);
  observation = node->latest_direct_observation();
  ASSERT_TRUE(observation.has_value());
  EXPECT_FALSE(observation->lifecycle_active);
  EXPECT_TRUE(observation->terminal_hold_latched);

  callback = CallbackReturn::SUCCESS;
  static_cast<void>(node->cleanup(callback));
  EXPECT_EQ(CallbackReturn::FAILURE, callback);

  const auto writes_before = write_count(harness);
  spin_cycles(executor, harness.clock, 30U);
  observation = node->latest_direct_observation();
  ASSERT_TRUE(observation.has_value());
  EXPECT_TRUE(observation->cycle.owner.shutdown_hold);
  EXPECT_FALSE(observation->cycle.process_should_exit);
  ASSERT_TRUE(observation->cycle.owner.session.has_value());
  EXPECT_EQ(
    hw::DecisionKind::kPark,
    observation->cycle.owner.session->owner.arbitration.kind);
  EXPECT_GT(write_count(harness), writes_before);

  executor.remove_node(node->get_node_base_interface());
}

TEST_F(CanOwnerLifecycleNodeTest, ParkOnlyModeHasNoBusinessInputsAndKeepsParking)
{
  const auto values = config(hw::CanOwnerOperatingMode::kParkOnlyAcceptance);
  RuntimeHarness harness;
  auto node = std::make_shared<hw::CanOwnerLifecycleNode>(
    values,
    [&harness](const hw::HardwareRuntimeConfig & input) {
      hw::CanOwnerRuntimeOpenResult output;
      output.runtime = make_runtime(input, harness);
      return output;
    });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());

  CallbackReturn callback = CallbackReturn::ERROR;
  static_cast<void>(node->configure(callback));
  ASSERT_EQ(CallbackReturn::SUCCESS, callback);
  callback = CallbackReturn::ERROR;
  static_cast<void>(node->activate(callback));
  ASSERT_EQ(CallbackReturn::SUCCESS, callback);

  EXPECT_EQ(
    node->count_subscribers(values.ros.control_authority_topic), 0U);
  EXPECT_EQ(node->count_subscribers(values.ros.vehicle_intent_topic), 0U);
  EXPECT_EQ(node->count_subscribers(values.ros.mission_load_state_topic), 0U);
  EXPECT_EQ(node->count_subscribers(values.ros.safety_gate_topic), 0U);
  EXPECT_EQ(node->count_subscribers(values.ros.parking_hold_request_topic), 0U);

  spin_cycles(executor, harness.clock, 30U);
  const auto observation = node->latest_direct_observation();
  ASSERT_TRUE(observation.has_value());
  EXPECT_TRUE(observation->cycle.owner.shutdown_hold);
  ASSERT_TRUE(observation->cycle.owner.session.has_value());
  EXPECT_EQ(
    observation->cycle.owner.session->owner.arbitration.authority,
    hw::ControlAuthority::kNone);
  if (observation->cycle.owner.session->write.has_value()) {
    EXPECT_EQ(
      observation->cycle.owner.session->write->kind,
      hw::OwnerSessionWriteKind::kParking);
  }
  {
    const std::lock_guard<std::mutex> lock(harness.transport->mutex);
    const auto h2_park = hw::build_drive_lift_group(
      hw::DriveLiftAction::kStop, 0U);
    const auto h0_target = hw::build_steering_target(55442);
    const auto h0_prefix = hw::make_frame(hw::kControlPrefixId, {});
    EXPECT_TRUE(std::all_of(
      harness.transport->writes.begin(), harness.transport->writes.end(),
      [&h2_park, &h0_target, &h0_prefix](const auto & write) {
        if (write.first == hw::CanBusRole::kDriveLift) {
          return std::any_of(
            h2_park.begin(), h2_park.end(),
            [&write](const hw::CanFrame & frame) {return write.second == frame;});
        }
        return write.first == hw::CanBusRole::kSteering &&
               (write.second == h0_target || write.second == h0_prefix);
      }));
  }

  const hw::IntentEnvelope intent{
    hw::IntentSource::kNavigation, 1U, 1U,
    hw::BaseMotionIntent{0.10, 0.0}};
  EXPECT_EQ(
    node->submit_same_process_intent(intent),
    hw::SubmitResult::kRejectedNoAuthority);

  executor.remove_node(node->get_node_base_interface());
}

TEST_F(CanOwnerLifecycleNodeTest, EarlyTimerDoesNotEraseLastExecutedCycleEvidence)
{
  const auto values = config(hw::CanOwnerOperatingMode::kParkOnlyAcceptance);
  RuntimeHarness harness;
  auto node = std::make_shared<hw::CanOwnerLifecycleNode>(
    values,
    [&harness](const hw::HardwareRuntimeConfig & input) {
      hw::CanOwnerRuntimeOpenResult output;
      output.runtime = make_runtime(input, harness);
      return output;
    });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());

  CallbackReturn callback = CallbackReturn::ERROR;
  static_cast<void>(node->configure(callback));
  ASSERT_EQ(CallbackReturn::SUCCESS, callback);
  callback = CallbackReturn::ERROR;
  static_cast<void>(node->activate(callback));
  ASSERT_EQ(CallbackReturn::SUCCESS, callback);

  harness.clock->now += 3ms;
  std::this_thread::sleep_for(4ms);
  executor.spin_some();
  const auto executed = node->latest_direct_observation();
  ASSERT_TRUE(executed.has_value());
  ASSERT_TRUE(executed->cycle.owner.cycle_executed);
  ASSERT_TRUE(executed->cycle.owner.session.has_value());
  EXPECT_TRUE(
    executed->cycle.owner.session->successful_heartbeat_write_at[0U].has_value() ||
    executed->cycle.owner.session->successful_heartbeat_write_at[1U].has_value());

  // 墙钟timer再次到期，但注入的owner单调时钟没有前进，模拟真实调度中的
  // 提前回调；对外证据必须仍是上一条完整执行周期。
  std::this_thread::sleep_for(4ms);
  executor.spin_some();
  const auto after_early_callback = node->latest_direct_observation();
  ASSERT_TRUE(after_early_callback.has_value());
  EXPECT_TRUE(after_early_callback->cycle.owner.cycle_executed);
  EXPECT_TRUE(after_early_callback->cycle.owner.session.has_value());
  EXPECT_EQ(
    executed->cycle.owner.observed_at,
    after_early_callback->cycle.owner.observed_at);

  executor.remove_node(node->get_node_base_interface());
}

TEST_F(CanOwnerLifecycleNodeTest, RealClockParkBindingProducesFreshInsertionPhysicalState)
{
  const auto values = config();
  RuntimeHarness harness;
  harness.clock->real_time = true;
  auto node = std::make_shared<hw::CanOwnerLifecycleNode>(
    values, [&harness](const hw::HardwareRuntimeConfig & input) {
      hw::CanOwnerRuntimeOpenResult output;
      output.runtime = make_runtime(input, harness);
      return output;
    });
  auto inputs = std::make_shared<rclcpp::Node>("insertion_test_inputs");
  auto authority = inputs->create_publisher<tjy_forklift_interfaces::msg::ControlAuthority>(
    values.ros.control_authority_topic, 10);
  auto gate = inputs->create_publisher<tjy_forklift_interfaces::msg::SafetyGate>(
    values.ros.safety_gate_topic, 10);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  executor.add_node(inputs);
  CallbackReturn callback = CallbackReturn::ERROR;
  static_cast<void>(node->configure(callback));
  ASSERT_EQ(CallbackReturn::SUCCESS, callback);
  static_cast<void>(node->activate(callback));
  ASSERT_EQ(CallbackReturn::SUCCESS, callback);

  const auto pump = [&]() {
      // 真实单调时钟使run_due_cycle的取样晚于timer入口，复现现场时序。
      tjy_forklift_interfaces::msg::ControlAuthority grant;
      grant.authority = grant.AUTHORITY_DOCKING;
      grant.epoch = 2U;
      authority->publish(grant);
      tjy_forklift_interfaces::msg::SafetyGate safe;
      safe.motion_permitted = true;
      safe.stationary = true;
      safe.stationary_feedback_fresh = true;
      safe.gate_revision = 1U;
      gate->publish(safe);
      {
        const std::lock_guard<std::mutex> lock(harness.transport->mutex);
        harness.transport->steering.push_back(data(hw::CanBusRole::kSteering,
            hw::make_frame(hw::kSteeringFeedbackId, {0, 0, 0x92, 0xD8, 0, 0, 0})));
        harness.transport->steering.push_back(data(hw::CanBusRole::kSteering,
            hw::make_frame(hw::kForkHeightPdoId, {0x0E, 0x4E, 0, 0, 0, 0})));
        harness.transport->drive_lift.push_back(data(hw::CanBusRole::kDriveLift,
            hw::make_frame(hw::kTractionFeedbackId, {0, 0, 0, 0, 0, 0, 0, 0})));
        harness.transport->drive_lift.push_back(data(hw::CanBusRole::kDriveLift,
            hw::make_frame(hw::kFaultFeedbackId, {0, 0, 0, 0, 0, 0, 0, 0})));
      }
      std::this_thread::sleep_for(4ms);
      executor.spin_some();
    };
  for (int index = 0; index < 20; ++index) {pump();}
  ASSERT_EQ(hw::SubmitResult::kAccepted, node->submit_same_process_intent(
      {hw::IntentSource::kDocking, 2U, 1U, hw::ParkIntent{}}));
  pump();
  hw::OwnerDockingTransferBinding binding;
  binding.mission_epoch = 1U;
  binding.action_token = 5U;
  binding.owner_authority_epoch = 2U;
  binding.authority_token = 2U;
  binding.operation = hw::OwnerDockingTransferOperation::kInsert;
  binding.initial_intent_sequence = 1U;
  ASSERT_TRUE(node->bind_docking_transfer_action(binding));
  for (int index = 0; index < 3; ++index) {pump();}
  const auto observed = node->latest_direct_observation();
  ASSERT_TRUE(observed.has_value());
  ASSERT_TRUE(observed->docking_transfer_status.has_value());
  EXPECT_TRUE(observed->docking_transfer_status->feedback_consistent);
  EXPECT_TRUE(observed->docking_transfer_status->lift_moving_known);
  EXPECT_FALSE(observed->docking_transfer_status->lift_moving);
  EXPECT_EQ(5U, observed->docking_transfer_status->action_token);
  executor.remove_node(inputs);
  executor.remove_node(node->get_node_base_interface());
}

TEST_F(CanOwnerLifecycleNodeTest, MissingRuntimeFailureCanRetryCleanly)
{
  const auto values = config();
  RuntimeHarness harness;
  std::size_t open_calls = 0U;
  auto node = std::make_shared<hw::CanOwnerLifecycleNode>(
    values,
    [&harness, &open_calls](const hw::HardwareRuntimeConfig & input) {
      ++open_calls;
      hw::CanOwnerRuntimeOpenResult output;
      if (open_calls == 1U) {
        output.failure = hw::CanOwnerRuntimeOpenFailure::kTransportOpenFailed;
        output.detail = "injected no-runtime failure";
      } else {
        output.runtime = make_runtime(input, harness);
      }
      return output;
    });

  CallbackReturn callback = CallbackReturn::SUCCESS;
  static_cast<void>(node->configure(callback));
  EXPECT_EQ(CallbackReturn::FAILURE, callback);
  EXPECT_FALSE(node->owner_runtime_acquired());
  EXPECT_FALSE(node->latest_direct_observation().has_value());

  callback = CallbackReturn::ERROR;
  static_cast<void>(node->configure(callback));
  EXPECT_EQ(CallbackReturn::SUCCESS, callback);
  EXPECT_TRUE(node->owner_runtime_acquired());
  EXPECT_EQ(2U, open_calls);
}

TEST_F(CanOwnerLifecycleNodeTest, ContradictoryOpenerRetainsOwnerInTerminalHold)
{
  const auto values = config();
  RuntimeHarness harness;
  auto node = std::make_shared<hw::CanOwnerLifecycleNode>(
    values,
    [&harness](const hw::HardwareRuntimeConfig & input) {
      hw::CanOwnerRuntimeOpenResult output;
      output.runtime = make_runtime(input, harness);
      output.failure = hw::CanOwnerRuntimeOpenFailure::kAssemblyFailed;
      output.detail = "injected contradictory ownership";
      return output;
    });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());

  CallbackReturn callback = CallbackReturn::SUCCESS;
  static_cast<void>(node->configure(callback));
  ASSERT_EQ(CallbackReturn::FAILURE, callback);
  EXPECT_TRUE(node->owner_runtime_acquired());

  spin_cycles(executor, harness.clock, 12U);
  const auto observation = node->latest_direct_observation();
  ASSERT_TRUE(observation.has_value());
  EXPECT_FALSE(observation->lifecycle_active);
  EXPECT_TRUE(observation->terminal_hold_latched);
  EXPECT_TRUE(observation->cycle.owner.shutdown_hold);
  EXPECT_FALSE(observation->cycle.process_should_exit);
  EXPECT_GT(write_count(harness), 0U);

  executor.remove_node(node->get_node_base_interface());
}

}  // namespace
