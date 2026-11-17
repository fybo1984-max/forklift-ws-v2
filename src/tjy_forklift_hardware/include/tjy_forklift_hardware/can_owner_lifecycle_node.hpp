#ifndef TJY_FORKLIFT_HARDWARE__CAN_OWNER_LIFECYCLE_NODE_HPP_
#define TJY_FORKLIFT_HARDWARE__CAN_OWNER_LIFECYCLE_NODE_HPP_

#include <chrono>
#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>

#include "tjy_forklift_hardware/can_owner_runtime_factory.hpp"
#include "tjy_forklift_hardware/owner_docking_transfer_status_adapter.hpp"
#include "tjy_forklift_hardware/parking_hold_request_inbox.hpp"
#include "tjy_forklift_hardware/ros_owner_adapter.hpp"
#include "tjy_forklift_hardware/safety_context_adapter.hpp"

namespace tjy_forklift_hardware
{

// The default-disabled executable injects the sole production factory only
// after its YAML gate has passed. Keeping the opener explicit prevents any
// node or component from gaining an implicit path to open PF_CAN.
using CanOwnerRuntimeOpener = std::function<CanOwnerRuntimeOpenResult(
    const HardwareRuntimeConfig &)>;

struct CanOwnerDirectObservation
{
  // All fields are derived under the lifecycle node's serialization mutex
  // from one sole-owner cycle. Consumers must still enforce their own
  // revision floors; this copy is not a queue and never extends a lease.
  CanOwnerRuntimeCycle cycle;
  tjy_forklift_interfaces::msg::HardwareFeedback feedback;
  std::optional<tjy_forklift_interfaces::msg::DockingTransferStatus>
    docking_transfer_status;
  // 这是H0/H2最近一次成功完成的周期心跳。PARK、转向、牵引和升降只是
  // 同一60 ms周期包的不同载荷；冷启动一次性帧不计入。时间保持在owner的
  // steady-clock域内，readiness无需信任ROS时间即可检查YAML租约。
  // Index 0 is drive/lift (H2); index 1 is steering (H0).
  std::array<std::optional<MonotonicTime>, 2> successful_heartbeat_write_at{};
  bool lifecycle_active{false};
  bool terminal_hold_latched{false};
  bool input_fault_latched{false};
};

class CanOwnerLifecycleNode final : public rclcpp_lifecycle::LifecycleNode
{
public:
  CanOwnerLifecycleNode(
    HardwareRuntimeConfig config,
    CanOwnerRuntimeOpener runtime_opener,
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~CanOwnerLifecycleNode() override;

  CanOwnerLifecycleNode(const CanOwnerLifecycleNode &) = delete;
  CanOwnerLifecycleNode & operator=(const CanOwnerLifecycleNode &) = delete;

  // Only a reviewed same-process composition may attach a mission/action
  // identity to the decision already accepted by this sole owner. A ROS topic
  // is deliberately not used for this capability because ordinary graph
  // participants must not be able to authenticate physical transfer state.
  bool bind_docking_transfer_action(
    const OwnerDockingTransferBinding & binding) noexcept;
  bool release_docking_transfer_action(
    OwnerDockingActionIdentity identity) noexcept;
  SubmitResult submit_same_process_intent(const IntentEnvelope & intent) noexcept;
  std::optional<CanOwnerDirectObservation> latest_direct_observation() noexcept;
  // 只读回答configure失败后是否仍持有owner资源，供入口决定必须继续PARK
  // 还是可以在尚未打开CAN时立即非零退出。
  bool owner_runtime_acquired() noexcept;

protected:
  using CallbackReturn =
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_error(const rclcpp_lifecycle::State & state) override;

private:
  bool park_only_acceptance() const noexcept;
  void authority_callback(
    const tjy_forklift_interfaces::msg::ControlAuthority & message) noexcept;
  void intent_callback(
    const tjy_forklift_interfaces::msg::VehicleIntent & message) noexcept;
  void mission_load_callback(
    const tjy_forklift_interfaces::msg::MissionLoadState & message) noexcept;
  void safety_gate_callback(
    const tjy_forklift_interfaces::msg::SafetyGate & message) noexcept;
  void parking_hold_request_callback(
    const tjy_forklift_interfaces::msg::ParkingHoldRequest & message) noexcept;
  void owner_timer_callback() noexcept;

  void latch_input_fault_locked(const char * reason) noexcept;
  void latch_terminal_hold_locked(const char * reason) noexcept;
  void reset_unowned_ros_resources_locked() noexcept;
  bool feedback_changed(
    const tjy_forklift_interfaces::msg::HardwareFeedback & message) const noexcept;
  bool context_changed(
    const tjy_forklift_interfaces::msg::SafetyContext & message) const noexcept;
  bool docking_status_changed(
    const tjy_forklift_interfaces::msg::DockingTransferStatus & message) const noexcept;

  const HardwareRuntimeConfig config_;
  CanOwnerRuntimeOpener runtime_opener_;
  std::unique_ptr<CanOwnerRuntime> runtime_;
  SafetyGateInbox safety_gate_inbox_;
  HardwareFeedbackAdapter feedback_adapter_;
  SafetyContextAdapter safety_context_adapter_;
  OwnerDockingTransferStatusAdapter docking_status_adapter_;
  ParkingHoldRequestInbox parking_hold_request_inbox_;
  const std::chrono::nanoseconds context_publish_period_;
  OwnerLifecycleSafetyState lifecycle_safety_;
  std::mutex mutex_;

  rclcpp_lifecycle::LifecyclePublisher<
    tjy_forklift_interfaces::msg::HardwareFeedback>::SharedPtr feedback_publisher_;
  rclcpp_lifecycle::LifecyclePublisher<
    tjy_forklift_interfaces::msg::SafetyContext>::SharedPtr context_publisher_;
  rclcpp_lifecycle::LifecyclePublisher<
    tjy_forklift_interfaces::msg::DockingTransferStatus>::SharedPtr
    docking_status_publisher_;
  rclcpp::Subscription<tjy_forklift_interfaces::msg::ControlAuthority>::SharedPtr
    authority_subscription_;
  rclcpp::Subscription<tjy_forklift_interfaces::msg::VehicleIntent>::SharedPtr
    intent_subscription_;
  rclcpp::Subscription<tjy_forklift_interfaces::msg::MissionLoadState>::SharedPtr
    mission_load_subscription_;
  rclcpp::Subscription<tjy_forklift_interfaces::msg::SafetyGate>::SharedPtr
    safety_gate_subscription_;
  rclcpp::Subscription<tjy_forklift_interfaces::msg::ParkingHoldRequest>::SharedPtr
    parking_hold_request_subscription_;
  rclcpp::TimerBase::SharedPtr owner_timer_;
  std::optional<tjy_forklift_interfaces::msg::HardwareFeedback> last_feedback_;
  std::optional<tjy_forklift_interfaces::msg::SafetyContext> last_context_;
  std::optional<tjy_forklift_interfaces::msg::DockingTransferStatus>
    last_docking_status_;
  std::optional<CanOwnerRuntimeCycle> last_owner_cycle_;
  std::uint64_t startup_fault_clear_write_count_{};
  std::uint64_t startup_contactor_close_write_count_{};
  std::optional<MonotonicTime> next_fork_diagnostic_at_;
  std::optional<DriveLiftAction> last_logged_fork_action_;
  std::optional<MonotonicTime> next_context_publish_at_;
  std::optional<DecisionKind> last_logged_decision_kind_;
  std::optional<DecisionBlocker> last_logged_decision_blocker_;
  bool base_nonzero_logged_{false};
  bool feedback_publishing_enabled_{false};
  bool context_publishing_enabled_{false};
  bool docking_status_publishing_enabled_{false};
  bool fault_logged_{false};
};

}  // namespace tjy_forklift_hardware

#endif  // TJY_FORKLIFT_HARDWARE__CAN_OWNER_LIFECYCLE_NODE_HPP_
