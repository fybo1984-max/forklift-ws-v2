#ifndef TJY_FORKLIFT_HARDWARE__SET_FORK_HEIGHT_LIFECYCLE_NODE_HPP_
#define TJY_FORKLIFT_HARDWARE__SET_FORK_HEIGHT_LIFECYCLE_NODE_HPP_

#include <chrono>
#include <memory>
#include <mutex>
#include <optional>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_hardware/hardware_runtime_config.hpp"
#include "tjy_forklift_hardware/set_fork_height_action_runtime.hpp"
#include "tjy_forklift_interfaces/action/set_fork_height.hpp"

namespace tjy_forklift_hardware
{

// Action transport only. The sole-owner backend and authority binding are
// injected directly by a reviewed same-process composition; this node has no
// VehicleIntent publisher, CAN transport, command encoder or default backend.
class SetForkHeightLifecycleNode final : public rclcpp_lifecycle::LifecycleNode
{
public:
  using Action = tjy_forklift_interfaces::action::SetForkHeight;
  using GoalHandle = rclcpp_action::ServerGoalHandle<Action>;
  using TimePoint = SetForkHeightActionRuntime::TimePoint;

  SetForkHeightLifecycleNode(
    HardwareRuntimeConfig hardware,
    tjy_forklift_config::MissionConfiguration mission,
    std::shared_ptr<SetForkHeightOwnerBackend> backend = nullptr,
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  SetForkHeightLifecycleNode(const SetForkHeightLifecycleNode &) = delete;
  SetForkHeightLifecycleNode & operator=(const SetForkHeightLifecycleNode &) = delete;

  bool bind_owner_authority(
    SetForkHeightOwnerAuthorityBinding binding, TimePoint now) noexcept;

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
  rclcpp_action::GoalResponse goal_callback(
    const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const Action::Goal> goal) noexcept;
  rclcpp_action::CancelResponse cancel_callback(
    const std::shared_ptr<GoalHandle> goal_handle) noexcept;
  void accepted_callback(const std::shared_ptr<GoalHandle> goal_handle) noexcept;
  void runtime_tick() noexcept;
  void request_hold_locked(const char * reason) noexcept;
  void publish_feedback_locked(const SetForkHeightServerSnapshot & snapshot);
  void finish_goal_locked(
    const SetForkHeightServerSnapshot & snapshot,
    bool canceled = false);
  void reset_ros_resources_locked() noexcept;

  const tjy_forklift_config::MissionConfiguration mission_;
  const std::chrono::nanoseconds timer_period_;
  SetForkHeightActionRuntime runtime_;
  std::mutex mutex_;
  // 成员按逆序析构：先销毁server，再释放未终态GoalHandle，避免ROS上下文
  // 关闭后GoalHandle析构自动重发取消结果。
  std::shared_ptr<GoalHandle> active_goal_;
  rclcpp_action::Server<Action>::SharedPtr action_server_;
  rclcpp::TimerBase::SharedPtr runtime_timer_;
  std::optional<SetForkHeightOwnerAuthorityBinding> staged_authority_binding_;
  bool configured_{false};
  bool lifecycle_active_{false};
  bool cancel_requested_{false};
};

}  // namespace tjy_forklift_hardware

#endif  // TJY_FORKLIFT_HARDWARE__SET_FORK_HEIGHT_LIFECYCLE_NODE_HPP_
