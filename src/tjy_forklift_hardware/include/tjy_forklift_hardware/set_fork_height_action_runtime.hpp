#ifndef TJY_FORKLIFT_HARDWARE__SET_FORK_HEIGHT_ACTION_RUNTIME_HPP_
#define TJY_FORKLIFT_HARDWARE__SET_FORK_HEIGHT_ACTION_RUNTIME_HPP_

#include <chrono>
#include <memory>
#include <optional>

#include "tjy_forklift_hardware/set_fork_height_server_core.hpp"
#include "tjy_forklift_interfaces/msg/hardware_feedback.hpp"

namespace tjy_forklift_hardware
{

// A single observation comes directly from the sole-owner composition. The
// optional fields allow authority feedback to arrive before a heartbeat has an
// exact owner-cycle receipt; no ROS topic is introduced for owner internals.
struct SetForkHeightOwnerObservation
{
  std::optional<tjy_forklift_interfaces::msg::HardwareFeedback> feedback;
  std::optional<CanOwnerRuntimeCycle> cycle;
};

// Production must inject the one implementation that is colocated with the
// dual-CAN owner. This interface does not open CAN and cannot encode a frame.
class SetForkHeightOwnerBackend
{
public:
  virtual ~SetForkHeightOwnerBackend() = default;

  virtual bool submit_heartbeat(const SetForkHeightIntentHeartbeat & heartbeat) = 0;
  virtual void request_hold(OwnerDockingActionIdentity identity) noexcept = 0;
  // 完成后必须同时释放唯一Owner中的装卸身份，否则下一阶段即使使用新
  // action token，也会被上一阶段遗留的物理状态绑定拒绝。
  virtual bool release_action(OwnerDockingActionIdentity identity) noexcept = 0;
  virtual std::optional<SetForkHeightOwnerObservation> take_observation() noexcept = 0;
};

// Bounded bridge from an action/lifecycle wrapper to the accepted pure core.
// It preserves the exact owner authority binding and forwards only typed,
// leased heartbeats to an explicitly injected sole-owner backend.
class SetForkHeightActionRuntime final
{
public:
  using Clock = std::chrono::steady_clock;
  using TimePoint = Clock::time_point;
  using Action = tjy_forklift_interfaces::action::SetForkHeight;

  SetForkHeightActionRuntime(
    HardwareRuntimeConfig hardware,
    bool enabled,
    std::shared_ptr<SetForkHeightOwnerBackend> backend = nullptr);

  bool enabled_by_config() const noexcept;
  bool backend_available() const noexcept;
  bool set_lifecycle_active(bool active, TimePoint now) noexcept;
  bool can_accept_goal(const Action::Goal & goal) const noexcept;
  bool accept_goal(const Action::Goal & goal, TimePoint now) noexcept;
  bool bind_owner_authority(
    SetForkHeightOwnerAuthorityBinding binding, TimePoint now) noexcept;
  bool cancel_goal(OwnerDockingActionIdentity identity, TimePoint now) noexcept;
  bool release_goal(OwnerDockingActionIdentity identity, TimePoint now) noexcept;
  SetForkHeightServerSnapshot tick(TimePoint now) noexcept;
  SetForkHeightServerSnapshot snapshot() const;
  void request_hold(TimePoint now) noexcept;

private:
  TimePoint processing_time(TimePoint now) noexcept;
  void request_backend_hold() noexcept;
  void dispatch_one_heartbeat(TimePoint now) noexcept;

  const bool enabled_by_config_{false};
  const std::shared_ptr<SetForkHeightOwnerBackend> backend_;
  SetForkHeightActionServerCore core_;
  // Owner与任务执行器位于不同线程。目标绑定前生成的最后一帧即使在绑定后才被
  // 消费，也不能参与本动作，更不能被误判为steady clock倒退。
  std::optional<TimePoint> owner_observation_not_before_;
  // 跨线程快照的源时间与回调入口时间可能交错。只推进处理时刻，绝不刷新旧反馈时间。
  std::optional<TimePoint> last_processed_at_;
};

}  // namespace tjy_forklift_hardware

#endif  // TJY_FORKLIFT_HARDWARE__SET_FORK_HEIGHT_ACTION_RUNTIME_HPP_
