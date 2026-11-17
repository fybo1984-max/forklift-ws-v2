#include "tjy_forklift_hardware/set_fork_height_action_runtime.hpp"

#include <algorithm>
#include <utility>

namespace tjy_forklift_hardware
{

SetForkHeightActionRuntime::SetForkHeightActionRuntime(
  HardwareRuntimeConfig hardware,
  bool enabled,
  std::shared_ptr<SetForkHeightOwnerBackend> backend)
: enabled_by_config_(enabled),
  backend_(std::move(backend)),
  core_(hardware)
{
}

bool SetForkHeightActionRuntime::enabled_by_config() const noexcept
{
  return enabled_by_config_;
}

bool SetForkHeightActionRuntime::backend_available() const noexcept
{
  return backend_ != nullptr;
}

bool SetForkHeightActionRuntime::set_lifecycle_active(
  bool active, TimePoint now) noexcept
{
  now = processing_time(now);
  if (active && (!enabled_by_config_ || !backend_)) {
    return false;
  }
  if (!active) {
    request_backend_hold();
    owner_observation_not_before_.reset();
  }
  return core_.set_lifecycle_active(active, now);
}

bool SetForkHeightActionRuntime::can_accept_goal(
  const Action::Goal & goal) const noexcept
{
  return enabled_by_config_ && backend_ && core_.can_accept_goal(goal);
}

bool SetForkHeightActionRuntime::accept_goal(
  const Action::Goal & goal, TimePoint now) noexcept
{
  now = processing_time(now);
  return enabled_by_config_ && backend_ && core_.accept_goal(goal, now);
}

bool SetForkHeightActionRuntime::bind_owner_authority(
  SetForkHeightOwnerAuthorityBinding binding, TimePoint now) noexcept
{
  now = processing_time(now);
  if (!enabled_by_config_ || !backend_ ||
    !core_.bind_owner_authority(binding, now))
  {
    return false;
  }
  owner_observation_not_before_ = now;
  return true;
}

bool SetForkHeightActionRuntime::cancel_goal(
  OwnerDockingActionIdentity identity, TimePoint now) noexcept
{
  now = processing_time(now);
  const auto current = core_.snapshot();
  if (!current.active_goal.has_value() ||
    current.active_goal->mission_epoch != identity.mission_epoch ||
    current.active_goal->action_token != identity.action_token)
  {
    return false;
  }
  request_backend_hold();
  return core_.cancel_goal(identity, now);
}

bool SetForkHeightActionRuntime::release_goal(
  OwnerDockingActionIdentity identity, TimePoint now) noexcept
{
  now = processing_time(now);
  const auto current = core_.snapshot();
  if (!backend_ || current.state != SetForkHeightServerState::kSucceeded ||
    !current.active_goal.has_value() ||
    current.active_goal->mission_epoch != identity.mission_epoch ||
    current.active_goal->action_token != identity.action_token)
  {
    return false;
  }
  // core释放的是本动作的纯逻辑状态；backend释放唯一Owner中由首个
  // 升降心跳建立的物理身份。先释放Owner；随后core若因时钟异常拒绝，
  // 调用者仍可用同一身份重试，不会遗留无法撤销的Owner绑定。
  if (!backend_->release_action(identity) || !core_.release_goal(identity, now)) {
    return false;
  }
  owner_observation_not_before_.reset();
  return true;
}

SetForkHeightServerSnapshot SetForkHeightActionRuntime::tick(TimePoint now) noexcept
{
  if (backend_ && enabled_by_config_) {
    // One owner observation per tick keeps work bounded. Feedback is applied
    // before its optional owner-cycle receipt so the core can prove that both
    // refer to the same fresh decoded revision.
    if (auto observation = backend_->take_observation()) {
      const auto observation_time = observation->cycle.has_value() ?
        observation->cycle->owner.observed_at : now;
      const bool belongs_to_active_binding =
        !owner_observation_not_before_.has_value() ||
        observation_time >= *owner_observation_not_before_;
      const bool not_behind_processed_time = !last_processed_at_.has_value() ||
        observation_time >= *last_processed_at_;
      if (belongs_to_active_binding && not_behind_processed_time) {
        // 同一Owner帧的反馈和回执必须使用同一个源时间。若先用当前回调时间
        // 记录反馈，再使用稍早的Owner帧时间记录回执，会制造不存在的时钟倒退。
        if (observation->feedback.has_value()) {
          static_cast<void>(core_.observe_hardware_feedback(
              *observation->feedback, observation_time));
        }
        if (observation->cycle.has_value()) {
          static_cast<void>(core_.observe_owner_cycle(*observation->cycle));
        }
        // Owner可在本回调取now后生成新帧，后续tick/release不能退回入口时间。
        now = std::max(now, observation_time);
      }
    }
  }
  now = processing_time(now);
  static_cast<void>(core_.tick(now));
  dispatch_one_heartbeat(now);
  return core_.snapshot();
}

SetForkHeightServerSnapshot SetForkHeightActionRuntime::snapshot() const
{
  return core_.snapshot();
}

void SetForkHeightActionRuntime::request_hold(TimePoint now) noexcept
{
  now = processing_time(now);
  request_backend_hold();
  static_cast<void>(core_.set_lifecycle_active(false, now));
}

SetForkHeightActionRuntime::TimePoint
SetForkHeightActionRuntime::processing_time(TimePoint now) noexcept
{
  if (last_processed_at_.has_value()) {
    now = std::max(now, *last_processed_at_);
  }
  last_processed_at_ = now;
  return now;
}

void SetForkHeightActionRuntime::request_backend_hold() noexcept
{
  if (!backend_) {
    return;
  }
  const auto current = core_.snapshot();
  if (!current.active_goal.has_value()) {
    return;
  }
  backend_->request_hold(
    {current.active_goal->mission_epoch, current.active_goal->action_token});
}

void SetForkHeightActionRuntime::dispatch_one_heartbeat(TimePoint now) noexcept
{
  if (!backend_ || !enabled_by_config_) {
    return;
  }
  const auto heartbeat = core_.take_intent_heartbeat();
  if (!heartbeat.has_value()) {
    return;
  }
  bool delivered = false;
  try {
    delivered = backend_->submit_heartbeat(*heartbeat);
  } catch (...) {
    delivered = false;
  }
  if (delivered) {
    return;
  }

  const OwnerDockingActionIdentity identity{
    heartbeat->binding.mission_epoch, heartbeat->binding.action_token};
  backend_->request_hold(identity);
  // Delivery failure is ambiguous once an owner heartbeat has been consumed.
  // The existing core's cancelled hold continues PARK heartbeats but will not
  // replay motion for this action identity.
  static_cast<void>(core_.cancel_goal(identity, now));
}

}  // namespace tjy_forklift_hardware
