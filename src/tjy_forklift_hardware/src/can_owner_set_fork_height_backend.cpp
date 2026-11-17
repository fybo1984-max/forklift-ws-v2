#include "tjy_forklift_hardware/can_owner_set_fork_height_backend.hpp"

#include <stdexcept>
#include <utility>

namespace tjy_forklift_hardware
{

CanOwnerSetForkHeightBackend::CanOwnerSetForkHeightBackend(
  std::shared_ptr<CanOwnerLifecycleNode> owner)
: owner_(std::move(owner))
{
  if (!owner_) {
    throw std::invalid_argument("SetForkHeight backend requires the sole owner node");
  }
}

bool CanOwnerSetForkHeightBackend::submit_heartbeat(
  const SetForkHeightIntentHeartbeat & heartbeat)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  const OwnerDockingActionIdentity identity{
    heartbeat.binding.mission_epoch, heartbeat.binding.action_token};
  const bool held_same = held_identity_.has_value() &&
    held_identity_->mission_epoch == identity.mission_epoch &&
    held_identity_->action_token == identity.action_token;
  if (held_same && !heartbeat.park) {
    return false;
  }
  if (bound_identity_.has_value() &&
    (bound_identity_->mission_epoch != identity.mission_epoch ||
    bound_identity_->action_token != identity.action_token))
  {
    // The parent capability composition releases the completed phase before
    // staging the next grant. This backend never guesses that phase boundary.
    bound_identity_.reset();
  }
  const auto result = owner_->submit_same_process_intent(heartbeat.intent);
  if (result != SubmitResult::kAccepted && result != SubmitResult::kIdempotent) {
    return false;
  }
  if (!bound_identity_.has_value()) {
    pending_binding_ = heartbeat.binding;
  }
  if (held_identity_.has_value() && !held_same) {
    held_identity_.reset();
  }
  // PARK既可能是动作开始前的正常屏障，也可能是短时反馈等待；它不能把同一
  // 升降动作永久锁死。只有上层在取消或真实提交失败后显式request_hold()，
  // 才禁止该身份后续重放非PARK心跳。
  return true;
}

void CanOwnerSetForkHeightBackend::request_hold(
  OwnerDockingActionIdentity identity) noexcept
{
  const std::lock_guard<std::mutex> lock(mutex_);
  held_identity_ = identity;
}

bool CanOwnerSetForkHeightBackend::release_action(
  OwnerDockingActionIdentity identity) noexcept
{
  try {
    const std::lock_guard<std::mutex> lock(mutex_);
    const auto same = [identity](const auto & value) {
        return value.has_value() && value->mission_epoch == identity.mission_epoch &&
               value->action_token == identity.action_token;
      };
    if (pending_binding_.has_value() &&
      pending_binding_->mission_epoch == identity.mission_epoch &&
      pending_binding_->action_token == identity.action_token)
    {
      pending_binding_.reset();
    }
    if (!same(bound_identity_)) {
      // 尚未在Owner中完成绑定时，释放待提交身份是幂等成功；不同的活动
      // 身份不能由本动作释放。
      return !bound_identity_.has_value();
    }
    if (!owner_->release_docking_transfer_action(identity)) {
      return false;
    }
    bound_identity_.reset();
    if (same(held_identity_)) {
      held_identity_.reset();
    }
    return true;
  } catch (...) {
    return false;
  }
}

std::optional<SetForkHeightOwnerObservation>
CanOwnerSetForkHeightBackend::take_observation() noexcept
{
  try {
    const std::lock_guard<std::mutex> lock(mutex_);
    auto direct = owner_->latest_direct_observation();
    if (!direct.has_value() || !direct->cycle.owner.session.has_value()) {
      return std::nullopt;
    }
    const auto revision = direct->cycle.owner.session->feedback.revision;
    if (revision == 0U || revision <= last_cycle_feedback_revision_) {
      return std::nullopt;
    }
    if (pending_binding_.has_value() &&
      owner_->bind_docking_transfer_action(*pending_binding_))
    {
      bound_identity_ = OwnerDockingActionIdentity{
        pending_binding_->mission_epoch, pending_binding_->action_token};
      pending_binding_.reset();
      direct = owner_->latest_direct_observation();
      if (!direct.has_value() || !direct->cycle.owner.session.has_value()) {
        return std::nullopt;
      }
    }
    // 绑定期间Owner线程可能已经更新了帧，必须记录实际返回的版本。
    last_cycle_feedback_revision_ = direct->cycle.owner.session->feedback.revision;
    SetForkHeightOwnerObservation observation;
    observation.feedback = direct->feedback;
    observation.cycle = direct->cycle;
    return observation;
  } catch (...) {
    return std::nullopt;
  }
}

}  // namespace tjy_forklift_hardware
