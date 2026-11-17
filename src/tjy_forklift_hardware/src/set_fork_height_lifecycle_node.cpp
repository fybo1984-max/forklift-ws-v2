#include "tjy_forklift_hardware/set_fork_height_lifecycle_node.hpp"

#include <algorithm>
#include <chrono>
#include <exception>
#include <stdexcept>
#include <utility>

namespace tjy_forklift_hardware
{
namespace
{

std::chrono::nanoseconds runtime_period(const HardwareRuntimeConfig & hardware)
{
  const auto intent_period = hardware.owner_core.arbiter.intent_timeout / 2;
  const auto feedback_period = std::min(
    hardware.owner_core.health.feedback_timeouts[
      static_cast<std::size_t>(FeedbackChannel::kForkHeight)],
    hardware.owner_core.health.feedback_timeouts[
      static_cast<std::size_t>(FeedbackChannel::kControllerFault)]) / 2;
  const auto output = std::min(intent_period, feedback_period);
  if (output <= std::chrono::nanoseconds::zero()) {
    throw std::invalid_argument(
            "SetForkHeight lifecycle requires positive YAML-owned leases");
  }
  return output;
}

OwnerDockingActionIdentity identity(
  const tjy_forklift_interfaces::action::SetForkHeight::Goal & goal)
{
  return {goal.mission_epoch, goal.action_token};
}

}  // namespace

SetForkHeightLifecycleNode::SetForkHeightLifecycleNode(
  HardwareRuntimeConfig hardware,
  tjy_forklift_config::MissionConfiguration mission,
  std::shared_ptr<SetForkHeightOwnerBackend> backend,
  const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("forklift_set_fork_height_runtime", options),
  mission_(mission),
  timer_period_(runtime_period(hardware)),
  runtime_(std::move(hardware), mission.docking_runtime.enabled, std::move(backend))
{
}

bool SetForkHeightLifecycleNode::bind_owner_authority(
  SetForkHeightOwnerAuthorityBinding binding, TimePoint now) noexcept
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (!configured_ || !lifecycle_active_ || binding.parent.mission_epoch == 0U ||
    binding.parent.action_token == 0U || binding.owner_authority_epoch == 0U ||
    binding.authority_token == 0U)
  {
    return false;
  }
  if (active_goal_) {
    return runtime_.bind_owner_authority(binding, now);
  }
  if (staged_authority_binding_.has_value()) {
    const auto & current = *staged_authority_binding_;
    return current.parent.mission_epoch == binding.parent.mission_epoch &&
           current.parent.action_token == binding.parent.action_token &&
           current.owner_authority_epoch == binding.owner_authority_epoch &&
           current.authority_token == binding.authority_token;
  }
  staged_authority_binding_ = binding;
  return true;
}

SetForkHeightLifecycleNode::CallbackReturn SetForkHeightLifecycleNode::on_configure(
  const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (configured_) {
    return CallbackReturn::FAILURE;
  }
  if (!runtime_.enabled_by_config()) {
    // Installed mission.yaml is the production lock. No action endpoint or
    // timer is created while disabled.
    configured_ = true;
    lifecycle_active_ = false;
    return CallbackReturn::SUCCESS;
  }
  if (!runtime_.backend_available()) {
    RCLCPP_ERROR(
      get_logger(),
      "SetForkHeight configure rejected: sole-owner backend was not injected");
    return CallbackReturn::FAILURE;
  }

  try {
    action_server_ = rclcpp_action::create_server<Action>(
      this, mission_.docking_runtime.set_fork_height_action,
      [this](const auto & uuid, const auto goal) {return goal_callback(uuid, goal);},
      [this](const auto goal_handle) {return cancel_callback(goal_handle);},
      [this](const auto goal_handle) {accepted_callback(goal_handle);});
    runtime_timer_ = create_wall_timer(timer_period_, [this]() {runtime_tick();});
    configured_ = true;
    lifecycle_active_ = false;
    return CallbackReturn::SUCCESS;
  } catch (const std::exception & error) {
    RCLCPP_ERROR(
      get_logger(), "SetForkHeight configure failed closed: %s", error.what());
    reset_ros_resources_locked();
    return CallbackReturn::ERROR;
  } catch (...) {
    RCLCPP_ERROR(get_logger(), "SetForkHeight configure failed closed: unknown error");
    reset_ros_resources_locked();
    return CallbackReturn::ERROR;
  }
}

SetForkHeightLifecycleNode::CallbackReturn SetForkHeightLifecycleNode::on_activate(
  const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (!configured_ || lifecycle_active_ || !action_server_ || !runtime_timer_ ||
    !runtime_.set_lifecycle_active(true, SetForkHeightActionRuntime::Clock::now()))
  {
    return CallbackReturn::FAILURE;
  }
  lifecycle_active_ = true;
  return CallbackReturn::SUCCESS;
}

SetForkHeightLifecycleNode::CallbackReturn SetForkHeightLifecycleNode::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  request_hold_locked("SetForkHeight lifecycle deactivated; physical task preserved");
  lifecycle_active_ = false;
  return CallbackReturn::SUCCESS;
}

SetForkHeightLifecycleNode::CallbackReturn SetForkHeightLifecycleNode::on_cleanup(
  const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (runtime_.snapshot().active_goal.has_value()) {
    // Keep the timer alive so the core can continue renewing PARK heartbeats.
    // A held physical task must be reviewed before cleanup is allowed.
    request_hold_locked("SetForkHeight cleanup refused while task is preserved");
    return CallbackReturn::FAILURE;
  }
  reset_ros_resources_locked();
  return CallbackReturn::SUCCESS;
}

SetForkHeightLifecycleNode::CallbackReturn SetForkHeightLifecycleNode::on_shutdown(
  const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  request_hold_locked("SetForkHeight maintenance shutdown requested");
  lifecycle_active_ = false;
  return CallbackReturn::SUCCESS;
}

SetForkHeightLifecycleNode::CallbackReturn SetForkHeightLifecycleNode::on_error(
  const rclcpp_lifecycle::State &)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  request_hold_locked("SetForkHeight lifecycle error; physical task preserved");
  lifecycle_active_ = false;
  return CallbackReturn::SUCCESS;
}

rclcpp_action::GoalResponse SetForkHeightLifecycleNode::goal_callback(
  const rclcpp_action::GoalUUID &,
  std::shared_ptr<const Action::Goal> goal) noexcept
{
  try {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (!goal || !configured_ || !lifecycle_active_ || active_goal_ ||
      !runtime_.can_accept_goal(*goal))
    {
      return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  } catch (...) {
    return rclcpp_action::GoalResponse::REJECT;
  }
}

rclcpp_action::CancelResponse SetForkHeightLifecycleNode::cancel_callback(
  const std::shared_ptr<GoalHandle> goal_handle) noexcept
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (!goal_handle || goal_handle != active_goal_ ||
    !runtime_.cancel_goal(
      identity(*goal_handle->get_goal()), SetForkHeightActionRuntime::Clock::now()))
  {
    return rclcpp_action::CancelResponse::REJECT;
  }
  cancel_requested_ = true;
  return rclcpp_action::CancelResponse::ACCEPT;
}

void SetForkHeightLifecycleNode::accepted_callback(
  const std::shared_ptr<GoalHandle> goal_handle) noexcept
{
  try {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (!goal_handle || active_goal_) {
      return;
    }
    if (!runtime_.accept_goal(
        *goal_handle->get_goal(), SetForkHeightActionRuntime::Clock::now()))
    {
      auto result = std::make_shared<Action::Result>();
      result->mission_epoch = goal_handle->get_goal()->mission_epoch;
      result->action_token = goal_handle->get_goal()->action_token;
      result->success = false;
      result->message = "SetForkHeight admission changed before acceptance";
      goal_handle->abort(result);
      return;
    }
    if (!staged_authority_binding_.has_value() ||
      staged_authority_binding_->parent.mission_epoch !=
      goal_handle->get_goal()->mission_epoch ||
      staged_authority_binding_->parent.action_token !=
      goal_handle->get_goal()->action_token ||
      !runtime_.bind_owner_authority(
        *staged_authority_binding_, SetForkHeightActionRuntime::Clock::now()))
    {
      auto result = std::make_shared<Action::Result>();
      result->mission_epoch = goal_handle->get_goal()->mission_epoch;
      result->action_token = goal_handle->get_goal()->action_token;
      result->success = false;
      result->message = "SetForkHeight missing exact staged owner capability";
      goal_handle->abort(result);
      return;
    }
    staged_authority_binding_.reset();
    active_goal_ = goal_handle;
    cancel_requested_ = false;
  } catch (...) {
    if (goal_handle) {
      auto result = std::make_shared<Action::Result>();
      result->mission_epoch = goal_handle->get_goal()->mission_epoch;
      result->action_token = goal_handle->get_goal()->action_token;
      result->success = false;
      result->message = "SetForkHeight start failed closed";
      goal_handle->abort(result);
    }
  }
}

void SetForkHeightLifecycleNode::runtime_tick() noexcept
{
  try {
    const std::lock_guard<std::mutex> lock(mutex_);
    const auto current = runtime_.tick(SetForkHeightActionRuntime::Clock::now());
    publish_feedback_locked(current);
    if (!active_goal_) {
      return;
    }
    if (cancel_requested_) {
      finish_goal_locked(current, true);
    } else if (current.state == SetForkHeightServerState::kSucceeded) {
      finish_goal_locked(current);
    } else if (current.state == SetForkHeightServerState::kCancelledHold) {
      finish_goal_locked(current);
    }
  } catch (...) {
    const std::lock_guard<std::mutex> lock(mutex_);
    request_hold_locked("SetForkHeight callback exception; physical task preserved");
    lifecycle_active_ = false;
    RCLCPP_ERROR(get_logger(), "SetForkHeight runtime callback failed closed");
  }
}

void SetForkHeightLifecycleNode::request_hold_locked(const char * reason) noexcept
{
  runtime_.request_hold(SetForkHeightActionRuntime::Clock::now());
  if (!active_goal_) {
    return;
  }
  auto result = std::make_shared<Action::Result>();
  result->mission_epoch = active_goal_->get_goal()->mission_epoch;
  result->action_token = active_goal_->get_goal()->action_token;
  result->success = false;
  result->message = reason;
  active_goal_->abort(result);
  active_goal_.reset();
  staged_authority_binding_.reset();
  cancel_requested_ = false;
}

void SetForkHeightLifecycleNode::publish_feedback_locked(
  const SetForkHeightServerSnapshot & snapshot)
{
  if (active_goal_ && snapshot.feedback.has_value()) {
    active_goal_->publish_feedback(
      std::make_shared<Action::Feedback>(*snapshot.feedback));
  }
}

void SetForkHeightLifecycleNode::finish_goal_locked(
  const SetForkHeightServerSnapshot & snapshot,
  bool canceled)
{
  if (!active_goal_) {
    return;
  }
  const auto action_identity = identity(*active_goal_->get_goal());
  auto result = snapshot.result.has_value() ?
    std::make_shared<Action::Result>(*snapshot.result) :
    std::make_shared<Action::Result>();
  if (!snapshot.result.has_value()) {
    result->mission_epoch = action_identity.mission_epoch;
    result->action_token = action_identity.action_token;
    result->success = false;
    result->message = canceled ?
      "SetForkHeight canceled into continuous PARK/manual review" :
      snapshot.detail;
  }
  if (canceled) {
    active_goal_->canceled(result);
  } else if (result->success) {
    active_goal_->succeed(result);
    static_cast<void>(runtime_.release_goal(
        action_identity, SetForkHeightActionRuntime::Clock::now()));
  } else {
    active_goal_->abort(result);
  }
  active_goal_.reset();
  staged_authority_binding_.reset();
  cancel_requested_ = false;
}

void SetForkHeightLifecycleNode::reset_ros_resources_locked() noexcept
{
  if (runtime_timer_) {
    runtime_timer_->cancel();
  }
  runtime_timer_.reset();
  action_server_.reset();
  active_goal_.reset();
  staged_authority_binding_.reset();
  configured_ = false;
  lifecycle_active_ = false;
  cancel_requested_ = false;
}

}  // namespace tjy_forklift_hardware
