#include "tjy_forklift_navigation/hold_aware_progress_checker.hpp"

#include <cmath>
#include <stdexcept>
#include <utility>

#include "pluginlib/class_list_macros.hpp"

namespace tjy_forklift_navigation
{
namespace
{

bool same_gate(
  const tjy_forklift_interfaces::msg::SafetyGate & left,
  const tjy_forklift_interfaces::msg::SafetyGate & right) noexcept
{
  // gate_revision只标识“是否允许运动/停车原因”的变化。stationary及其
  // 新鲜度是实时反馈，车辆正常起步时允许在同一gate_revision内变化。
  return left.header.frame_id == right.header.frame_id &&
         left.motion_permitted == right.motion_permitted &&
         left.hard_hold_mask == right.hard_hold_mask &&
         left.gate_revision == right.gate_revision;
}

std::chrono::nanoseconds seconds_to_duration(double seconds, const char * label)
{
  if (!std::isfinite(seconds) || seconds <= 0.0) {
    throw std::invalid_argument(std::string(label) + " must be positive finite seconds");
  }
  const auto duration = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(seconds));
  if (duration <= std::chrono::nanoseconds::zero()) {
    throw std::invalid_argument(std::string(label) + " is below clock resolution");
  }
  return duration;
}

template<typename T>
T required_parameter(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
  const std::string & name)
{
  if (!node->has_parameter(name)) {
    node->declare_parameter<T>(name);
  }
  T output;
  if (!node->get_parameter(name, output)) {
    throw std::invalid_argument("required Nav2 parameter is unset: " + name);
  }
  return output;
}

}  // namespace

HoldAwareProgressCore::HoldAwareProgressCore(HoldAwareProgressConfig config)
: config_(std::move(config))
{
  if (config_.expected_pose_frame.empty() || config_.expected_safety_frame.empty() ||
    !std::isfinite(config_.required_movement_radius_m) ||
    config_.required_movement_radius_m <= 0.0 ||
    config_.movement_time_allowance <= std::chrono::nanoseconds::zero() ||
    config_.safety_gate_timeout <= std::chrono::nanoseconds::zero())
  {
    throw std::invalid_argument("invalid hold-aware progress configuration");
  }
}

bool HoldAwareProgressCore::observe_gate(
  const tjy_forklift_interfaces::msg::SafetyGate & gate,
  TimePoint received_at) noexcept
{
  const bool time_regressed = last_time_.has_value() && received_at < *last_time_;
  const bool revision_regressed = gate_.has_value() &&
    gate.gate_revision < gate_->gate_revision;
  const bool conflicting_duplicate = gate_.has_value() &&
    gate.gate_revision == gate_->gate_revision && !same_gate(gate, *gate_);
  const bool contradictory_permission =
    gate.motion_permitted != (gate.hard_hold_mask == 0U);
  if (gate.header.frame_id != config_.expected_safety_frame ||
    gate.gate_revision == 0U || time_regressed || revision_regressed ||
    conflicting_duplicate || contradictory_permission)
  {
    latch_fault();
    return false;
  }
  // A later fresh heartbeat cannot make the gap since the previous heartbeat
  // count as motion-permitted time. The sole owner was already parked at the
  // lease boundary, so the progress timer must freeze there as well.
  const bool previous_gate_continuously_permitted =
    previous_interval_active_ && gate_.has_value() && gate_->motion_permitted &&
    gate_received_at_.has_value() && received_at >= *gate_received_at_ &&
    received_at - *gate_received_at_ < config_.safety_gate_timeout;
  previous_interval_active_ = previous_gate_continuously_permitted;
  last_time_ = received_at;
  gate_ = gate;
  gate_received_at_ = received_at;
  return !fault_latched_;
}

ProgressDecision HoldAwareProgressCore::check(
  const geometry_msgs::msg::PoseStamped & pose, TimePoint now) noexcept
{
  if ((last_time_.has_value() && now < *last_time_) ||
    (last_check_time_.has_value() && now < *last_check_time_) ||
    !valid_pose(pose))
  {
    latch_fault();
  }
  const auto elapsed_since_check = last_check_time_.has_value() && now >= *last_check_time_ ?
    std::chrono::duration_cast<std::chrono::nanoseconds>(now - *last_check_time_) :
    std::chrono::nanoseconds::zero();
  last_time_ = now;
  last_check_time_ = now;

  if (fault_latched_) {
    previous_interval_active_ = false;
    return {false, true, false, true, active_elapsed_};
  }
  const bool fresh = gate_fresh(now);
  if (!fresh || !gate_->motion_permitted) {
    previous_interval_active_ = false;
    return {true, true, fresh, false, active_elapsed_};
  }

  if (baseline_x_m_.has_value()) {
    const double dx = pose.pose.position.x - *baseline_x_m_;
    const double dy = pose.pose.position.y - *baseline_y_m_;
    if (std::hypot(dx, dy) >= config_.required_movement_radius_m) {
      baseline_x_m_ = pose.pose.position.x;
      baseline_y_m_ = pose.pose.position.y;
      active_elapsed_ = std::chrono::nanoseconds::zero();
    } else if (previous_interval_active_) {
      if (elapsed_since_check > std::chrono::nanoseconds::max() - active_elapsed_) {
        latch_fault();
      } else {
        active_elapsed_ += elapsed_since_check;
      }
    }
  } else {
    baseline_x_m_ = pose.pose.position.x;
    baseline_y_m_ = pose.pose.position.y;
    active_elapsed_ = std::chrono::nanoseconds::zero();
  }
  if (fault_latched_) {
    return {false, true, true, true, active_elapsed_};
  }
  previous_interval_active_ = true;
  return {
    active_elapsed_ <= config_.movement_time_allowance,
    false, true, false, active_elapsed_};
}

void HoldAwareProgressCore::reset_progress() noexcept
{
  last_check_time_.reset();
  baseline_x_m_.reset();
  baseline_y_m_.reset();
  active_elapsed_ = std::chrono::nanoseconds::zero();
  previous_interval_active_ = false;
}

bool HoldAwareProgressCore::valid_pose(
  const geometry_msgs::msg::PoseStamped & pose) const noexcept
{
  return pose.header.frame_id == config_.expected_pose_frame &&
         std::isfinite(pose.pose.position.x) &&
         std::isfinite(pose.pose.position.y);
}

bool HoldAwareProgressCore::gate_fresh(TimePoint now) const noexcept
{
  return gate_.has_value() && gate_received_at_.has_value() &&
         now >= *gate_received_at_ &&
         now - *gate_received_at_ < config_.safety_gate_timeout;
}

void HoldAwareProgressCore::latch_fault() noexcept
{
  fault_latched_ = true;
  previous_interval_active_ = false;
}

void HoldAwareProgressChecker::initialize(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  const std::string & plugin_name)
{
  const auto node = parent.lock();
  if (!node) {
    throw std::runtime_error("Nav2 parent expired while configuring progress checker");
  }
  logger_ = node->get_logger();
  const auto prefix = plugin_name + ".";
  const auto safety_topic = required_parameter<std::string>(
    node, prefix + "safety_gate_topic");
  HoldAwareProgressConfig config;
  config.expected_pose_frame = required_parameter<std::string>(
    node, prefix + "expected_pose_frame");
  config.expected_safety_frame = required_parameter<std::string>(
    node, prefix + "expected_safety_frame");
  config.required_movement_radius_m = required_parameter<double>(
    node, prefix + "required_movement_radius_m");
  config.movement_time_allowance = seconds_to_duration(
    required_parameter<double>(node, prefix + "movement_time_allowance_s"),
    "movement time allowance");
  config.safety_gate_timeout = seconds_to_duration(
    required_parameter<double>(node, prefix + "safety_gate_timeout_s"),
    "safety gate timeout");
  if (safety_topic.empty() || safety_topic.front() != '/') {
    throw std::invalid_argument("safety gate topic must be absolute");
  }
  core_ = std::make_unique<HoldAwareProgressCore>(std::move(config));
  gate_subscription_ = node->create_subscription<tjy_forklift_interfaces::msg::SafetyGate>(
    safety_topic, rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile(),
    [this](const tjy_forklift_interfaces::msg::SafetyGate::ConstSharedPtr message) {
      gate_callback(message);
    });
}

bool HoldAwareProgressChecker::check(geometry_msgs::msg::PoseStamped & current_pose)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (!core_) {
    throw std::runtime_error("progress checker used before initialization");
  }
  const auto decision = core_->check(current_pose, std::chrono::steady_clock::now());
  if (decision.fault_latched && !fault_logged_) {
    fault_logged_ = true;
    RCLCPP_ERROR(logger_, "progress checker rejected malformed or regressed input");
  }
  return decision.progress_ok;
}

void HoldAwareProgressChecker::reset()
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (core_) {
    core_->reset_progress();
  }
}

void HoldAwareProgressChecker::gate_callback(
  const tjy_forklift_interfaces::msg::SafetyGate::ConstSharedPtr message) noexcept
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (core_) {
    static_cast<void>(core_->observe_gate(*message, std::chrono::steady_clock::now()));
  }
}

}  // namespace tjy_forklift_navigation

PLUGINLIB_EXPORT_CLASS(
  tjy_forklift_navigation::HoldAwareProgressChecker,
  nav2_core::ProgressChecker)
