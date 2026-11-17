#include "tjy_forklift_navigation/twist_intent_adapter.hpp"

#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace tjy_forklift_navigation
{
namespace
{

bool finite_twist(const geometry_msgs::msg::Twist & twist) noexcept
{
  const std::array<double, 6> values = {
    twist.linear.x, twist.linear.y, twist.linear.z,
    twist.angular.x, twist.angular.y, twist.angular.z};
  for (const double value : values) {
    if (!std::isfinite(value)) {
      return false;
    }
  }
  return true;
}

}  // namespace

TwistIntentAdapter::TwistIntentAdapter(TwistIntentPolicy policy)
: policy_(std::move(policy))
{
  if (!std::isfinite(policy_.maximum_linear_speed_mps) ||
    !std::isfinite(policy_.effective_wheelbase_m) ||
    !std::isfinite(policy_.maximum_steering_angle_rad) ||
    !std::isfinite(policy_.minimum_nonzero_wheel_speed_mps) ||
    !std::isfinite(policy_.maximum_wheel_speed_mps) ||
    policy_.maximum_linear_speed_mps <= 0.0 ||
    policy_.effective_wheelbase_m <= 0.0 ||
    policy_.maximum_steering_angle_rad <= 0.0 ||
    policy_.maximum_steering_angle_rad >= std::acos(-1.0) / 2.0 ||
    policy_.minimum_nonzero_wheel_speed_mps <= 0.0 ||
    policy_.maximum_wheel_speed_mps < policy_.minimum_nonzero_wheel_speed_mps ||
    policy_.command_timeout <= std::chrono::steady_clock::duration::zero())
  {
    throw std::invalid_argument("invalid Twist-to-intent policy");
  }
}

bool TwistIntentAdapter::observe_authority_ack(
  IntentAuthority authority, std::uint64_t epoch, TimePoint received_at) noexcept
{
  if (!accept_time(received_at)) {
    return false;
  }
  if (epoch == 0U) {
    fault_latched_ = true;
    fault_mask_ |= twist_intent_issue_bit(TwistIntentIssue::kAuthorityConflict);
    last_twist_time_.reset();
    return false;
  }
  if (epoch < authority_epoch_ ||
    (epoch == authority_epoch_ && authority != authority_))
  {
    fault_latched_ = true;
    fault_mask_ |= twist_intent_issue_bit(TwistIntentIssue::kAuthorityConflict);
    last_twist_time_.reset();
    return false;
  }
  if (epoch == authority_epoch_) {
    return true;
  }

  authority_ = authority;
  authority_epoch_ = epoch;
  sequence_ = 0U;
  last_twist_time_.reset();
  latest_twist_is_park_ = true;
  initial_epoch_park_pending_ = authority == IntentAuthority::kNavigation;
  fault_latched_ = false;
  fault_mask_ = 0U;
  return true;
}

NavigationIntent TwistIntentAdapter::observe_twist(
  const geometry_msgs::msg::Twist & twist, TimePoint received_at,
  bool lifecycle_active) noexcept
{
  if (!accept_time(received_at)) {
    return force_park(received_at, TwistIntentIssue::kClockRegressed);
  }
  if (authority_ != IntentAuthority::kNavigation || authority_epoch_ == 0U) {
    return no_output(twist_intent_issue_bit(TwistIntentIssue::kNoNavigationAuthority));
  }
  if (!lifecycle_active) {
    last_twist_time_.reset();
    latest_twist_is_park_ = true;
    return emit(
      true, 0.0, 0.0,
      twist_intent_issue_bit(TwistIntentIssue::kLifecycleInactive) | fault_mask_);
  }
  if (fault_latched_) {
    return emit(true, 0.0, 0.0, fault_mask_);
  }
  if (initial_epoch_park_pending_) {
    // Drop even a valid Twist until one revisioned park has crossed the same
    // owner-confirmed epoch. This prevents a pre-handoff command from becoming
    // the first accepted intent after authority transfer.
    initial_epoch_park_pending_ = false;
    last_twist_time_.reset();
    latest_twist_is_park_ = true;
    return emit(true, 0.0, 0.0, 0U);
  }

  const std::uint32_t issues = validate_twist(twist);
  last_twist_time_ = received_at;
  const auto below_minimum =
    twist_intent_issue_bit(TwistIntentIssue::kBelowMinimumWheelSpeed);
  const auto above_maximum =
    twist_intent_issue_bit(TwistIntentIssue::kWheelSpeedLimitExceeded);
  const auto steering_limited =
    twist_intent_issue_bit(TwistIntentIssue::kSteeringLimitExceeded);
  if (issues != 0U && issues != below_minimum && issues != above_maximum &&
    issues != steering_limited)
  {
    fault_latched_ = true;
    fault_mask_ |= issues;
    latest_twist_is_park_ = true;
    return emit(true, 0.0, 0.0, fault_mask_);
  }

  latest_twist_is_park_ = twist.linear.x == 0.0 && twist.angular.z == 0.0;
  if (issues == below_minimum) {
    // Nav2平滑器从静止起步时会先给出小于牵引器最小有效转速的速度。
    // 若把这一正常斜坡样本锁存成故障，车辆反馈会一直为零，平滑器也就
    // 永远停在第一档速度。这里仅把非零轮速抬到vehicle.yaml声明的最小
    // 可执行值，并同比缩放角速度以保持曲率；零速仍然是PARK，CAN编码和
    // 最终限幅仍由唯一owner完成。
    const double steering_angle = std::atan(
      policy_.effective_wheelbase_m * twist.angular.z / twist.linear.x);
    const double wheel_speed = std::abs(twist.linear.x) / std::cos(steering_angle);
    const double scale = policy_.minimum_nonzero_wheel_speed_mps / wheel_speed;
    return emit(
      false, twist.linear.x * scale, twist.angular.z * scale,
      below_minimum);
  }
  if (issues == above_maximum) {
    // Nav2给出的车体速度和曲率都可能合法，但转弯时驱动轮沿圆弧行驶，
    // 其轮速会高于base_link线速度。这里同比缩放线速度和角速度，把驱动
    // 轮速限制到vehicle.yaml声明的上限，同时保持曲率、舵角和行驶方向；
    // 这是正常限幅，不锁死当前authority epoch。
    const double steering_angle = std::atan(
      policy_.effective_wheelbase_m * twist.angular.z / twist.linear.x);
    const double wheel_speed = std::abs(twist.linear.x) / std::cos(steering_angle);
    const double scale = policy_.maximum_wheel_speed_mps / wheel_speed;
    return emit(
      false, twist.linear.x * scale, twist.angular.z * scale,
      above_maximum);
  }
  if (issues == steering_limited) {
    // Nav2按车体Twist计算局部转弯，接近路径拐点时可能短暂要求小于叉车
    // 最小转弯半径的曲率。该指令仍是有限、前进且方向明确的，适配层将
    // 曲率裁到vehicle.yaml的±45°物理舵角，并在需要时同比降低线速度和
    // 角速度以满足驱动轮速上限；不能因正常曲率饱和锁死整个权限代。
    const double limited_yaw_rate = std::copysign(
      std::abs(twist.linear.x) * std::tan(policy_.maximum_steering_angle_rad) /
      policy_.effective_wheelbase_m,
      twist.angular.z);
    const double wheel_speed = std::abs(twist.linear.x) /
      std::cos(policy_.maximum_steering_angle_rad);
    double scale = 1.0;
    std::uint32_t issue_mask = steering_limited;
    if (wheel_speed > policy_.maximum_wheel_speed_mps) {
      scale = policy_.maximum_wheel_speed_mps / wheel_speed;
      issue_mask |= above_maximum;
    } else if (wheel_speed < policy_.minimum_nonzero_wheel_speed_mps) {
      scale = policy_.minimum_nonzero_wheel_speed_mps / wheel_speed;
      issue_mask |= below_minimum;
    }
    return emit(
      false, twist.linear.x * scale, limited_yaw_rate * scale,
      issue_mask);
  }
  return emit(
    latest_twist_is_park_, twist.linear.x, twist.angular.z,
    twist_intent_issue_bit(TwistIntentIssue::kNone));
}

NavigationIntent TwistIntentAdapter::heartbeat(
  TimePoint now, bool lifecycle_active) noexcept
{
  if (!accept_time(now)) {
    return force_park(now, TwistIntentIssue::kClockRegressed);
  }
  if (authority_ != IntentAuthority::kNavigation || authority_epoch_ == 0U) {
    return no_output(twist_intent_issue_bit(TwistIntentIssue::kNoNavigationAuthority));
  }
  if (!lifecycle_active) {
    last_twist_time_.reset();
    latest_twist_is_park_ = true;
    return emit(
      true, 0.0, 0.0,
      twist_intent_issue_bit(TwistIntentIssue::kLifecycleInactive) | fault_mask_);
  }
  if (fault_latched_) {
    return emit(true, 0.0, 0.0, fault_mask_);
  }
  if (initial_epoch_park_pending_) {
    initial_epoch_park_pending_ = false;
    return emit(true, 0.0, 0.0, 0U);
  }
  if (!last_twist_time_.has_value()) {
    return emit(
      true, 0.0, 0.0,
      twist_intent_issue_bit(TwistIntentIssue::kMissingCommand));
  }
  if (now - *last_twist_time_ >= policy_.command_timeout) {
    last_twist_time_.reset();
    latest_twist_is_park_ = true;
    return emit(
      true, 0.0, 0.0,
      twist_intent_issue_bit(TwistIntentIssue::kStaleCommand));
  }
  if (latest_twist_is_park_) {
    return emit(true, 0.0, 0.0, 0U);
  }
  return no_output(0U);
}

NavigationIntent TwistIntentAdapter::force_park(
  TimePoint now, TwistIntentIssue reason, bool clear_motion) noexcept
{
  if (last_time_.has_value() && now < *last_time_) {
    fault_latched_ = true;
    fault_mask_ |= twist_intent_issue_bit(TwistIntentIssue::kClockRegressed);
  } else {
    last_time_ = now;
  }
  if (clear_motion) {
    last_twist_time_.reset();
    latest_twist_is_park_ = true;
  }
  const auto reason_mask = twist_intent_issue_bit(reason);
  if (reason == TwistIntentIssue::kRuntimeFault ||
    reason == TwistIntentIssue::kClockRegressed)
  {
    fault_latched_ = true;
    fault_mask_ |= reason_mask;
  }
  if (authority_ != IntentAuthority::kNavigation || authority_epoch_ == 0U) {
    return no_output(reason_mask | fault_mask_ |
           twist_intent_issue_bit(TwistIntentIssue::kNoNavigationAuthority));
  }
  return emit(true, 0.0, 0.0, reason_mask | fault_mask_);
}

bool TwistIntentAdapter::fault_latched() const noexcept
{
  return fault_latched_;
}

IntentAuthority TwistIntentAdapter::authority() const noexcept
{
  return authority_;
}

std::uint64_t TwistIntentAdapter::authority_epoch() const noexcept
{
  return authority_epoch_;
}

bool TwistIntentAdapter::accept_time(TimePoint time) noexcept
{
  if (last_time_.has_value() && time < *last_time_) {
    fault_latched_ = true;
    fault_mask_ |= twist_intent_issue_bit(TwistIntentIssue::kClockRegressed);
    last_twist_time_.reset();
    return false;
  }
  last_time_ = time;
  return true;
}

std::uint32_t TwistIntentAdapter::validate_twist(
  const geometry_msgs::msg::Twist & twist) const noexcept
{
  if (!finite_twist(twist) || twist.linear.y != 0.0 || twist.linear.z != 0.0 ||
    twist.angular.x != 0.0 || twist.angular.y != 0.0)
  {
    return twist_intent_issue_bit(TwistIntentIssue::kInvalidTwist);
  }
  if (std::abs(twist.linear.x) > policy_.maximum_linear_speed_mps) {
    return twist_intent_issue_bit(TwistIntentIssue::kSpeedLimitExceeded);
  }
  if (twist.linear.x == 0.0) {
    return twist.angular.z == 0.0 ? 0U :
           twist_intent_issue_bit(TwistIntentIssue::kUnsupportedInPlaceRotation);
  }
  const double steering_angle = std::atan(
    policy_.effective_wheelbase_m * twist.angular.z / twist.linear.x);
  if (!std::isfinite(steering_angle) ||
    std::abs(steering_angle) > policy_.maximum_steering_angle_rad)
  {
    return twist_intent_issue_bit(TwistIntentIssue::kSteeringLimitExceeded);
  }
  const double wheel_speed = std::abs(twist.linear.x) / std::cos(steering_angle);
  if (!std::isfinite(wheel_speed) || wheel_speed > policy_.maximum_wheel_speed_mps) {
    return twist_intent_issue_bit(TwistIntentIssue::kWheelSpeedLimitExceeded);
  }
  if (wheel_speed < policy_.minimum_nonzero_wheel_speed_mps) {
    return twist_intent_issue_bit(TwistIntentIssue::kBelowMinimumWheelSpeed);
  }
  return 0U;
}

NavigationIntent TwistIntentAdapter::emit(
  bool park, double linear_x_mps, double angular_z_rad_s,
  std::uint32_t issue_mask) noexcept
{
  if (authority_ != IntentAuthority::kNavigation || authority_epoch_ == 0U) {
    return no_output(issue_mask |
           twist_intent_issue_bit(TwistIntentIssue::kNoNavigationAuthority));
  }
  if (sequence_ == std::numeric_limits<std::uint64_t>::max()) {
    fault_latched_ = true;
    fault_mask_ |= twist_intent_issue_bit(TwistIntentIssue::kSequenceExhausted);
    return no_output(issue_mask | fault_mask_);
  }
  ++sequence_;
  return {
    true, park, authority_epoch_, sequence_,
    park ? 0.0 : linear_x_mps,
    park ? 0.0 : angular_z_rad_s,
    issue_mask};
}

NavigationIntent TwistIntentAdapter::no_output(std::uint32_t issue_mask) const noexcept
{
  return {false, true, authority_epoch_, sequence_, 0.0, 0.0, issue_mask};
}

}  // namespace tjy_forklift_navigation
