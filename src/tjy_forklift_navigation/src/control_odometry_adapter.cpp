#include "tjy_forklift_navigation/control_odometry_adapter.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace tjy_forklift_navigation
{
namespace
{

constexpr std::int64_t kNanosecondsPerSecond = 1000000000LL;

std::optional<std::int64_t> ros_stamp_ns(const builtin_interfaces::msg::Time & stamp) noexcept
{
  if (stamp.sec < 0 || stamp.nanosec >= static_cast<std::uint32_t>(kNanosecondsPerSecond) ||
    (stamp.sec == 0 && stamp.nanosec == 0U))
  {
    return std::nullopt;
  }
  return static_cast<std::int64_t>(stamp.sec) * kNanosecondsPerSecond +
         static_cast<std::int64_t>(stamp.nanosec);
}

}  // namespace

ControlOdometryAdapter::ControlOdometryAdapter(ControlOdometryConfig config)
: config_(std::move(config))
{
  constexpr double kHalfPi = 1.57079632679489661923;
  if (config_.base_frame.empty() ||
    !std::isfinite(config_.effective_wheelbase_m) ||
    config_.effective_wheelbase_m <= 0.0 ||
    !std::isfinite(config_.maximum_steering_angle_rad) ||
    config_.maximum_steering_angle_rad <= 0.0 ||
    config_.maximum_steering_angle_rad >= kHalfPi ||
    !std::isfinite(config_.maximum_wheel_speed_mps) ||
    config_.maximum_wheel_speed_mps <= 0.0 ||
    config_.feedback_timeout <= std::chrono::nanoseconds::zero())
  {
    throw std::invalid_argument("invalid Nav2 control-odometry configuration");
  }
}

ControlOdometryDecision ControlOdometryAdapter::observe(
  const tjy_forklift_interfaces::msg::HardwareFeedback & feedback,
  TimePoint received_at) noexcept
{
  const auto stamp = ros_stamp_ns(feedback.header.stamp);
  const bool time_regressed = last_time_.has_value() && received_at < *last_time_;
  const bool stamp_regressed = stamp.has_value() && last_ros_stamp_ns_.has_value() &&
    *stamp < *last_ros_stamp_ns_;
  const bool revision_regressed = latest_.has_value() &&
    (feedback.feedback_revision < latest_->feedback_revision ||
    feedback.health_revision < latest_->health_revision);
  const bool feedback_conflict = latest_.has_value() &&
    feedback.feedback_revision == latest_->feedback_revision &&
    !feedback_payload_equal(feedback, *latest_);
  const bool health_conflict = latest_.has_value() &&
    feedback.health_revision == latest_->health_revision &&
    (!health_payload_equal(feedback, *latest_) ||
    (feedback.feedback_revision == latest_->feedback_revision &&
    (feedback.traction_valid != latest_->traction_valid ||
    feedback.steering_valid != latest_->steering_valid ||
    feedback.fork_height_valid != latest_->fork_height_valid ||
    feedback.controller_fault_valid != latest_->controller_fault_valid)));
  const bool invalid_link_state = !valid_link_state(feedback.drive_lift_link_state) ||
    !valid_link_state(feedback.steering_link_state);
  const bool regressed_counters = latest_.has_value() &&
    counters_regressed(feedback, *latest_);
  // Owner启动时可先发布“尚无任何CAN样本”的空反馈。它不是里程计零速
  // 证据，也不是协议损坏；保持无输出直到第一张真实样本。已有样本之后
  // 再出现revision=0仍按倒序处理，不能借此清除已有故障。
  if (!latest_.has_value() && feedback.feedback_revision == 0U &&
    !feedback.traction_valid && !feedback.steering_valid &&
    !feedback.fork_height_valid && !feedback.controller_fault_valid &&
    stamp.has_value() && feedback.header.frame_id == config_.base_frame &&
    std::isfinite(feedback.traction_speed_mps) &&
    std::isfinite(feedback.steering_angle_rad) &&
    !time_regressed && !stamp_regressed && !invalid_link_state)
  {
    last_time_ = received_at;
    last_ros_stamp_ns_ = *stamp;
    return decide(received_at);
  }
  if (!stamp.has_value() || feedback.header.frame_id != config_.base_frame ||
    feedback.feedback_revision == 0U || feedback.health_revision == 0U ||
    !std::isfinite(feedback.traction_speed_mps) ||
    !std::isfinite(feedback.steering_angle_rad) || time_regressed ||
    stamp_regressed || revision_regressed || feedback_conflict || health_conflict ||
    invalid_link_state || regressed_counters)
  {
    latch_fault();
    last_time_ = received_at;
    return decide(received_at);
  }

  const bool new_feedback_sample = !latest_.has_value() ||
    feedback.feedback_revision > latest_->feedback_revision;
  latest_ = feedback;
  last_time_ = received_at;
  last_ros_stamp_ns_ = *stamp;
  // Health-only or duplicate publications cannot renew wheel/steering data.
  // HardwareFeedback currently exposes one aggregate feedback revision; a
  // future pose integrator would require per-channel source stamps.
  if (new_feedback_sample) {
    received_at_ = received_at;
  }
  return decide(received_at);
}

ControlOdometryDecision ControlOdometryAdapter::evaluate(TimePoint now) noexcept
{
  if (last_time_.has_value() && now < *last_time_) {
    latch_fault();
  }
  last_time_ = now;
  return decide(now);
}

bool ControlOdometryAdapter::feedback_payload_equal(
  const tjy_forklift_interfaces::msg::HardwareFeedback & left,
  const tjy_forklift_interfaces::msg::HardwareFeedback & right) noexcept
{
  return left.traction_speed_mps == right.traction_speed_mps &&
         left.steering_encoder_raw == right.steering_encoder_raw &&
         left.steering_angle_rad == right.steering_angle_rad &&
         left.fork_height_m == right.fork_height_m &&
         left.controller_fault_code == right.controller_fault_code;
}

bool ControlOdometryAdapter::health_payload_equal(
  const tjy_forklift_interfaces::msg::HardwareFeedback & left,
  const tjy_forklift_interfaces::msg::HardwareFeedback & right) noexcept
{
  // valid同时取决于原始通道是否已有样本和健康租约；首个通道到达可以
  // 只增加feedback_revision。只有健康原因/掩码完全由health_revision拥有。
  return left.persistent_health_reasons == right.persistent_health_reasons &&
         left.transient_health_reasons == right.transient_health_reasons &&
         left.transient_stale_feedback_mask == right.transient_stale_feedback_mask &&
         left.persistent_stale_feedback_mask == right.persistent_stale_feedback_mask;
}

bool ControlOdometryAdapter::counters_regressed(
  const tjy_forklift_interfaces::msg::HardwareFeedback & current,
  const tjy_forklift_interfaces::msg::HardwareFeedback & previous) noexcept
{
  for (std::size_t index = 0U; index < current.drive_lift_counters.size(); ++index) {
    if (current.drive_lift_counters[index] < previous.drive_lift_counters[index] ||
      current.steering_counters[index] < previous.steering_counters[index])
    {
      return true;
    }
  }
  return false;
}

bool ControlOdometryAdapter::valid_link_state(std::uint8_t state) noexcept
{
  using Message = tjy_forklift_interfaces::msg::HardwareFeedback;
  return state == Message::LINK_UNKNOWN || state == Message::LINK_ERROR_ACTIVE ||
         state == Message::LINK_ERROR_WARNING || state == Message::LINK_ERROR_PASSIVE ||
         state == Message::LINK_BUS_OFF || state == Message::LINK_STOPPED;
}

bool ControlOdometryAdapter::link_available(std::uint8_t state) noexcept
{
  using Message = tjy_forklift_interfaces::msg::HardwareFeedback;
  return state == Message::LINK_ERROR_ACTIVE ||
         state == Message::LINK_ERROR_WARNING ||
         state == Message::LINK_ERROR_PASSIVE;
}

void ControlOdometryAdapter::latch_fault() noexcept
{
  fault_latched_ = true;
}

ControlOdometryDecision ControlOdometryAdapter::decide(TimePoint now) noexcept
{
  ControlOdometryDecision output;
  output.fault_latched = fault_latched_;
  if (latest_.has_value()) {
    output.source_feedback_revision = latest_->feedback_revision;
    output.source_health_revision = latest_->health_revision;
  }
  if (fault_latched_) {
    output.issue = ControlOdometryIssue::kMalformedFeedback;
    return output;
  }
  if (!latest_.has_value() || !received_at_.has_value() || now < *received_at_ ||
    now - *received_at_ >= config_.feedback_timeout)
  {
    output.issue = ControlOdometryIssue::kNoFreshFeedback;
    return output;
  }
  const auto & feedback = *latest_;
  if (!feedback.traction_valid || !feedback.steering_valid ||
    !feedback.controller_fault_valid)
  {
    output.issue = ControlOdometryIssue::kInvalidChannel;
    return output;
  }
  if (feedback.persistent_health_reasons != 0U ||
    feedback.transient_health_reasons != 0U ||
    feedback.transient_stale_feedback_mask != 0U ||
    feedback.persistent_stale_feedback_mask != 0U ||
    feedback.controller_fault_code != 0U)
  {
    output.issue = ControlOdometryIssue::kHardwareHealth;
    return output;
  }
  if (!link_available(feedback.drive_lift_link_state) ||
    !link_available(feedback.steering_link_state))
  {
    output.issue = ControlOdometryIssue::kLinkUnavailable;
    return output;
  }
  if (std::abs(feedback.steering_angle_rad) > config_.maximum_steering_angle_rad) {
    output.issue = ControlOdometryIssue::kSteeringEnvelope;
    return output;
  }
  if (std::abs(feedback.traction_speed_mps) > config_.maximum_wheel_speed_mps) {
    output.issue = ControlOdometryIssue::kSpeedEnvelope;
    return output;
  }

  const double cosine = std::cos(feedback.steering_angle_rad);
  output.linear_x_mps = feedback.traction_speed_mps * cosine;
  output.angular_z_rad_s = output.linear_x_mps *
    std::tan(feedback.steering_angle_rad) / config_.effective_wheelbase_m;
  if (!std::isfinite(output.linear_x_mps) || !std::isfinite(output.angular_z_rad_s)) {
    latch_fault();
    output = ControlOdometryDecision{};
    output.fault_latched = true;
    output.issue = ControlOdometryIssue::kMalformedFeedback;
    output.source_feedback_revision = feedback.feedback_revision;
    output.source_health_revision = feedback.health_revision;
    return output;
  }
  output.publish = true;
  output.issue = ControlOdometryIssue::kNone;
  return output;
}

}  // namespace tjy_forklift_navigation
