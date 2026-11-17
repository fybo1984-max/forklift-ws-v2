#include "tjy_forklift_localization/ros_localization_adapter.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <sstream>
#include <utility>

#include "diagnostic_msgs/msg/key_value.hpp"

namespace tjy_forklift_localization
{
namespace
{

struct YawConversion
{
  double yaw_rad{};
  bool valid{};
};

std::int64_t stamp_ns(const builtin_interfaces::msg::Time & stamp) noexcept
{
  constexpr std::int64_t kNsPerSecond = 1000000000LL;
  if (stamp.sec < 0 || stamp.nanosec >= kNsPerSecond) {return 0;}
  return static_cast<std::int64_t>(stamp.sec) * kNsPerSecond + stamp.nanosec;
}

YawConversion quaternion_to_yaw(const geometry_msgs::msg::Quaternion & quaternion)
{
  const std::array<double, 4> values = {
    quaternion.x, quaternion.y, quaternion.z, quaternion.w};
  if (!std::all_of(values.begin(), values.end(), [](double value) {
      return std::isfinite(value);
    }))
  {
    return {std::numeric_limits<double>::quiet_NaN(), false};
  }

  // Scaling before normalization avoids overflow. Quaternion scale has no
  // unit and does not change the represented rotation.
  const double scale = std::max(
    {std::abs(quaternion.x), std::abs(quaternion.y),
      std::abs(quaternion.z), std::abs(quaternion.w)});
  if (!(scale > 0.0)) {
    return {std::numeric_limits<double>::quiet_NaN(), false};
  }
  const double x = quaternion.x / scale;
  const double y = quaternion.y / scale;
  const double z = quaternion.z / scale;
  const double w = quaternion.w / scale;
  const double norm = std::hypot(std::hypot(x, y), std::hypot(z, w));
  if (!std::isfinite(norm) || !(norm > 0.0)) {
    return {std::numeric_limits<double>::quiet_NaN(), false};
  }

  const double qx = x / norm;
  const double qy = y / norm;
  const double qz = z / norm;
  const double qw = w / norm;
  const double sin_yaw = 2.0 * (qw * qz + qx * qy);
  const double cos_yaw = 1.0 - 2.0 * (qy * qy + qz * qz);
  return {std::atan2(sin_yaw, cos_yaw), true};
}

std::string issue_text(std::uint32_t mask)
{
  if (mask == 0U) {
    return "localization usable";
  }
  struct NamedIssue {std::uint32_t bit; const char * name;};
  const std::array<NamedIssue, 9> issues = {{
    {issue_bit(LocalizationIssue::kMissing), "tracked_pose_missing"},
    {issue_bit(LocalizationIssue::kStale), "tracked_pose_stale"},
    {issue_bit(LocalizationIssue::kFutureTimestamp), "future_pose_time"},
    {issue_bit(LocalizationIssue::kFrameMismatch), "frame_mismatch"},
    {issue_bit(LocalizationIssue::kNonFinitePose), "non_finite_pose"},
    {issue_bit(LocalizationIssue::kSampleTimeRegressed), "pose_receipt_time_regressed"},
    {adapter_issue_bit(LocalizationAdapterIssue::kInvalidQuaternion), "invalid_quaternion"},
    {adapter_issue_bit(LocalizationAdapterIssue::kInvalidSourceTime), "invalid_source_time"},
    {adapter_issue_bit(LocalizationAdapterIssue::kFrozenMapUnconfirmed), "frozen_map_match_unconfirmed"},
  }};
  std::ostringstream output;
  bool first = true;
  for (const auto & issue : issues) {
    if ((mask & issue.bit) != 0U) {
      if (!first) {
        output << ',';
      }
      output << issue.name;
      first = false;
    }
  }
  if ((mask & issue_bit(LocalizationIssue::kEvaluationTimeRegressed)) != 0U) {
    if (!first) {
      output << ',';
    }
    output << "evaluation_time_regressed";
  }
  return output.str();
}

diagnostic_msgs::msg::KeyValue key_value(std::string key, std::string value)
{
  diagnostic_msgs::msg::KeyValue result;
  result.key = std::move(key);
  result.value = std::move(value);
  return result;
}

}  // namespace

LocalizationRosAdapter::LocalizationRosAdapter(LocalizationRosAdapterPolicy policy)
: policy_(std::move(policy)), gate_(policy_.quality)
{
}

LocalizationQualityOutput LocalizationRosAdapter::observe_pose(
  const geometry_msgs::msg::PoseStamped & message,
  const builtin_interfaces::msg::Time & ros_now,
  std::chrono::steady_clock::time_point receipt_time)
{
  // A fresh sample after an unobserved gap cannot reuse map confirmation from
  // the previous trajectory/session merely by replacing the stale sample.
  if (gate_.evaluate(receipt_time).issue_mask != 0U) {
    frozen_map_confirmed_at_.reset();
  }
  const auto source = stamp_ns(message.header.stamp);
  const auto current = stamp_ns(ros_now);
  if (source <= 0 || current <= 0) {
    source_time_issue_ = adapter_issue_bit(LocalizationAdapterIssue::kInvalidSourceTime);
    return decide(receipt_time);
  }
  if (source > current && std::chrono::nanoseconds(source - current) >
    policy_.quality.maximum_future_skew)
  {
    source_time_issue_ = issue_bit(LocalizationIssue::kFutureTimestamp);
    return decide(receipt_time);
  }
  // 队列旧帧既不续租也不撤销较新证据；无效新帧同样消耗源时间，不能原帧改值复活。
  if (source <= last_source_ns_) {return decide(receipt_time);}
  last_source_ns_ = source;
  source_time_issue_ = 0U;
  const auto yaw = quaternion_to_yaw(message.pose.orientation);
  latest_quaternion_invalid_ = !yaw.valid;
  latest_pose_frame_ = message.header.frame_id;

  LocalizationSample sample;
  // ROS时钟只用于计算测量年龄，随后用steady clock管理租约；队列延迟不能被当成新测量。
  sample.stamp = receipt_time - std::chrono::nanoseconds(current - source);
  latest_pose_source_time_ = sample.stamp;
  sample.frame_id = message.header.frame_id;
  sample.x_m = message.pose.position.x;
  sample.y_m = message.pose.position.y;
  sample.yaw_rad = yaw.yaw_rad;
  gate_.observe(sample, receipt_time);
  return decide(receipt_time);
}

LocalizationQualityOutput LocalizationRosAdapter::evaluate(
  std::chrono::steady_clock::time_point now)
{
  return decide(now);
}

LocalizationQualityOutput LocalizationRosAdapter::decide(
  std::chrono::steady_clock::time_point now)
{
  std::uint32_t mask = gate_.evaluate(now).issue_mask | source_time_issue_;
  if (latest_quaternion_invalid_) {
    mask |= adapter_issue_bit(LocalizationAdapterIssue::kInvalidQuaternion);
  }
  if (mask != 0U) {
    frozen_map_confirmed_at_.reset();
  }
  // A graph match must precede a newer source-stamped pose. Fresh local SLAM
  // alone is not global localization. This adds no fixed startup wait.
  if (policy_.require_frozen_map_match &&
    (!frozen_map_confirmed_at_.has_value() || !latest_pose_source_time_.has_value() ||
    *latest_pose_source_time_ < *frozen_map_confirmed_at_))
  {
    mask |= adapter_issue_bit(LocalizationAdapterIssue::kFrozenMapUnconfirmed);
  }
  return publish(mask);
}

LocalizationQualityOutput LocalizationRosAdapter::observe_frozen_map_match(
  bool confirmed, std::chrono::steady_clock::time_point receipt_time)
{
  if (!confirmed) {
    frozen_map_confirmed_at_.reset();
  } else if (!frozen_map_confirmed_at_.has_value()) {
    frozen_map_confirmed_at_ = receipt_time;
  }
  return decide(receipt_time);
}

bool LocalizationRosAdapter::frozen_map_match_confirmed() const noexcept
{
  return frozen_map_confirmed_at_.has_value();
}

LocalizationQualityOutput LocalizationRosAdapter::publish(std::uint32_t issue_mask)
{
  if (!has_output_ || issue_mask != last_issue_mask_) {
    ++revision_;
    last_issue_mask_ = issue_mask;
    has_output_ = true;
  }
  return {issue_mask == 0U, issue_mask, revision_};
}

diagnostic_msgs::msg::DiagnosticStatus LocalizationRosAdapter::make_diagnostic_status(
  const LocalizationQualityOutput & output) const
{
  diagnostic_msgs::msg::DiagnosticStatus status;
  status.name = "tjy_forklift/localization_quality";
  status.hardware_id = "cartographer_tracked_pose";
  status.level = output.motion_permitted ?
    diagnostic_msgs::msg::DiagnosticStatus::OK :
    diagnostic_msgs::msg::DiagnosticStatus::ERROR;
  status.message = issue_text(output.issue_mask);
  status.values.push_back(key_value(
    "motion_permitted", output.motion_permitted ? "true" : "false"));
  status.values.push_back(key_value("issue_mask", std::to_string(output.issue_mask)));
  status.values.push_back(key_value("revision", std::to_string(output.revision)));
  status.values.push_back(key_value("tracked_pose_frame", latest_pose_frame_));
  return status;
}

}  // namespace tjy_forklift_localization
