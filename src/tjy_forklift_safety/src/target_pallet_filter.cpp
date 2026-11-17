#include "tjy_forklift_safety/target_pallet_filter.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace tjy_forklift_safety
{
namespace
{

constexpr std::int64_t kNanosecondsPerSecond = 1000000000LL;

std::int64_t stamp_ns(const builtin_interfaces::msg::Time & stamp) noexcept
{
  if (stamp.sec < 0 || stamp.nanosec >= static_cast<std::uint32_t>(kNanosecondsPerSecond)) {
    return -1;
  }
  return static_cast<std::int64_t>(stamp.sec) * kNanosecondsPerSecond +
         static_cast<std::int64_t>(stamp.nanosec);
}

std::optional<TargetPalletFilter::TimePoint> steady_source_time(
  const builtin_interfaces::msg::Time & source,
  const builtin_interfaces::msg::Time & ros_now,
  TargetPalletFilter::TimePoint received_at) noexcept
{
  const auto source_ns = stamp_ns(source);
  const auto now_ns = stamp_ns(ros_now);
  if (source_ns <= 0 || now_ns <= 0 || source_ns > now_ns) {
    return std::nullopt;
  }
  const auto age = std::chrono::nanoseconds(now_ns - source_ns);
  if (age > received_at.time_since_epoch()) {
    return std::nullopt;
  }
  return received_at - age;
}

std::chrono::nanoseconds seconds(double value, const char * name)
{
  if (!std::isfinite(value) || value <= 0.0) {
    throw std::invalid_argument(std::string(name) + " must be positive finite seconds");
  }
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(value));
}

}  // namespace

bool TargetPalletExclusion::contains(const Point2 & point) const noexcept
{
  const double dx = point.x_m - center_x_m;
  const double dy = point.y_m - center_y_m;
  const double c = std::cos(yaw_rad);
  const double s = std::sin(yaw_rad);
  const double local_x = c * dx + s * dy;
  const double local_y = -s * dx + c * dy;
  return std::abs(local_x) <= half_length_m && std::abs(local_y) <= half_width_m;
}

TargetPalletFilterConfig make_target_pallet_filter_config(
  const tjy_forklift_config::VehicleConfiguration & vehicle,
  const tjy_forklift_sensors::SensorConfiguration & sensors,
  const tjy_forklift_config::MissionConfiguration & mission)
{
  TargetPalletFilterConfig output;
  output.base_frame = vehicle.base_frame;
  output.mission_timeout = seconds(vehicle.can.intent_timeout_s, "mission target timeout");
  output.observation_timeout = seconds(
    sensors.d435i.precision_observation.source_timeout_s,
    "target pallet observation timeout");
  output.pallet_length_m = vehicle.geometry.insertion_length_m;
  output.pallet_width_m = vehicle.geometry.load_width_m;
  output.margin_m = sensors.olei_near_field.target_pallet_exclusion_margin_m;
  output.tracking_timeout = seconds(vehicle.can.feedback_timeout_s.at(0), "target feedback timeout");
  output.pose_timeout = seconds(mission.localization.tracked_pose_timeout_s, "target pose timeout");
  output.tracking_uncertainty_m = mission.docking_runtime.insertion_evidence.consistency_tolerance_m +
    0.5 * std::hypot(output.pallet_length_m, output.pallet_width_m) *
    std::sin(mission.acceptance.pickup_heading_limit_rad);
  return output;
}

TargetPalletFilter::TargetPalletFilter(TargetPalletFilterConfig config)
: config_(std::move(config))
{
  if (config_.base_frame != "base_footprint" ||
    config_.mission_timeout <= std::chrono::nanoseconds::zero() ||
    config_.observation_timeout <= std::chrono::nanoseconds::zero() ||
    config_.pallet_length_m <= 0.0 || config_.pallet_width_m <= 0.0 ||
    !std::isfinite(config_.margin_m) || config_.margin_m < 0.0 ||
    config_.margin_m > 0.25 || config_.tracking_timeout.count() <= 0 ||
    config_.pose_timeout.count() <= 0 || !std::isfinite(config_.tracking_uncertainty_m) ||
    config_.tracking_uncertainty_m < 0 ||
    config_.pallet_length_m / 2.0 + config_.margin_m <= 2.0 * config_.tracking_uncertainty_m ||
    config_.pallet_width_m / 2.0 + config_.margin_m <= 2.0 * config_.tracking_uncertainty_m)
  {
    throw std::invalid_argument("target pallet filter configuration is invalid");
  }
}

bool TargetPalletFilter::observe_mission(
  const tjy_forklift_interfaces::msg::MissionLoadState & message,
  const builtin_interfaces::msg::Time & ros_now, TimePoint received_at) noexcept
{
  const auto source_ns = stamp_ns(message.header.stamp);
  const auto source_time = steady_source_time(message.header.stamp, ros_now, received_at);
  const bool identity_regressed = message.task_epoch < highest_mission_epoch_ ||
    (message.task_epoch == highest_mission_epoch_ &&
    message.mission_revision < highest_mission_revision_);
  if (!identity_regressed && source_ns > 0 && last_mission_source_ns_.has_value() &&
    source_ns <= *last_mission_source_ns_) {return false;}
  if (!source_time.has_value() || message.header.frame_id != config_.base_frame ||
    message.task_epoch == 0U ||
    (last_mission_source_ns_.has_value() && source_ns <= *last_mission_source_ns_) ||
    identity_regressed)
  {
    mission_.reset();
    return false;
  }
  if (message.task_epoch != highest_mission_epoch_) {
    observation_.reset();
    tracking_.reset();
    highest_action_token_ = 0U;
    last_tracking_source_ns_ = 0;
    tracking_seen_ = false;
  }
  if (mission_.has_value() && (message.station_id != 1U ||
    message.operation != tjy_forklift_interfaces::msg::MissionLoadState::OPERATION_PICKUP))
  {
    observation_.reset();
  }
  if (mission_.has_value() && mission_->station_id != message.station_id) {
    tracking_.reset();
    tracking_seen_ = false;
  }
  highest_mission_epoch_ = message.task_epoch;
  highest_mission_revision_ = message.mission_revision;
  last_mission_source_ns_ = source_ns;
  mission_ = MissionSample{
    *source_time, message.task_epoch, message.mission_revision,
    message.station_id == 1U &&
    message.operation == tjy_forklift_interfaces::msg::MissionLoadState::OPERATION_PICKUP,
    message.operation == tjy_forklift_interfaces::msg::MissionLoadState::OPERATION_DROPOFF,
    message.station_id};
  return true;
}

bool TargetPalletFilter::observe_observation(
  const tjy_forklift_interfaces::msg::PalletFaceObservation & message,
  const builtin_interfaces::msg::Time & ros_now, TimePoint received_at) noexcept
{
  constexpr double kPi = 3.14159265358979323846;
  const auto source_ns = stamp_ns(message.header.stamp);
  const auto source_time = steady_source_time(message.header.stamp, ros_now, received_at);
  // 队列中的重复/旧帧不撤销当前证据，也不能延长其租约。
  if (message.observation_revision > 0U &&
    message.observation_revision <= last_observation_revision_) {
    return false;
  }
  if (source_ns > 0 && last_observation_source_ns_.has_value() &&
    source_ns <= *last_observation_source_ns_) {
    return false;
  }
  if (!source_time.has_value() || message.header.frame_id != config_.base_frame ||
    !message.valid || message.observation_revision == 0U ||
    !std::isfinite(message.longitudinal_m) || !std::isfinite(message.lateral_m) ||
    !std::isfinite(message.yaw_rad) || std::abs(message.yaw_rad) > kPi ||
    (last_observation_source_ns_.has_value() &&
    source_ns <= *last_observation_source_ns_) ||
    message.observation_revision <= last_observation_revision_)
  {
    // 新的无效帧也是撤销证据；同revision随后改成valid不能复活过滤。
    // 无源时间的撤销只推进序号，不伪造新的测量时间。
    last_observation_revision_ = std::max(
      last_observation_revision_, message.observation_revision);
    if (source_ns > 0) {last_observation_source_ns_ = source_ns;}
    observation_.reset();
    return false;
  }
  last_observation_source_ns_ = source_ns;
  last_observation_revision_ = message.observation_revision;
  observation_ = ObservationSample{
    *source_time, message.longitudinal_m, message.lateral_m, message.yaw_rad};
  return true;
}

bool TargetPalletFilter::observe_tracking(
  const tjy_forklift_interfaces::msg::PalletTargetEvidence & message,
  const builtin_interfaces::msg::Time & ros_now, TimePoint received_at) noexcept
{
  if (!mission_.has_value() || message.mission_epoch != mission_->task_epoch ||
    message.mission_revision != mission_->revision || message.action_token == 0U ||
    message.action_token < highest_action_token_)
  {
    return false;
  }
  if (message.action_token > highest_action_token_) {
    tracking_.reset();
    highest_action_token_ = message.action_token;
    last_tracking_source_ns_ = 0;
  }
  const auto source_ns = stamp_ns(message.header.stamp);
  // 无效通知可以复用旧revision来立即撤销；旧时刻的通知不能撤销更新证据。
  if (source_ns > 0 && source_ns < last_tracking_source_ns_) {return false;}
  if (!message.valid) {
    tracking_.reset();
    return false;
  }
  if (source_ns == last_tracking_source_ns_) {return false;}
  const auto source = steady_source_time(message.header.stamp, ros_now, received_at);
  const auto pose = steady_source_time(message.pose_source_stamp, ros_now, received_at);
  const bool operation_matches = (mission_->station_1_pickup && message.maneuver == message.INSERT) ||
    (mission_->dropoff && message.maneuver == message.WITHDRAW);
  if (!source.has_value() || !pose.has_value() || !operation_matches ||
    message.header.frame_id != config_.base_frame ||
    !std::isfinite(message.face.x) || !std::isfinite(message.face.y) ||
    !std::isfinite(message.face.theta) || std::abs(message.face.theta) > std::acos(-1.0) ||
    received_at - *source >= config_.tracking_timeout ||
    received_at - *pose >= config_.pose_timeout)
  {
    tracking_.reset();
    return false;
  }
  tracking_ = message;
  tracking_source_at_ = source;
  tracking_pose_at_ = pose;
  tracking_received_at_ = received_at;
  last_tracking_source_ns_ = source_ns;
  tracking_seen_ = true;
  return true;
}

std::optional<TargetPalletExclusion> TargetPalletFilter::exclusion(
  TimePoint now) const noexcept
{
  if (!mission_.has_value() || mission_->stamp > now ||
    now - mission_->stamp > config_.mission_timeout) {return std::nullopt;}
  double x, y, yaw;
  double margin = config_.margin_m;
  if (tracking_seen_) {
    if (!tracking_.has_value() || tracking_->mission_revision != mission_->revision ||
      tracking_->mission_epoch != mission_->task_epoch ||
      *tracking_source_at_ > now || *tracking_pose_at_ > now ||
      now - *tracking_source_at_ >= config_.tracking_timeout ||
      now - *tracking_pose_at_ >= config_.pose_timeout ||
      now - *tracking_received_at_ >= config_.mission_timeout)
    {
      return std::nullopt;
    }
    x = tracking_->face.x;
    y = tracking_->face.y;
    yaw = tracking_->face.theta;
    // 位姿与轮速最多允许YAML中的距离差。减少原目标余量，不能扩大盲区来吞掉误差。
    // 抽叉还继承了上次插入停车时的一份变换误差，因此扣除两份预算。
    margin -= config_.tracking_uncertainty_m *
      (tracking_->maneuver == tracking_->WITHDRAW ? 2.0 : 1.0);
  } else {
    if (!mission_->station_1_pickup || !observation_.has_value() ||
      observation_->stamp > now || now - observation_->stamp > config_.observation_timeout)
    {
      return std::nullopt;
    }
    x = observation_->face_x_m;
    y = observation_->face_y_m;
    yaw = observation_->yaw_rad;
  }
  const double c = std::cos(yaw), s = std::sin(yaw);
  return TargetPalletExclusion{x - c * config_.pallet_length_m / 2.0,
    y - s * config_.pallet_length_m / 2.0, yaw,
    config_.pallet_length_m / 2.0 + margin, config_.pallet_width_m / 2.0 + margin};
}

}  // namespace tjy_forklift_safety
