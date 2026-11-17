#include "tjy_forklift_hardware/parking_scheduler.hpp"

#include <algorithm>
#include <stdexcept>

namespace tjy_forklift_hardware
{

ParkingHeartbeatScheduler::ParkingHeartbeatScheduler(
  ParkingScheduleConfig config, SchedulerTime start)
: config_(config),
  drive_lift_frames_(build_drive_lift_group(DriveLiftAction::kStop, 0U)),
  steering_frames_{build_steering_target(config.steering_hold_raw),
    make_frame(kControlPrefixId, {})},
  drive_lift_{start, start, 0U, 0U, 3U},
  steering_{start, start, 0U, 0U, 2U}
{
  const auto gap_count = config_.frame_gap.count();
  const auto drive_period_count = config_.drive_lift_period.count();
  if (config_.frame_gap <= std::chrono::nanoseconds::zero() ||
    config_.steering_period <= config_.frame_gap ||
    drive_period_count <= 0 || gap_count > (drive_period_count - 1) / 2)
  {
    throw std::invalid_argument(
            "parking periods must exceed their complete positive intra-group gaps");
  }
}

std::optional<ScheduledCanFrame> ParkingHeartbeatScheduler::take_due(
  SchedulerTime now) noexcept
{
  if (internal_fault_latched_) {
    return std::nullopt;
  }
  if (last_time_.has_value() && now < *last_time_) {
    internal_fault_latched_ = true;
    return std::nullopt;
  }
  if (pending_.has_value()) {
    return std::nullopt;
  }
  last_time_ = now;
  const bool drive_due = now >= drive_lift_.due;
  const bool steering_due = now >= steering_.due;
  if (!drive_due && !steering_due) {
    return std::nullopt;
  }

  const bool choose_drive = drive_due &&
    (!steering_due || drive_lift_.due <= steering_.due);
  const auto bus = choose_drive ? CanBusRole::kDriveLift : CanBusRole::kSteering;
  return issue(bus, now);
}

std::optional<ScheduledCanFrame> ParkingHeartbeatScheduler::take_due_for_bus(
  CanBusRole bus, SchedulerTime now) noexcept
{
  if (internal_fault_latched_) {
    return std::nullopt;
  }
  if (last_time_.has_value() && now < *last_time_) {
    internal_fault_latched_ = true;
    return std::nullopt;
  }
  if (pending_.has_value()) {
    return std::nullopt;
  }
  last_time_ = now;
  const StreamState * stream = nullptr;
  switch (bus) {
    case CanBusRole::kDriveLift:
      stream = &drive_lift_;
      break;
    case CanBusRole::kSteering:
      stream = &steering_;
      break;
    default:
      internal_fault_latched_ = true;
      return std::nullopt;
  }
  if (now < stream->due) {
    return std::nullopt;
  }
  return issue(bus, now);
}

bool ParkingHeartbeatScheduler::force_group_due(
  CanBusRole bus, SchedulerTime now) noexcept
{
  if (internal_fault_latched_ || pending_.has_value() ||
    (last_time_.has_value() && now < *last_time_))
  {
    internal_fault_latched_ = true;
    return false;
  }
  last_time_ = now;
  StreamState * stream = nullptr;
  switch (bus) {
    case CanBusRole::kDriveLift:
      stream = &drive_lift_;
      break;
    case CanBusRole::kSteering:
      stream = &steering_;
      break;
    default:
      internal_fault_latched_ = true;
      return false;
  }
  stream->frame_index = 0U;
  stream->group_started_at = now;
  stream->due = now;
  return true;
}

std::optional<ScheduledCanFrame> ParkingHeartbeatScheduler::issue(
  CanBusRole bus, SchedulerTime now) noexcept
{
  const bool choose_drive = bus == CanBusRole::kDriveLift;
  auto & stream = choose_drive ? drive_lift_ : steering_;
  if (stream.frame_index == 0U) {
    stream.frame_count = choose_drive ? 3U : (steering_bootstrap_ ? 1U : 2U);
  }
  // While bootstrapping, the steering group degenerates to its trailing 080#
  // keepalive; the single-frame group keeps stream.frame_index at 0.
  const auto & frame = choose_drive ?
    drive_lift_frames_[stream.frame_index] :
    (stream.frame_count == 1U ? steering_frames_[1] : steering_frames_[stream.frame_index]);
  pending_ = ScheduledCanFrame{
    next_token_++, bus, frame, stream.due, now,
    stream.group_sequence, stream.frame_index};
  return pending_;
}

bool ParkingHeartbeatScheduler::acknowledge_sent(
  std::uint64_t token, SchedulerTime sent_at) noexcept
{
  if (!pending_.has_value() || pending_->token != token) {
    return false;
  }
  if (internal_fault_latched_ || sent_at < pending_->issued_at ||
    (last_time_.has_value() && sent_at < *last_time_))
  {
    internal_fault_latched_ = true;
    return false;
  }
  if (sent_at < pending_->not_before) {
    internal_fault_latched_ = true;
    return false;
  }
  last_time_ = sent_at;

  StreamState & stream = pending_->bus == CanBusRole::kDriveLift ?
    drive_lift_ : steering_;
  const std::uint8_t frame_count = stream.frame_count;
  if (pending_->frame_index != stream.frame_index) {
    return false;
  }
  if (stream.frame_index == 0U) {
    stream.group_started_at = sent_at;
  }

  ++stream.frame_index;
  if (stream.frame_index < frame_count) {
    stream.due = sent_at + config_.frame_gap;
  } else {
    stream.frame_index = 0U;
    ++stream.group_sequence;
    const auto period = pending_->bus == CanBusRole::kDriveLift ?
      config_.drive_lift_period : config_.steering_period;
    const auto nominal_next = stream.group_started_at + period;
    stream.due = sent_at >= nominal_next ? sent_at + period :
      std::max(nominal_next, sent_at + config_.frame_gap);
  }
  pending_.reset();
  return true;
}

bool ParkingHeartbeatScheduler::acknowledge_failed(
  std::uint64_t token, SchedulerTime failed_at) noexcept
{
  if (!pending_.has_value() || pending_->token != token) {
    return false;
  }
  if (internal_fault_latched_ || failed_at < pending_->issued_at ||
    failed_at < pending_->not_before ||
    (last_time_.has_value() && failed_at < *last_time_))
  {
    internal_fault_latched_ = true;
    return false;
  }
  last_time_ = failed_at;

  StreamState & stream = pending_->bus == CanBusRole::kDriveLift ?
    drive_lift_ : steering_;
  const auto period = pending_->bus == CanBusRole::kDriveLift ?
    config_.drive_lift_period : config_.steering_period;

  // The verified protocol is a framed group. After any partial failure, begin
  // again at the prefix/target instead of transmitting the remaining suffix as
  // if the earlier frame had reached the controller.
  stream.frame_index = 0U;
  stream.group_started_at = failed_at;
  stream.due = failed_at + period;
  pending_.reset();
  return true;
}

bool ParkingHeartbeatScheduler::has_pending() const noexcept
{
  return pending_.has_value();
}

bool ParkingHeartbeatScheduler::group_in_progress(CanBusRole bus) const noexcept
{
  switch (bus) {
    case CanBusRole::kDriveLift:
      return drive_lift_.frame_index != 0U;
    case CanBusRole::kSteering:
      return steering_.frame_index != 0U;
    default:
      return true;
  }
}

bool ParkingHeartbeatScheduler::internal_fault_latched() const noexcept
{
  return internal_fault_latched_;
}

void ParkingHeartbeatScheduler::set_steering_hold_raw(std::int32_t raw)
{
  config_.steering_hold_raw = raw;
  steering_frames_[0] = build_steering_target(raw);
}

void ParkingHeartbeatScheduler::set_steering_bootstrap(bool active) noexcept
{
  steering_bootstrap_ = active;
}

}  // namespace tjy_forklift_hardware
