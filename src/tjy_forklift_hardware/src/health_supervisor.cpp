#include "tjy_forklift_hardware/health_supervisor.hpp"

#include <limits>
#include <stdexcept>

namespace tjy_forklift_hardware
{
namespace
{

constexpr std::uint32_t kKnownFeedbackMask = 0x0FU;

std::optional<std::size_t> bus_index(CanBusRole bus) noexcept
{
  switch (bus) {
    case CanBusRole::kDriveLift:
      return 0U;
    case CanBusRole::kSteering:
      return 1U;
    default:
      return std::nullopt;
  }
}

std::optional<std::size_t> feedback_index(FeedbackChannel channel) noexcept
{
  const auto index = static_cast<std::size_t>(channel);
  return index < 4U ? std::optional<std::size_t>(index) : std::nullopt;
}

bool valid_link_state(CanLinkState state) noexcept
{
  switch (state) {
    case CanLinkState::kErrorActive:
    case CanLinkState::kErrorWarning:
    case CanLinkState::kErrorPassive:
    case CanLinkState::kBusOff:
    case CanLinkState::kStopped:
    case CanLinkState::kUnknown:
      return true;
    default:
      return false;
  }
}

bool link_holds(CanLinkState state) noexcept
{
  return state == CanLinkState::kBusOff || state == CanLinkState::kStopped ||
         state == CanLinkState::kUnknown;
}

bool counter_regressed(const LinkCounters & current, const LinkCounters & previous) noexcept
{
  return current.bus_error < previous.bus_error || current.bus_off < previous.bus_off ||
         current.restarts < previous.restarts;
}

LinkCounters counter_delta(const LinkCounters & current, const LinkCounters & baseline) noexcept
{
  return {
    current.bus_error - baseline.bus_error,
    current.bus_off - baseline.bus_off,
    current.restarts - baseline.restarts};
}

}  // namespace

HardwareHealthSupervisor::HardwareHealthSupervisor(HealthConfig config)
: config_(config)
{
  if ((config_.required_feedback_mask & ~kKnownFeedbackMask) != 0U) {
    throw std::invalid_argument("required feedback mask contains an unknown channel");
  }
  for (std::size_t index = 0U; index < config_.feedback_timeouts.size(); ++index) {
    if ((config_.required_feedback_mask & (1U << index)) != 0U &&
      config_.feedback_timeouts[index] <= std::chrono::nanoseconds::zero())
    {
      throw std::invalid_argument("required feedback timeout must be positive");
    }
  }
}

void HardwareHealthSupervisor::note_gate_transition() noexcept
{
  if (gate_revision_ == std::numeric_limits<std::uint64_t>::max()) {
    persistent_reasons_ |= kHealthInternalFault;
    return;
  }
  ++gate_revision_;
}

void HardwareHealthSupervisor::latch_persistent(std::uint32_t reasons) noexcept
{
  const auto newly_latched = reasons & ~persistent_reasons_;
  if (newly_latched != 0U) {
    persistent_reasons_ |= newly_latched;
    note_gate_transition();
  }
}

bool HardwareHealthSupervisor::accept_time(HealthTime now) noexcept
{
  if (last_time_.has_value() && now < *last_time_) {
    latch_persistent(kHealthInternalFault);
    return false;
  }
  last_time_ = now;
  return true;
}

bool HardwareHealthSupervisor::observe_link(
  const LinkSnapshot & snapshot, HealthTime now) noexcept
{
  const auto index = bus_index(snapshot.bus);
  if (!index.has_value() || !valid_link_state(snapshot.state)) {
    latch_persistent(kHealthInternalFault);
    return false;
  }
  if (!accept_time(now)) {
    return false;
  }

  auto & record = links_[*index];
  const bool held_before = !record.present || link_holds(record.state);
  const bool drive = snapshot.bus == CanBusRole::kDriveLift;

  if (snapshot.state == CanLinkState::kBusOff) {
    latch_persistent(drive ? kDriveBusOff : kSteeringBusOff);
  }
  if (record.present && counter_regressed(snapshot.counters, record.counters.current)) {
    latch_persistent(kHealthInternalFault);
    return false;
  }

  if (!record.counters.baseline_established) {
    record.counters.baseline_established = true;
    record.counters.baseline = snapshot.counters;
  } else {
    if (snapshot.counters.bus_off > record.counters.current.bus_off) {
      latch_persistent(drive ? kDriveBusOff : kSteeringBusOff);
    }
    if (snapshot.counters.restarts > record.counters.current.restarts) {
      latch_persistent(drive ? kDriveRestart : kSteeringRestart);
    }
  }

  record.present = true;
  record.state = snapshot.state;
  record.counters.current = snapshot.counters;
  record.counters.delta = counter_delta(snapshot.counters, record.counters.baseline);
  const bool held_after = link_holds(record.state);
  if (held_before != held_after) {
    note_gate_transition();
  }
  return true;
}

bool HardwareHealthSupervisor::feedback_is_fresh(
  std::size_t index, HealthTime now) const noexcept
{
  if (!feedback_times_[index].has_value() || now < *feedback_times_[index]) {
    return false;
  }
  return now - *feedback_times_[index] < config_.feedback_timeouts[index];
}

void HardwareHealthSupervisor::refresh_feedback_staleness(HealthTime now) noexcept
{
  if (!feedback_armed_) {
    return;
  }
  for (std::size_t index = 0U; index < feedback_times_.size(); ++index) {
    if ((config_.required_feedback_mask & (1U << index)) == 0U) {
      continue;
    }
    const bool stale_now = !feedback_is_fresh(index, now);
    if (stale_now != feedback_stale_[index]) {
      feedback_stale_[index] = stale_now;
      note_gate_transition();
    }
  }
}

bool HardwareHealthSupervisor::observe_feedback(
  FeedbackChannel channel, HealthTime now) noexcept
{
  const auto index = feedback_index(channel);
  if (!index.has_value()) {
    latch_persistent(kHealthInternalFault);
    return false;
  }
  if (!accept_time(now)) {
    return false;
  }

  // Check the old timestamp first. Otherwise a late sample could overwrite the
  // evidence of a stale interval between two arbiter evaluations.
  refresh_feedback_staleness(now);
  feedback_times_[*index] = now;
  refresh_feedback_staleness(now);
  return true;
}

bool HardwareHealthSupervisor::record_send_result(
  CanBusRole bus, bool success, HealthTime now) noexcept
{
  if (!bus_index(bus).has_value()) {
    latch_persistent(kHealthInternalFault);
    return false;
  }
  if (!accept_time(now)) {
    return false;
  }
  if (!success) {
    latch_persistent(bus == CanBusRole::kDriveLift ?
      kDriveSendFailure : kSteeringSendFailure);
  }
  return true;
}

bool HardwareHealthSupervisor::report_controller_fault(
  std::uint16_t code, HealthTime now) noexcept
{
  if (!accept_time(now)) {
    return false;
  }
  if (code != 0U) {
    latch_persistent(kControllerFaultActive);
  }
  return true;
}

bool HardwareHealthSupervisor::arm_feedback_monitoring(HealthTime now) noexcept
{
  if (!accept_time(now)) {
    return false;
  }
  if (feedback_armed_) {
    return true;
  }
  for (std::size_t index = 0U; index < feedback_times_.size(); ++index) {
    if ((config_.required_feedback_mask & (1U << index)) != 0U &&
      !feedback_is_fresh(index, now))
    {
      return false;
    }
  }
  feedback_armed_ = true;
  note_gate_transition();
  return true;
}

bool HardwareHealthSupervisor::report_feedback_recovery_failed(
  std::uint32_t channel_mask, HealthTime now) noexcept
{
  if (!accept_time(now)) {
    return false;
  }
  refresh_feedback_staleness(now);
  if (channel_mask == 0U || (channel_mask & ~config_.required_feedback_mask) != 0U) {
    latch_persistent(kHealthInternalFault);
    return false;
  }

  std::uint32_t current_stale_mask = 0U;
  for (std::size_t index = 0U; index < feedback_stale_.size(); ++index) {
    if (feedback_stale_[index]) {
      current_stale_mask |= 1U << index;
    }
  }
  if ((channel_mask & current_stale_mask) != channel_mask) {
    latch_persistent(kHealthInternalFault);
    return false;
  }

  const auto newly_latched = channel_mask & ~persistent_stale_feedback_mask_;
  persistent_stale_feedback_mask_ |= channel_mask;
  if (newly_latched != 0U) {
    if ((persistent_reasons_ & kFeedbackStale) != 0U) {
      note_gate_transition();
    } else {
      latch_persistent(kFeedbackStale);
    }
  }
  return true;
}

HealthDecision HardwareHealthSupervisor::evaluate(HealthTime now) noexcept
{
  if (accept_time(now)) {
    refresh_feedback_staleness(now);
  }

  std::uint32_t transient = 0U;
  for (const auto & link : links_) {
    if (!link.present || link_holds(link.state)) {
      transient |= kLinkNotReady;
    }
  }

  std::uint32_t transient_stale_mask = 0U;
  if (!feedback_armed_) {
    transient |= kFeedbackNotArmed;
  } else {
    for (std::size_t index = 0U; index < feedback_stale_.size(); ++index) {
      if (feedback_stale_[index]) {
        transient_stale_mask |= 1U << index;
      }
    }
    if (transient_stale_mask != 0U) {
      transient |= kFeedbackStale;
    }
  }

  std::array<BusHealthCounters, 2> counters{};
  for (std::size_t index = 0U; index < links_.size(); ++index) {
    counters[index] = links_[index].counters;
  }
  return {
    persistent_reasons_ != 0U || transient != 0U,
    false,
    persistent_reasons_,
    transient,
    transient_stale_mask,
    persistent_stale_feedback_mask_,
    gate_revision_,
    counters};
}

bool HardwareHealthSupervisor::feedback_armed() const noexcept
{
  return feedback_armed_;
}

std::uint32_t HardwareHealthSupervisor::persistent_reasons() const noexcept
{
  return persistent_reasons_;
}

std::uint64_t HardwareHealthSupervisor::gate_revision() const noexcept
{
  return gate_revision_;
}

}  // namespace tjy_forklift_hardware
