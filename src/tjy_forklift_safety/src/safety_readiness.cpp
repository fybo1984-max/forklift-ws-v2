#include "tjy_forklift_safety/safety_readiness.hpp"

#include <algorithm>
#include <limits>
#include <stdexcept>

namespace tjy_forklift_safety
{
namespace
{

constexpr std::int64_t kNanosecondsPerSecond = 1000000000LL;
using Health = tjy_forklift_interfaces::msg::OleiSensorHealth;

std::optional<std::int64_t> stamp_nanoseconds(
  const builtin_interfaces::msg::Time & stamp) noexcept
{
  if (stamp.sec < 0 || stamp.nanosec >= kNanosecondsPerSecond) {
    return std::nullopt;
  }
  return static_cast<std::int64_t>(stamp.sec) * kNanosecondsPerSecond +
         static_cast<std::int64_t>(stamp.nanosec);
}

SensorIndex sensor_index_from_name(const std::string & name)
{
  if (name == "front_left") {
    return SensorIndex::kFrontLeft;
  }
  if (name == "front_right") {
    return SensorIndex::kFrontRight;
  }
  if (name == "fork") {
    return SensorIndex::kFork;
  }
  throw std::invalid_argument("OLEI health identity is outside the reviewed sensor set");
}

bool all_true(const std::array<bool, kOleiSensorCount> & values) noexcept
{
  return std::all_of(values.begin(), values.end(), [](bool value) {return value;});
}

}  // namespace

SafetyReadinessGateLevel derive_safety_gate_level(
  const SafetyFieldGateInputs & inputs) noexcept
{
  return inputs.vehicle_owner_field_accepted &&
         inputs.olei_near_field_accepted &&
         inputs.safety_topology_field_accepted ?
         SafetyReadinessGateLevel::kFieldAccepted :
         SafetyReadinessGateLevel::kOfflineAccepted;
}

OleiHealthInbox::OleiHealthInbox(
  const tjy_forklift_sensors::SensorConfiguration & sensors,
  std::chrono::nanoseconds timeout)
: timeout_(timeout)
{
  if (timeout_ <= std::chrono::nanoseconds::zero() ||
    sensors.olei_near_field.sensors.size() != kOleiSensorCount)
  {
    throw std::invalid_argument("OLEI health inbox requires three sensors and a positive timeout");
  }
  std::array<bool, kOleiSensorCount> assigned{};
  for (const auto & sensor : sensors.olei_near_field.sensors) {
    const auto index = index_of(sensor_index_from_name(sensor.name));
    if (assigned[index] || sensor.network.destination_ports.size() != 1U) {
      throw std::invalid_argument("OLEI health identities must be unique unicast endpoints");
    }
    assigned[index] = true;
    channels_[index].expected = {
      sensor.name, sensor.frame_id, sensor.network.device_ip,
      sensor.network.destination_ip, sensor.network.destination_ports.front()};
  }
  if (!all_true(assigned)) {
    throw std::invalid_argument("OLEI health inbox requires all reviewed sensor roles");
  }
}

bool OleiHealthInbox::observe(
  SensorIndex sensor, const Health & message,
  const builtin_interfaces::msg::Time & ros_now,
  TimePoint received_at) noexcept
{
  const auto index = index_of(sensor);
  if (index >= channels_.size()) {
    return false;
  }
  auto & channel = channels_[index];
  const auto source_ns = stamp_nanoseconds(message.source_stamp);
  const auto now_ns = stamp_nanoseconds(ros_now);
  const bool source_absent = source_ns.has_value() && *source_ns == 0;
  const bool source_required = message.scan_valid ||
    message.state == Health::STATE_READY;
  const bool time_regressed = channel.last_observed_at.has_value() &&
    received_at < *channel.last_observed_at;
  const bool evaluation_time_regressed = last_evaluation_time_.has_value() &&
    received_at < *last_evaluation_time_;
  const bool revision_regressed = channel.latest.has_value() &&
    message.health_revision < channel.latest->health_revision;
  auto previous_source_ns = channel.latest.has_value() ?
    stamp_nanoseconds(channel.latest->source_stamp) : std::optional<std::int64_t>{};
  if (previous_source_ns.has_value() && *previous_source_ns == 0) {
    previous_source_ns.reset();
  }
  const bool source_regressed = previous_source_ns.has_value() &&
    source_ns.has_value() && *source_ns > 0 && *source_ns < *previous_source_ns;
  const bool counters_regressed = channel.latest.has_value() &&
    (message.datagrams_received < channel.latest->datagrams_received ||
    message.datagrams_rejected < channel.latest->datagrams_rejected ||
    message.scans_published < channel.latest->scans_published ||
    message.scan_revision < channel.latest->scan_revision);
  const bool conflicting_duplicate = channel.latest.has_value() &&
    message.health_revision == channel.latest->health_revision &&
    !same_health(message, *channel.latest);
  const bool identity_valid =
    message.sensor_name == channel.expected.name &&
    message.header.frame_id == channel.expected.frame_id &&
    message.frame_id == channel.expected.frame_id &&
    message.expected_source_ip == channel.expected.device_ip &&
    message.bound_destination_ip == channel.expected.destination_ip &&
    message.bound_destination_port == channel.expected.destination_port;
  if (!source_ns.has_value() || !now_ns.has_value() || *now_ns <= 0 ||
    (!source_absent && *source_ns > *now_ns) ||
    (source_required && source_absent) || time_regressed ||
    evaluation_time_regressed || revision_regressed || source_regressed ||
    counters_regressed || conflicting_duplicate || !identity_valid ||
    message.health_revision == 0U)
  {
    latch_fault(index);
    return false;
  }
  std::optional<std::chrono::nanoseconds> source_age;
  if (!source_absent) {
    source_age = std::chrono::nanoseconds(*now_ns - *source_ns);
    if (*source_age > received_at.time_since_epoch()) {
      latch_fault(index);
      return false;
    }
  }
  channel.latest = message;
  channel.received_at = received_at;
  if (source_absent) {
    // SYNCHRONIZING/COLLECTING在首个完整扫描前没有源时间戳。这是明确的
    // “继续PARK等待”状态，不是永久故障；READY或scan_valid仍必须带有效时间戳。
    channel.source_at.reset();
  } else {
    channel.source_at = received_at - *source_age;
  }
  channel.last_observed_at = received_at;
  if (message.fault_latched || message.state == Health::STATE_FAULT) {
    latch_fault(index);
  }
  return !channel.fault_latched;
}

OleiHealthDecision OleiHealthInbox::evaluate(TimePoint now) noexcept
{
  if (last_evaluation_time_.has_value() && now < *last_evaluation_time_) {
    for (std::size_t index = 0U; index < channels_.size(); ++index) {
      latch_fault(index);
    }
  }
  last_evaluation_time_ = now;

  OleiHealthDecision output;
  for (std::size_t index = 0U; index < channels_.size(); ++index) {
    const auto & channel = channels_[index];
    output.fault_latched = output.fault_latched || channel.fault_latched;
    if (channel.fault_latched || !channel.latest.has_value() ||
      !channel.received_at.has_value() || !channel.source_at.has_value() ||
      now < *channel.received_at || now < *channel.source_at ||
      now - *channel.received_at >= timeout_ || now - *channel.source_at >= timeout_)
    {
      continue;
    }
    const auto & message = *channel.latest;
    output.ready[index] = message.state == Health::STATE_READY &&
      message.reason == Health::REASON_NONE && message.socket_open &&
      message.source_identity_valid && message.scan_valid &&
      !message.fault_latched && message.scan_revision != 0U;
  }
  output.all_ready = all_true(output.ready) && !output.fault_latched;
  return output;
}

std::size_t OleiHealthInbox::index_of(SensorIndex sensor) noexcept
{
  return static_cast<std::size_t>(sensor);
}

bool OleiHealthInbox::same_health(
  const Health & left, const Health & right) noexcept
{
  return left.source_stamp == right.source_stamp &&
         left.sensor_name == right.sensor_name && left.frame_id == right.frame_id &&
         left.expected_source_ip == right.expected_source_ip &&
         left.bound_destination_ip == right.bound_destination_ip &&
         left.bound_destination_port == right.bound_destination_port &&
         left.state == right.state && left.reason == right.reason &&
         left.socket_open == right.socket_open &&
         left.source_identity_valid == right.source_identity_valid &&
         left.scan_valid == right.scan_valid &&
         left.fault_latched == right.fault_latched &&
         left.datagrams_received == right.datagrams_received &&
         left.datagrams_rejected == right.datagrams_rejected &&
         left.scans_published == right.scans_published &&
         left.scan_revision == right.scan_revision &&
         left.health_revision == right.health_revision &&
         left.detail == right.detail;
}

void OleiHealthInbox::latch_fault(std::size_t index) noexcept
{
  if (index < channels_.size()) {
    channels_[index].fault_latched = true;
  }
}

SafetyReadinessReport SafetyReadinessPublicationGate::compose(
  SafetyReadinessGateLevel gate_level,
  SafetyReadinessRuntimeState runtime_state,
  const SafetyReadinessEvidence & evidence,
  NearFieldGuard::TimePoint now,
  std::chrono::nanoseconds gate_publication_timeout) noexcept
{
  if (gate_publication_timeout <= std::chrono::nanoseconds::zero() ||
    (last_now_.has_value() && now < *last_now_))
  {
    fault_latched_ = true;
  }
  last_now_ = now;

  bool publication_fresh = evidence.last_gate_publication.has_value() &&
    now >= *evidence.last_gate_publication &&
    now - *evidence.last_gate_publication < gate_publication_timeout;
  if (evidence.last_gate_publication.has_value() &&
    now < *evidence.last_gate_publication)
  {
    fault_latched_ = true;
    publication_fresh = false;
  }
  const bool active = runtime_state == SafetyReadinessRuntimeState::kActive;

  SafetyReadinessReport next;
  next.gate_level = gate_level;
  next.runtime_state = runtime_state;
  next.hold_heartbeat_confirmed = active && publication_fresh && !fault_latched_;
  next.feedback_fresh = false;
  next.healthy = active && !fault_latched_ &&
    all_true(evidence.transformed_scan_fresh) &&
    all_true(evidence.receive_health_ready) &&
    evidence.swept_envelope_valid && evidence.safety_context_fresh &&
    evidence.safety_context_fault_free && evidence.stationary_feedback_fresh &&
    evidence.stationary_feedback_fault_free && evidence.gate_runtime_fault_free &&
    evidence.safety_gate_revision != 0U && publication_fresh;

  if (!previous_.has_value() || !same_semantics(next, *previous_)) {
    advance_revision();
  }
  next.evidence_revision = revision_;
  previous_ = next;
  return next;
}

void SafetyReadinessPublicationGate::latch_fault() noexcept
{
  fault_latched_ = true;
}

bool SafetyReadinessPublicationGate::same_semantics(
  const SafetyReadinessReport & left,
  const SafetyReadinessReport & right) noexcept
{
  return left.gate_level == right.gate_level &&
         left.runtime_state == right.runtime_state &&
         left.healthy == right.healthy &&
         left.hold_heartbeat_confirmed == right.hold_heartbeat_confirmed &&
         left.feedback_fresh == right.feedback_fresh;
}

void SafetyReadinessPublicationGate::advance_revision() noexcept
{
  if (revision_ == std::numeric_limits<std::uint64_t>::max()) {
    fault_latched_ = true;
    return;
  }
  ++revision_;
}

}  // namespace tjy_forklift_safety
