#include "tjy_forklift_sensors/d435i_precision_observation_adapter.hpp"

#include <builtin_interfaces/msg/time.hpp>

#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace tjy_forklift_sensors
{
namespace
{

using Duration = std::chrono::steady_clock::duration;

Duration seconds(double value)
{
  if (!std::isfinite(value) || value <= 0.0) {
    throw std::invalid_argument("D435i precision observation timeout must be positive and finite");
  }
  return std::chrono::duration_cast<Duration>(std::chrono::duration<double>(value));
}

std::int64_t source_stamp_ns(const builtin_interfaces::msg::Time & stamp) noexcept
{
  if (stamp.sec < 0 || stamp.nanosec >= 1000000000U) {
    return 0;
  }
  constexpr std::int64_t kNanosPerSecond = 1000000000LL;
  return static_cast<std::int64_t>(stamp.sec) * kNanosPerSecond +
         static_cast<std::int64_t>(stamp.nanosec);
}

bool finite_geometry(
  const tjy_forklift_interfaces::msg::PalletFaceObservation & input) noexcept
{
  constexpr double kPi = 3.14159265358979323846;
  return std::isfinite(input.longitudinal_m) && std::isfinite(input.lateral_m) &&
         std::isfinite(input.yaw_rad) && std::abs(input.yaw_rad) <= kPi;
}

double normalize_angle(double angle) noexcept
{
  constexpr double kPi = 3.14159265358979323846;
  constexpr double kTwoPi = 2.0 * kPi;
  while (angle > kPi) {
    angle -= kTwoPi;
  }
  while (angle < -kPi) {
    angle += kTwoPi;
  }
  return angle;
}

}  // namespace

D435iPrecisionAdapterConfig make_d435i_precision_adapter_config(
  const SensorConfiguration & sensors)
{
  const auto & precision = sensors.d435i.precision_observation;
  const bool complete_target = precision.desired_face_longitudinal_m.has_value() &&
    precision.desired_face_lateral_m.has_value() &&
    precision.desired_face_yaw_rad.has_value();
  if (precision.target_admitted && !complete_target) {
    throw std::invalid_argument(
            "admitted D435i desired face is missing one or more reviewed values");
  }
  std::optional<D435iDesiredFaceTarget> target;
  if (complete_target) {
    target = D435iDesiredFaceTarget{
      *precision.desired_face_longitudinal_m,
      *precision.desired_face_lateral_m,
      *precision.desired_face_yaw_rad};
  }
  return {
    sensors.d435i.production_pipeline.enabled &&
      sensors.d435i.precision_docking_enabled &&
      precision.target_admitted &&
      sensors.d435i.extrinsic_status == "field_revalidated_for_precision_use" &&
      precision.evidence_status == "field_accepted",
    precision.expected_frame_id,
    seconds(precision.source_timeout_s),
    target};
}

D435iPrecisionObservationAdapter::D435iPrecisionObservationAdapter(
  D435iPrecisionAdapterConfig config)
: config_(std::move(config))
{
  if (config_.expected_frame_id.empty() || config_.expected_frame_id.front() == '/' ||
    config_.source_timeout <= Duration::zero() ||
    (config_.enabled && !config_.desired_face.has_value()))
  {
    throw std::invalid_argument("D435i precision adapter configuration is invalid");
  }
  if (config_.desired_face.has_value() &&
    (!std::isfinite(config_.desired_face->longitudinal_m) ||
    !std::isfinite(config_.desired_face->lateral_m) ||
    !std::isfinite(config_.desired_face->yaw_rad) ||
    std::abs(config_.desired_face->yaw_rad) > 3.14159265358979323846))
  {
    throw std::invalid_argument("D435i desired pallet-face target is invalid");
  }
  snapshot_.state = config_.enabled ?
    PrecisionObservationState::kInactive : PrecisionObservationState::kDisabled;
  snapshot_.message.header.frame_id = config_.expected_frame_id;
  snapshot_.message.valid = false;
  snapshot_.message.status_detail = config_.enabled ? "lifecycle inactive" :
    "precision observation disabled pending production pipeline and extrinsic acceptance";
}

void D435iPrecisionObservationAdapter::set_lifecycle_active(
  bool active, TimePoint now) noexcept
{
  if (!advance_clock(now)) {
    return;
  }
  if (snapshot_.state == PrecisionObservationState::kFault) {
    return;
  }
  lifecycle_active_ = active && config_.enabled;
  received_ = false;
  if (!config_.enabled) {
    publish_invalid(
      PrecisionObservationState::kDisabled,
      "precision observation disabled pending production pipeline and extrinsic acceptance");
  } else if (!active) {
    publish_invalid(PrecisionObservationState::kInactive, "lifecycle inactive");
  } else if (snapshot_.state != PrecisionObservationState::kFault) {
    publish_invalid(
      PrecisionObservationState::kAwaitingObservation,
      "awaiting a new precision geometry sample after activation");
  }
}

bool D435iPrecisionObservationAdapter::observe(
  const tjy_forklift_interfaces::msg::PalletFaceObservation & input,
  TimePoint received_at) noexcept
{
  if (!lifecycle_active_ || snapshot_.state == PrecisionObservationState::kFault ||
    !advance_clock(received_at))
  {
    return false;
  }
  const auto stamp_ns = source_stamp_ns(input.header.stamp);
  if (input.header.frame_id != config_.expected_frame_id) {
    publish_invalid(PrecisionObservationState::kFault, "precision observation frame mismatch");
    return false;
  }
  if (stamp_ns <= 0 || stamp_ns <= last_source_stamp_ns_) {
    publish_invalid(PrecisionObservationState::kFault, "pallet-face source stamp did not advance");
    return false;
  }
  if (input.observation_revision == 0U ||
    input.observation_revision <= last_source_revision_)
  {
    publish_invalid(PrecisionObservationState::kFault, "pallet-face source revision did not advance");
    return false;
  }

  last_source_stamp_ns_ = stamp_ns;
  last_source_revision_ = input.observation_revision;
  last_received_at_ = received_at;
  received_ = true;
  if (!input.valid) {
    publish_invalid(
      PrecisionObservationState::kSourceUnavailable,
      input.status_detail.empty() ? "pallet-face detector reported invalid geometry" :
      input.status_detail.c_str());
    return false;
  }
  if (!finite_geometry(input)) {
    publish_invalid(
      PrecisionObservationState::kFault,
      "pallet-face geometry is non-finite or yaw is not normalized");
    return false;
  }
  if (!config_.desired_face.has_value()) {
    publish_invalid(PrecisionObservationState::kFault, "desired pallet-face target is unavailable");
    return false;
  }
  snapshot_.state = PrecisionObservationState::kFresh;
  snapshot_.message.header = input.header;
  snapshot_.message.longitudinal_error_m =
    input.longitudinal_m - config_.desired_face->longitudinal_m;
  snapshot_.message.lateral_error_m =
    input.lateral_m - config_.desired_face->lateral_m;
  snapshot_.message.heading_error_rad = normalize_angle(
    input.yaw_rad - config_.desired_face->yaw_rad);
  snapshot_.message.valid = true;
  snapshot_.message.status_detail = "fresh";
  advance_revision();
  return snapshot_.state == PrecisionObservationState::kFresh;
}

PrecisionObservationSnapshot D435iPrecisionObservationAdapter::tick(TimePoint now) noexcept
{
  if (!advance_clock(now)) {
    return snapshot_;
  }
  if (lifecycle_active_ && snapshot_.state == PrecisionObservationState::kFresh && received_ &&
    now - last_received_at_ >= config_.source_timeout)
  {
    received_ = false;
    publish_invalid(
      PrecisionObservationState::kStale,
      "precision observation steady-clock freshness lease expired");
  }
  return snapshot_;
}

PrecisionObservationSnapshot D435iPrecisionObservationAdapter::snapshot() const
{
  return snapshot_;
}

bool D435iPrecisionObservationAdapter::advance_clock(TimePoint now) noexcept
{
  if (clock_observed_ && now < last_clock_observation_) {
    lifecycle_active_ = false;
    received_ = false;
    publish_invalid(PrecisionObservationState::kFault, "steady clock regressed");
    return false;
  }
  last_clock_observation_ = now;
  clock_observed_ = true;
  return true;
}

void D435iPrecisionObservationAdapter::publish_invalid(
  PrecisionObservationState state, const char * detail) noexcept
{
  snapshot_.state = state;
  snapshot_.message.header.frame_id = config_.expected_frame_id;
  snapshot_.message.header.stamp.sec = 0;
  snapshot_.message.header.stamp.nanosec = 0U;
  snapshot_.message.longitudinal_error_m = 0.0;
  snapshot_.message.lateral_error_m = 0.0;
  snapshot_.message.heading_error_rad = 0.0;
  snapshot_.message.valid = false;
  snapshot_.message.status_detail = detail;
  advance_revision();
}

void D435iPrecisionObservationAdapter::advance_revision() noexcept
{
  if (snapshot_.message.observation_revision == std::numeric_limits<std::uint64_t>::max()) {
    snapshot_.state = PrecisionObservationState::kFault;
    snapshot_.message.valid = false;
    snapshot_.message.status_detail = "precision observation revision exhausted";
    return;
  }
  ++snapshot_.message.observation_revision;
}

const char * precision_observation_state_name(PrecisionObservationState state) noexcept
{
  switch (state) {
    case PrecisionObservationState::kDisabled: return "disabled";
    case PrecisionObservationState::kInactive: return "inactive";
    case PrecisionObservationState::kAwaitingObservation: return "awaiting_observation";
    case PrecisionObservationState::kFresh: return "fresh";
    case PrecisionObservationState::kSourceUnavailable: return "source_unavailable";
    case PrecisionObservationState::kStale: return "stale";
    case PrecisionObservationState::kFault: return "fault";
  }
  return "unknown";
}

}  // namespace tjy_forklift_sensors
