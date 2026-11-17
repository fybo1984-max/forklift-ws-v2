#include "tjy_forklift_safety/near_field_guard.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace tjy_forklift_safety
{
namespace
{

bool finite_nonnegative(double value) noexcept
{
  return std::isfinite(value) && value >= 0.0;
}

void validate_polygon(const std::vector<Point2> & polygon, const char * name)
{
  if (polygon.size() < 3U) {
    throw std::invalid_argument(std::string(name) + " must have at least three vertices");
  }
  for (const auto & point : polygon) {
    if (!std::isfinite(point.x_m) || !std::isfinite(point.y_m)) {
      throw std::invalid_argument(std::string(name) + " contains a non-finite vertex");
    }
  }
}

std::uint32_t stale_bit(std::size_t sensor_index) noexcept
{
  return 1U << sensor_index;
}

}  // namespace

NearFieldGuard::NearFieldGuard(NearFieldConfig config)
: config_(std::move(config))
{
  if (config_.source_timeout <= std::chrono::nanoseconds::zero()) {
    throw std::invalid_argument("source_timeout must be positive");
  }
  if (config_.resume_clear_duration < std::chrono::nanoseconds::zero()) {
    throw std::invalid_argument("resume_clear_duration cannot be negative");
  }
  if (!finite_nonnegative(config_.front_stop_m) ||
    !finite_nonnegative(config_.front_resume_m) ||
    !finite_nonnegative(config_.rear_stop_m) ||
    !finite_nonnegative(config_.rear_resume_m) ||
    !finite_nonnegative(config_.lateral_stop_m) ||
    !finite_nonnegative(config_.lateral_resume_m) ||
    !finite_nonnegative(config_.self_filter_margin_m))
  {
    throw std::invalid_argument("near-field distances must be finite and nonnegative");
  }
  if (config_.front_resume_m < config_.front_stop_m ||
    config_.rear_resume_m < config_.rear_stop_m ||
    config_.lateral_resume_m < config_.lateral_stop_m)
  {
    throw std::invalid_argument("resume envelopes must contain their stop envelopes");
  }
  for (const auto & name : config_.sensor_names) {
    if (name.empty()) {
      throw std::invalid_argument("all three OLEI sensor names are required");
    }
  }
  validate_polygon(config_.empty_footprint, "empty_footprint");
  validate_polygon(config_.loaded_footprint, "loaded_footprint");
  empty_bounds_ = bounds_of(config_.empty_footprint);
  loaded_bounds_ = bounds_of(config_.loaded_footprint);
}

bool NearFieldGuard::update_sensor(
  SensorIndex sensor, TimePoint stamp, std::vector<Point2> points_base)
{
  const auto index = static_cast<std::size_t>(sensor);
  if (index >= sensors_.size()) {
    return false;
  }

  auto & state = sensors_[index];
  const bool points_valid = std::all_of(
    points_base.begin(), points_base.end(), finite_point);
  const bool stamp_valid = !state.last_received_stamp.has_value() ||
    stamp >= *state.last_received_stamp;
  if (!points_valid || !stamp_valid) {
    // Retaining an older scan after malformed input could incorrectly grant a
    // permit. Invalidating the source makes failure visible as a stale hold.
    state.valid = false;
    state.points.clear();
    return false;
  }

  state.last_received_stamp = stamp;
  state.valid = true;
  state.stamp = stamp;
  state.points = std::move(points_base);
  return true;
}

bool NearFieldGuard::invalidate_sensor(SensorIndex sensor) noexcept
{
  const auto index = static_cast<std::size_t>(sensor);
  if (index >= sensors_.size()) {
    return false;
  }
  sensors_[index].valid = false;
  sensors_[index].points.clear();
  return true;
}

NearFieldDecision NearFieldGuard::evaluate(
  TimePoint now, TravelDirection direction, LoadState load_state)
{
  NearFieldDecision decision;
  std::uint32_t stale_mask = 0U;

  const bool time_regressed = last_evaluation_time_.has_value() && now < *last_evaluation_time_;
  last_evaluation_time_ = now;

  for (std::size_t index = 0U; index < sensors_.size(); ++index) {
    const auto & sensor = sensors_[index];
    const bool fresh = !time_regressed && sensor.valid && sensor.stamp <= now &&
      (now - sensor.stamp) <= config_.source_timeout;
    decision.sensor_fresh[index] = fresh;
    if (!fresh) {
      stale_mask |= stale_bit(index);
    }
  }

  const auto & footprint = load_state == LoadState::kLoaded ?
    config_.loaded_footprint : config_.empty_footprint;
  const auto & bounds = load_state == LoadState::kLoaded ? loaded_bounds_ : empty_bounds_;

  if (stale_mask != 0U) {
    // Missing sources cannot prove an obstacle has cleared. Preserve any
    // existing latch and restart its continuous-clear interval.
    clear_since_.reset();
  } else if (!obstacle_latched_) {
    const auto detected = obstacle_mask(
      footprint, bounds, direction, false, decision.retained_point_count);
    if (detected != 0U) {
      obstacle_latched_ = true;
      latched_obstacle_mask_ = detected;
    }
  } else {
    const auto detected = obstacle_mask(
      footprint, bounds, direction, true, decision.retained_point_count);
    if (detected != 0U) {
      latched_obstacle_mask_ = detected;
      clear_since_.reset();
    } else {
      if (!clear_since_.has_value()) {
        clear_since_ = now;
      }
      if ((now - *clear_since_) >= config_.resume_clear_duration) {
        obstacle_latched_ = false;
        latched_obstacle_mask_ = 0U;
        clear_since_.reset();
      }
    }
  }

  decision.hold_mask = stale_mask |
    (obstacle_latched_ ? latched_obstacle_mask_ : 0U);
  decision.hold_required = decision.hold_mask != 0U;
  decision.obstacle_clear_pending = obstacle_latched_ && clear_since_.has_value();
  update_revision(decision.hold_mask);
  decision.revision = revision_;
  return decision;
}

std::uint64_t NearFieldGuard::revision() const noexcept
{
  return revision_;
}

bool NearFieldGuard::finite_point(const Point2 & point) noexcept
{
  return std::isfinite(point.x_m) && std::isfinite(point.y_m);
}

bool NearFieldGuard::point_in_or_near_polygon(
  const Point2 & point, const std::vector<Point2> & polygon,
  double margin_m) noexcept
{
  bool inside = false;
  double minimum_squared_distance = std::numeric_limits<double>::infinity();

  for (std::size_t i = 0U, j = polygon.size() - 1U; i < polygon.size(); j = i++) {
    const auto & a = polygon[j];
    const auto & b = polygon[i];
    const double dx = b.x_m - a.x_m;
    const double dy = b.y_m - a.y_m;
    const double length_squared = dx * dx + dy * dy;
    double fraction = 0.0;
    if (length_squared > 0.0) {
      fraction = std::clamp(
        ((point.x_m - a.x_m) * dx + (point.y_m - a.y_m) * dy) / length_squared,
        0.0, 1.0);
    }
    const double nearest_x = a.x_m + fraction * dx;
    const double nearest_y = a.y_m + fraction * dy;
    const double distance_x = point.x_m - nearest_x;
    const double distance_y = point.y_m - nearest_y;
    minimum_squared_distance = std::min(
      minimum_squared_distance, distance_x * distance_x + distance_y * distance_y);

    const bool crosses = ((a.y_m > point.y_m) != (b.y_m > point.y_m)) &&
      (point.x_m <
      (b.x_m - a.x_m) * (point.y_m - a.y_m) / (b.y_m - a.y_m) + a.x_m);
    if (crosses) {
      inside = !inside;
    }
  }

  return inside || minimum_squared_distance <= margin_m * margin_m;
}

NearFieldGuard::Bounds NearFieldGuard::bounds_of(
  const std::vector<Point2> & polygon) noexcept
{
  Bounds bounds{polygon.front().x_m, polygon.front().x_m,
    polygon.front().y_m, polygon.front().y_m};
  for (const auto & point : polygon) {
    bounds.min_x = std::min(bounds.min_x, point.x_m);
    bounds.max_x = std::max(bounds.max_x, point.x_m);
    bounds.min_y = std::min(bounds.min_y, point.y_m);
    bounds.max_y = std::max(bounds.max_y, point.y_m);
  }
  return bounds;
}

std::uint32_t NearFieldGuard::obstacle_mask(
  const std::vector<Point2> & footprint, const Bounds & bounds,
  TravelDirection direction, bool use_resume_envelope,
  std::array<std::size_t, kOleiSensorCount> & retained_counts) const noexcept
{
  const double front_distance = use_resume_envelope ?
    config_.front_resume_m : config_.front_stop_m;
  const double rear_distance = use_resume_envelope ?
    config_.rear_resume_m : config_.rear_stop_m;
  const double lateral_distance = use_resume_envelope ?
    config_.lateral_resume_m : config_.lateral_stop_m;
  const bool guard_front = direction != TravelDirection::kReverse;
  const bool guard_rear = direction != TravelDirection::kForward;
  std::uint32_t mask = 0U;

  for (std::size_t index = 0U; index < sensors_.size(); ++index) {
    for (const auto & point : sensors_[index].points) {
      if (point_in_or_near_polygon(point, footprint, config_.self_filter_margin_m)) {
        continue;
      }
      ++retained_counts[index];

      const bool in_lateral_span =
        point.y_m >= bounds.min_y - lateral_distance &&
        point.y_m <= bounds.max_y + lateral_distance;
      const bool in_longitudinal_span =
        point.x_m >= bounds.min_x - (guard_rear ? rear_distance : 0.0) &&
        point.x_m <= bounds.max_x + (guard_front ? front_distance : 0.0);

      if (guard_front && in_lateral_span && point.x_m > bounds.max_x &&
        point.x_m <= bounds.max_x + front_distance)
      {
        mask |= kFrontObstacleHold;
      }
      if (guard_rear && in_lateral_span && point.x_m < bounds.min_x &&
        point.x_m >= bounds.min_x - rear_distance)
      {
        mask |= kRearObstacleHold;
      }
      if (in_longitudinal_span && point.y_m > bounds.max_y &&
        point.y_m <= bounds.max_y + lateral_distance)
      {
        mask |= kLeftObstacleHold;
      }
      if (in_longitudinal_span && point.y_m < bounds.min_y &&
        point.y_m >= bounds.min_y - lateral_distance)
      {
        mask |= kRightObstacleHold;
      }
    }
  }
  return mask;
}

void NearFieldGuard::update_revision(std::uint32_t hold_mask) noexcept
{
  if (!previous_hold_mask_.has_value() || *previous_hold_mask_ != hold_mask) {
    if (revision_ != std::numeric_limits<std::uint64_t>::max()) {
      ++revision_;
    }
    previous_hold_mask_ = hold_mask;
  }
}

}  // namespace tjy_forklift_safety
