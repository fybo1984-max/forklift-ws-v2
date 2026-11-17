#include "tjy_forklift_safety/olei_scan_adapter.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace tjy_forklift_safety
{
namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr std::int64_t kNanosecondsPerSecond = 1000000000LL;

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
  throw std::invalid_argument("OLEI sensor name is outside the reviewed three-sensor set");
}

std::int64_t stamp_nanoseconds(const builtin_interfaces::msg::Time & stamp)
{
  if (stamp.sec < 0 || stamp.nanosec >= static_cast<std::uint32_t>(kNanosecondsPerSecond)) {
    return -1;
  }
  return static_cast<std::int64_t>(stamp.sec) * kNanosecondsPerSecond +
         static_cast<std::int64_t>(stamp.nanosec);
}

std::chrono::nanoseconds positive_seconds(double seconds, const char * name)
{
  if (!std::isfinite(seconds) || seconds <= 0.0) {
    throw std::invalid_argument(std::string(name) + " must be positive finite seconds");
  }
  const auto duration = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(seconds));
  if (duration <= std::chrono::nanoseconds::zero()) {
    throw std::invalid_argument(std::string(name) + " is below clock resolution");
  }
  return duration;
}

std::vector<Point2> footprint_points(
  const std::vector<tjy_forklift_config::FootprintPoint> & footprint)
{
  std::vector<Point2> output;
  output.reserve(footprint.size());
  for (const auto & point : footprint) {
    output.push_back({point.x_m, point.y_m});
  }
  return output;
}

bool in_sector(
  double angle_deg, double range_m,
  const tjy_forklift_sensors::EchoSector & sector) noexcept
{
  return angle_deg >= sector.minimum_angle_deg &&
         angle_deg <= sector.maximum_angle_deg &&
         range_m >= sector.minimum_range_m &&
         range_m <= sector.maximum_range_m;
}

bool in_box(const Point2 & point, const tjy_forklift_sensors::EchoBox & box) noexcept
{
  return point.x_m >= box.minimum_x_m && point.x_m <= box.maximum_x_m &&
         point.y_m >= box.minimum_y_m && point.y_m <= box.maximum_y_m;
}

double normalized_degrees(double angle_rad) noexcept
{
  return std::atan2(std::sin(angle_rad), std::cos(angle_rad)) * 180.0 / kPi;
}

Point2 transform_to_base(
  double sensor_x_m, double sensor_y_m,
  const tjy_forklift_sensors::BaseExtrinsic & extrinsic) noexcept
{
  // ROS fixed-axis RPY is Rz(yaw)*Ry(pitch)*Rx(roll). LaserScan points have
  // z=0 in the sensor plane; retain the full calibrated roll/pitch influence.
  const double roll = extrinsic.rpy_rad[0];
  const double pitch = extrinsic.rpy_rad[1];
  const double yaw = extrinsic.rpy_rad[2];
  const double sr = std::sin(roll);
  const double cr = std::cos(roll);
  const double sp = std::sin(pitch);
  const double cp = std::cos(pitch);
  const double sy = std::sin(yaw);
  const double cy = std::cos(yaw);
  return {
    extrinsic.xyz_m[0] + cy * cp * sensor_x_m +
      (cy * sp * sr - sy * cr) * sensor_y_m,
    extrinsic.xyz_m[1] + sy * cp * sensor_x_m +
      (sy * sp * sr + cy * cr) * sensor_y_m};
}

bool valid_scan_geometry(const sensor_msgs::msg::LaserScan & scan) noexcept
{
  if (scan.ranges.empty() ||
    !std::isfinite(scan.angle_min) || !std::isfinite(scan.angle_max) ||
    !std::isfinite(scan.angle_increment) || !std::isfinite(scan.range_min) ||
    !std::isfinite(scan.range_max) || scan.range_min < 0.0F ||
    scan.range_max <= scan.range_min)
  {
    return false;
  }
  if (scan.ranges.size() > 1U && scan.angle_increment == 0.0F) {
    return false;
  }
  if (scan.ranges.size() > 1U &&
    ((scan.angle_max > scan.angle_min && scan.angle_increment < 0.0F) ||
    (scan.angle_max < scan.angle_min && scan.angle_increment > 0.0F)))
  {
    return false;
  }
  return true;
}

}  // namespace

OleiScanAdapter::OleiScanAdapter(
  const tjy_forklift_sensors::SensorConfiguration & sensors,
  const tjy_forklift_config::VehicleConfiguration & vehicle)
: guard_(make_guard_config(sensors, vehicle))
{
  if (sensors.olei_near_field.sensors.size() != kOleiSensorCount) {
    throw std::invalid_argument("exactly three OLEI sensors are required");
  }

  std::array<bool, kOleiSensorCount> assigned{};
  for (const auto & sensor : sensors.olei_near_field.sensors) {
    const auto index = index_of(sensor_index_from_name(sensor.name));
    if (index >= kOleiSensorCount || assigned[index]) {
      throw std::invalid_argument("OLEI names must map one-to-one to reviewed sensor roles");
    }
    assigned[index] = true;
    subscriptions_[index] = {
      static_cast<SensorIndex>(index), sensor.name, sensor.topic,
      sensor.frame_id, sensor.inverted};
    adapters_[index].frame_id = sensor.frame_id;
    adapters_[index].extrinsic = sensor.extrinsic;
    adapters_[index].fixed_echo_sectors = sensor.fixed_echo_sectors;
    adapters_[index].fixed_echo_boxes_base = sensor.fixed_echo_boxes_base;
  }
  if (!std::all_of(assigned.begin(), assigned.end(), [](bool value) {return value;})) {
    throw std::invalid_argument("all reviewed OLEI sensor roles must be assigned");
  }
}

const std::array<OleiSubscriptionSpec, kOleiSensorCount> &
OleiScanAdapter::subscriptions() const noexcept
{
  return subscriptions_;
}

ScanUpdateResult OleiScanAdapter::update(
  SensorIndex sensor, const sensor_msgs::msg::LaserScan & scan,
  const builtin_interfaces::msg::Time & ros_now, TimePoint received_at,
  const std::optional<TargetPalletExclusion> & target_exclusion)
{
  ScanUpdateResult result;
  result.input_ray_count = scan.ranges.size();
  const auto index = index_of(sensor);
  if (index >= adapters_.size()) {
    result.reason = ScanRejectReason::kSensorIndex;
    return result;
  }

  auto reject = [this, sensor, &result](ScanRejectReason reason) {
    guard_.invalidate_sensor(sensor);
    result.reason = reason;
    return result;
  };
  auto & adapter = adapters_[index];
  if (scan.header.frame_id != adapter.frame_id) {
    return reject(ScanRejectReason::kFrameMismatch);
  }

  const auto source_stamp_ns = stamp_nanoseconds(scan.header.stamp);
  const auto now_ns = stamp_nanoseconds(ros_now);
  if (source_stamp_ns <= 0 || now_ns <= 0) {
    return reject(ScanRejectReason::kInvalidSourceStamp);
  }
  if (adapter.last_source_stamp_ns.has_value() &&
    source_stamp_ns <= *adapter.last_source_stamp_ns)
  {
    return reject(ScanRejectReason::kSourceStampRegressed);
  }
  // Record a well-formed source stamp even when later geometry is rejected;
  // replaying the same malformed message must not become a fresh observation.
  adapter.last_source_stamp_ns = source_stamp_ns;
  if (source_stamp_ns > now_ns) {
    return reject(ScanRejectReason::kSourceStampInFuture);
  }
  if (!valid_scan_geometry(scan)) {
    return reject(ScanRejectReason::kInvalidScanGeometry);
  }

  const auto age = std::chrono::nanoseconds(now_ns - source_stamp_ns);
  if (age > received_at.time_since_epoch()) {
    return reject(ScanRejectReason::kClockMappingFailed);
  }
  const auto steady_source_stamp = received_at - age;

  std::vector<Point2> points;
  points.reserve(scan.ranges.size());
  for (std::size_t ray = 0U; ray < scan.ranges.size(); ++ray) {
    const double range_m = static_cast<double>(scan.ranges[ray]);
    if (!std::isfinite(range_m) ||
      range_m < static_cast<double>(scan.range_min) ||
      range_m > static_cast<double>(scan.range_max))
    {
      continue;
    }
    ++result.finite_in_range_count;

    // LaserScan angles are canonical after the OLEI driver's configured range
    // reversal. Applying sensors.yaml "inverted" here would mirror them twice.
    const double angle_rad = static_cast<double>(scan.angle_min) +
      static_cast<double>(ray) * static_cast<double>(scan.angle_increment);
    const double angle_deg = normalized_degrees(angle_rad);
    if (std::any_of(
        adapter.fixed_echo_sectors.begin(), adapter.fixed_echo_sectors.end(),
        [angle_deg, range_m](const auto & sector) {
          return in_sector(angle_deg, range_m, sector);
        }))
    {
      ++result.fixed_echo_filtered_count;
      continue;
    }

    const auto point = transform_to_base(
      range_m * std::cos(angle_rad), range_m * std::sin(angle_rad),
      adapter.extrinsic);
    if (std::any_of(
        adapter.fixed_echo_boxes_base.begin(), adapter.fixed_echo_boxes_base.end(),
        [&point](const auto & box) {return in_box(point, box);}))
    {
      ++result.fixed_echo_filtered_count;
      continue;
    }
    if (target_exclusion.has_value() && target_exclusion->contains(point)) {
      ++result.target_pallet_filtered_count;
      continue;
    }
    points.push_back(point);
  }

  result.output_point_count = points.size();
  if (!guard_.update_sensor(sensor, steady_source_stamp, std::move(points))) {
    return reject(ScanRejectReason::kClockMappingFailed);
  }
  result.accepted = true;
  result.reason = ScanRejectReason::kNone;
  return result;
}

NearFieldSafetyGateContribution OleiScanAdapter::evaluate(
  TimePoint now, TravelDirection direction, LoadState load_state)
{
  const auto decision = guard_.evaluate(now, direction, load_state);
  return {
    !decision.hold_required,
    decision.hold_mask,
    decision.revision,
    decision.sensor_fresh,
    decision.retained_point_count,
    decision.obstacle_clear_pending};
}

std::size_t OleiScanAdapter::index_of(SensorIndex sensor) noexcept
{
  return static_cast<std::size_t>(sensor);
}

NearFieldConfig OleiScanAdapter::make_guard_config(
  const tjy_forklift_sensors::SensorConfiguration & sensors,
  const tjy_forklift_config::VehicleConfiguration & vehicle)
{
  const auto & near = sensors.olei_near_field;
  if (near.role != "near_field_safety_only" || near.localization_source ||
    near.global_planning_source)
  {
    throw std::invalid_argument("OLEI role must remain near-field safety only");
  }
  if (vehicle.base_frame != "base_footprint") {
    throw std::invalid_argument("near-field points require the reviewed base_footprint frame");
  }
  if (near.vehicle_self_filter_margin_m != vehicle.geometry.self_filter_margin_m) {
    throw std::invalid_argument("vehicle.yaml and sensors.yaml self-filter margins disagree");
  }

  NearFieldConfig output;
  output.source_timeout = positive_seconds(near.source_timeout_s, "OLEI source timeout");
  output.resume_clear_duration = positive_seconds(
    near.resume_clear_duration_s, "OLEI resume clear duration");
  output.front_stop_m = near.stop_distance_m;
  output.front_resume_m = near.resume_distance_m;
  output.rear_stop_m = near.stop_distance_m;
  output.rear_resume_m = near.resume_distance_m;
  output.lateral_stop_m = near.lateral_stop_distance_m;
  output.lateral_resume_m = near.lateral_resume_distance_m;
  output.self_filter_margin_m = near.vehicle_self_filter_margin_m;
  output.empty_footprint = footprint_points(vehicle.geometry.empty_footprint);
  output.loaded_footprint = footprint_points(
    vehicle.geometry.loaded_standard_pallet_footprint);
  for (const auto & sensor : near.sensors) {
    const auto index = index_of(sensor_index_from_name(sensor.name));
    if (!output.sensor_names[index].empty()) {
      throw std::invalid_argument("duplicate OLEI sensor role");
    }
    output.sensor_names[index] = sensor.name;
  }
  return output;
}

}  // namespace tjy_forklift_safety
