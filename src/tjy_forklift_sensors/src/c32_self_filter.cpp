#include "tjy_forklift_sensors/c32_self_filter.hpp"

#include <sensor_msgs/msg/point_field.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <optional>
#include <stdexcept>
#include <utility>

namespace tjy_forklift_sensors
{
namespace
{

using OffsetArray = std::array<std::uint32_t, 3>;

bool finite_footprint(
  const std::vector<tjy_forklift_config::FootprintPoint> & footprint)
{
  if (footprint.size() < 3U) {
    return false;
  }
  double twice_area = 0.0;
  for (std::size_t index = 0U; index < footprint.size(); ++index) {
    const auto & current = footprint[index];
    const auto & next = footprint[(index + 1U) % footprint.size()];
    if (!std::isfinite(current.x_m) || !std::isfinite(current.y_m)) {
      return false;
    }
    twice_area += current.x_m * next.y_m - next.x_m * current.y_m;
  }
  return std::isfinite(twice_area) && std::abs(twice_area) > 1.0e-12;
}

bool finite_config(const C32SelfFilterConfig & config)
{
  constexpr double kPi = 3.14159265358979323846;
  if (config.source_frame_id.empty() || config.base_frame_id.empty() ||
    config.mission_load_state_topic.empty() || config.margin_m < 0.0 ||
    !std::isfinite(config.margin_m) ||
    config.load_state_timeout <= std::chrono::nanoseconds::zero())
  {
    return false;
  }
  if (!std::all_of(
      config.c32_to_base.xyz_m.begin(), config.c32_to_base.xyz_m.end(),
      [](double value) {return std::isfinite(value);}) ||
    !std::all_of(
      config.c32_to_base.rpy_rad.begin(), config.c32_to_base.rpy_rad.end(),
      [kPi](double value) {return std::isfinite(value) && std::abs(value) <= kPi;}) ||
    !finite_footprint(config.empty_footprint) ||
    !finite_footprint(config.loaded_footprint))
  {
    return false;
  }
  return true;
}

bool point_in_or_near_polygon(
  double x_m, double y_m,
  const std::vector<tjy_forklift_config::FootprintPoint> & polygon,
  double margin_m) noexcept
{
  bool inside = false;
  double minimum_squared_distance = std::numeric_limits<double>::infinity();
  for (std::size_t index = 0U, previous = polygon.size() - 1U;
    index < polygon.size(); previous = index++)
  {
    const auto & a = polygon[previous];
    const auto & b = polygon[index];
    const double dx = b.x_m - a.x_m;
    const double dy = b.y_m - a.y_m;
    const double length_squared = dx * dx + dy * dy;
    double fraction = 0.0;
    if (length_squared > 0.0) {
      fraction = std::clamp(
        ((x_m - a.x_m) * dx + (y_m - a.y_m) * dy) / length_squared,
        0.0, 1.0);
    }
    const double nearest_x = a.x_m + fraction * dx;
    const double nearest_y = a.y_m + fraction * dy;
    const double distance_x = x_m - nearest_x;
    const double distance_y = y_m - nearest_y;
    minimum_squared_distance = std::min(
      minimum_squared_distance,
      distance_x * distance_x + distance_y * distance_y);

    const bool crosses = ((a.y_m > y_m) != (b.y_m > y_m)) &&
      (x_m < (b.x_m - a.x_m) * (y_m - a.y_m) /
      (b.y_m - a.y_m) + a.x_m);
    if (crosses) {
      inside = !inside;
    }
  }
  return inside || minimum_squared_distance <= margin_m * margin_m;
}

std::optional<OffsetArray> xyz_offsets(const sensor_msgs::msg::PointCloud2 & cloud)
{
  std::array<std::optional<std::uint32_t>, 3> offsets;
  const std::array<std::string, 3> names{"x", "y", "z"};
  for (const auto & field : cloud.fields) {
    const auto match = std::find(names.begin(), names.end(), field.name);
    if (match == names.end()) {
      continue;
    }
    const auto index = static_cast<std::size_t>(std::distance(names.begin(), match));
    if (offsets[index].has_value() ||
      field.datatype != sensor_msgs::msg::PointField::FLOAT32 || field.count != 1U ||
      field.offset > cloud.point_step || cloud.point_step - field.offset < sizeof(float))
    {
      return std::nullopt;
    }
    offsets[index] = field.offset;
  }
  if (!offsets[0] || !offsets[1] || !offsets[2]) {
    return std::nullopt;
  }
  OffsetArray result{*offsets[0], *offsets[1], *offsets[2]};
  for (std::size_t first = 0; first < result.size(); ++first) {
    for (std::size_t second = first + 1U; second < result.size(); ++second) {
      const auto a = result[first];
      const auto b = result[second];
      if (!(a + sizeof(float) <= b || b + sizeof(float) <= a)) {
        return std::nullopt;
      }
    }
  }
  return result;
}

bool valid_dimensions(const sensor_msgs::msg::PointCloud2 & cloud)
{
  if (cloud.height == 0U || cloud.point_step == 0U ||
    cloud.width > std::numeric_limits<std::size_t>::max() / cloud.point_step)
  {
    return false;
  }
  if (cloud.width == 0U) {
    return cloud.row_step == 0U && cloud.data.empty();
  }
  const auto minimum_row_step =
    static_cast<std::size_t>(cloud.width) * cloud.point_step;
  if (cloud.row_step < minimum_row_step ||
    cloud.height > std::numeric_limits<std::size_t>::max() / cloud.row_step)
  {
    return false;
  }
  const auto expected_size = static_cast<std::size_t>(cloud.height) * cloud.row_step;
  return cloud.data.size() == expected_size;
}

float read_float(
  const sensor_msgs::msg::PointCloud2 & cloud,
  std::size_t point_start,
  std::uint32_t offset)
{
  float value = 0.0F;
  std::memcpy(&value, cloud.data.data() + point_start + offset, sizeof(value));
  return value;
}

}  // namespace

C32SelfFilterConfig make_c32_self_filter_config(
  const SensorConfiguration & sensors,
  const tjy_forklift_config::VehicleConfiguration & vehicle)
{
  return C32SelfFilterConfig{
    sensors.c32.frame_id,
    vehicle.base_frame,
    vehicle.can.owner_ros.mission_load_state_topic,
    sensors.c32.extrinsic,
    vehicle.geometry.empty_footprint,
    vehicle.geometry.loaded_standard_pallet_footprint,
    vehicle.geometry.self_filter_margin_m,
    std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(vehicle.can.intent_timeout_s))};
}

C32MissionLoadInbox::C32MissionLoadInbox(
  std::string expected_frame_id, std::chrono::nanoseconds timeout)
: expected_frame_id_(std::move(expected_frame_id)), timeout_(timeout)
{
  if (expected_frame_id_.empty() || timeout_ <= std::chrono::nanoseconds::zero()) {
    throw std::invalid_argument("C32 mission-load inbox requires frame and positive timeout");
  }
}

void C32MissionLoadInbox::clear_authority() noexcept
{
  received_at_.reset();
}

bool C32MissionLoadInbox::observe(
  const tjy_forklift_interfaces::msg::MissionLoadState & message,
  TimePoint received_at) noexcept
{
  if (last_time_.has_value() && received_at < *last_time_) {
    if (latest_.has_value()) {
      blocked_epoch_ = latest_->task_epoch;
    }
    clear_authority();
    return false;
  }
  last_time_ = received_at;
  if (message.header.frame_id != expected_frame_id_ || message.task_epoch == 0U) {
    clear_authority();
    return false;
  }
  if (blocked_epoch_.has_value()) {
    if (message.task_epoch <= *blocked_epoch_) {
      clear_authority();
      return false;
    }
    blocked_epoch_.reset();
  }
  if (latest_.has_value()) {
    const bool epoch_regressed = message.task_epoch < latest_->task_epoch;
    const bool revision_regressed = message.task_epoch == latest_->task_epoch &&
      message.mission_revision < latest_->mission_revision;
    const bool conflicting_duplicate = message.task_epoch == latest_->task_epoch &&
      message.mission_revision == latest_->mission_revision &&
      message.load_state != latest_->load_state;
    if (epoch_regressed || revision_regressed || conflicting_duplicate) {
      blocked_epoch_ = latest_->task_epoch;
      clear_authority();
      return false;
    }
  }
  const bool valid_load =
    message.load_state == tjy_forklift_interfaces::msg::MissionLoadState::LOAD_EMPTY ||
    message.load_state == tjy_forklift_interfaces::msg::MissionLoadState::LOAD_LOADED;
  if (!valid_load) {
    // UNKNOWN仍推进高水位，避免同epoch旧的LOADED心跳倒退后重新扩大过滤区。
    latest_ = message;
    clear_authority();
    return false;
  }
  latest_ = message;
  received_at_ = received_at;
  return true;
}

C32LoadProfileDecision C32MissionLoadInbox::evaluate(TimePoint now) noexcept
{
  if (last_time_.has_value() && now < *last_time_) {
    if (latest_.has_value()) {
      blocked_epoch_ = latest_->task_epoch;
    }
    clear_authority();
    return {};
  }
  last_time_ = now;
  if (!latest_.has_value() || !received_at_.has_value() || now < *received_at_ ||
    now - *received_at_ >= timeout_)
  {
    return {};
  }
  return {
    latest_->load_state == tjy_forklift_interfaces::msg::MissionLoadState::LOAD_LOADED ?
    C32LoadProfile::kAuthoritativeLoaded : C32LoadProfile::kAuthoritativeEmpty};
}

C32SelfFilterResult filter_c32_vehicle_returns(
  const sensor_msgs::msg::PointCloud2 & input,
  const C32SelfFilterConfig & config,
  C32LoadProfile load_profile)
{
  C32SelfFilterResult result;
  if (!finite_config(config)) {
    result.status = C32SelfFilterStatus::kInvalidConfiguration;
    return result;
  }
  if (input.header.frame_id != config.source_frame_id) {
    result.status = C32SelfFilterStatus::kFrameMismatch;
    return result;
  }
  if (input.is_bigendian) {
    result.status = C32SelfFilterStatus::kUnsupportedEndianness;
    return result;
  }
  if (!valid_dimensions(input)) {
    result.status = C32SelfFilterStatus::kMalformedLayout;
    return result;
  }
  const auto offsets = xyz_offsets(input);
  if (!offsets) {
    result.status = C32SelfFilterStatus::kMalformedLayout;
    return result;
  }

  tf2::Quaternion rotation_quaternion;
  rotation_quaternion.setRPY(
    config.c32_to_base.rpy_rad[0], config.c32_to_base.rpy_rad[1],
    config.c32_to_base.rpy_rad[2]);
  const tf2::Matrix3x3 rotation(rotation_quaternion);
  const tf2::Vector3 translation(
    config.c32_to_base.xyz_m[0], config.c32_to_base.xyz_m[1],
    config.c32_to_base.xyz_m[2]);
  const auto & footprint = load_profile == C32LoadProfile::kAuthoritativeLoaded ?
    config.loaded_footprint : config.empty_footprint;

  result.cloud.header = input.header;
  result.cloud.height = 1U;
  result.cloud.fields = input.fields;
  result.cloud.is_bigendian = false;
  result.cloud.point_step = input.point_step;
  result.cloud.is_dense = input.is_dense;
  result.cloud.data.reserve(input.data.size());

  std::size_t retained_points = 0U;
  for (std::uint32_t row = 0U; row < input.height; ++row) {
    const auto row_start = static_cast<std::size_t>(row) * input.row_step;
    for (std::uint32_t column = 0U; column < input.width; ++column) {
      const auto point_start = row_start + static_cast<std::size_t>(column) * input.point_step;
      const float x = read_float(input, point_start, (*offsets)[0]);
      const float y = read_float(input, point_start, (*offsets)[1]);
      const float z = read_float(input, point_start, (*offsets)[2]);
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
        result.cloud = sensor_msgs::msg::PointCloud2();
        result.removed_points = 0U;
        result.status = C32SelfFilterStatus::kNonFiniteCoordinate;
        return result;
      }
      const tf2::Vector3 point_in_base =
        rotation * tf2::Vector3(x, y, z) + translation;
      const bool inside_vehicle_column = point_in_or_near_polygon(
        point_in_base.x(), point_in_base.y(), footprint, config.margin_m);
      if (inside_vehicle_column) {
        ++result.removed_points;
        continue;
      }
      if (retained_points == std::numeric_limits<std::uint32_t>::max()) {
        result.cloud = sensor_msgs::msg::PointCloud2();
        result.removed_points = 0U;
        result.status = C32SelfFilterStatus::kMalformedLayout;
        return result;
      }
      const auto first = input.data.begin() + static_cast<std::ptrdiff_t>(point_start);
      result.cloud.data.insert(result.cloud.data.end(), first, first + input.point_step);
      ++retained_points;
    }
  }
  if (retained_points >
    std::numeric_limits<std::uint32_t>::max() / result.cloud.point_step)
  {
    result.cloud = sensor_msgs::msg::PointCloud2();
    result.removed_points = 0U;
    result.status = C32SelfFilterStatus::kMalformedLayout;
    return result;
  }
  result.cloud.width = static_cast<std::uint32_t>(retained_points);
  result.cloud.row_step = result.cloud.width * result.cloud.point_step;
  result.status = C32SelfFilterStatus::kAccepted;
  return result;
}

C32SelfFilterResult filter_c32_scan_ground_returns(
  const sensor_msgs::msg::PointCloud2 & input,
  const C32SelfFilterConfig & vehicle_config,
  const ScanGroundFilterConfig & ground_config)
{
  C32SelfFilterResult result;
  if (!finite_config(vehicle_config)) {
    result.status = C32SelfFilterStatus::kInvalidConfiguration;
    return result;
  }
  if (input.header.frame_id != vehicle_config.source_frame_id) {
    result.status = C32SelfFilterStatus::kFrameMismatch;
    return result;
  }
  if (input.is_bigendian) {
    result.status = C32SelfFilterStatus::kUnsupportedEndianness;
    return result;
  }
  const auto offsets = xyz_offsets(input);
  if (!valid_dimensions(input) || !offsets) {
    result.status = C32SelfFilterStatus::kMalformedLayout;
    return result;
  }

  tf2::Quaternion quaternion;
  quaternion.setRPY(
    vehicle_config.c32_to_base.rpy_rad[0], vehicle_config.c32_to_base.rpy_rad[1],
    vehicle_config.c32_to_base.rpy_rad[2]);
  const tf2::Matrix3x3 rotation(quaternion);
  const tf2::Vector3 translation(
    vehicle_config.c32_to_base.xyz_m[0], vehicle_config.c32_to_base.xyz_m[1],
    vehicle_config.c32_to_base.xyz_m[2]);
  std::vector<GroundPoint> base_points;
  std::vector<GroundPoint> candidates;
  base_points.reserve(static_cast<std::size_t>(input.height) * input.width);
  for (std::uint32_t row = 0U; row < input.height; ++row) {
    const auto row_start = static_cast<std::size_t>(row) * input.row_step;
    for (std::uint32_t column = 0U; column < input.width; ++column) {
      const auto start = row_start + static_cast<std::size_t>(column) * input.point_step;
      const double x = read_float(input, start, (*offsets)[0]);
      const double y = read_float(input, start, (*offsets)[1]);
      const double z = read_float(input, start, (*offsets)[2]);
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
        result.status = C32SelfFilterStatus::kNonFiniteCoordinate;
        return result;
      }
      const auto base = rotation * tf2::Vector3(x, y, z) + translation;
      base_points.push_back({base.x(), base.y(), base.z()});
      const double range = std::hypot(x, y);
      if (range >= ground_config.candidate_min_range_m &&
        range <= ground_config.candidate_max_range_m &&
        std::abs(base.z()) <= ground_config.candidate_height_limit_m)
      {
        candidates.push_back(base_points.back());
      }
    }
  }

  result.cloud = input;
  result.status = C32SelfFilterStatus::kAccepted;
  if (!ground_config.enabled) {return result;}
  result.ground_plane = fit_scan_ground_plane(std::move(candidates), ground_config);
  if (!result.ground_plane) {return result;}

  result.cloud.data.clear();
  std::size_t index = 0U;
  for (std::uint32_t row = 0U; row < input.height; ++row) {
    const auto row_start = static_cast<std::size_t>(row) * input.row_step;
    for (std::uint32_t column = 0U; column < input.width; ++column, ++index) {
      if (std::abs(scan_ground_residual(base_points[index], *result.ground_plane)) <=
        ground_config.removal_distance_m)
      {
        ++result.removed_points;
        continue;
      }
      const auto start = row_start + static_cast<std::size_t>(column) * input.point_step;
      const auto first = input.data.begin() + static_cast<std::ptrdiff_t>(start);
      result.cloud.data.insert(result.cloud.data.end(), first, first + input.point_step);
    }
  }
  result.cloud.height = 1U;
  if (result.cloud.data.size() > std::numeric_limits<std::uint32_t>::max()) {
    result.cloud = sensor_msgs::msg::PointCloud2();
    result.status = C32SelfFilterStatus::kMalformedLayout;
    return result;
  }
  result.cloud.width = static_cast<std::uint32_t>(result.cloud.data.size() / input.point_step);
  result.cloud.row_step = result.cloud.width * input.point_step;
  return result;
}

const char * c32_self_filter_status_name(C32SelfFilterStatus status) noexcept
{
  switch (status) {
    case C32SelfFilterStatus::kAccepted:
      return "accepted";
    case C32SelfFilterStatus::kInvalidConfiguration:
      return "invalid_configuration";
    case C32SelfFilterStatus::kFrameMismatch:
      return "frame_mismatch";
    case C32SelfFilterStatus::kUnsupportedEndianness:
      return "unsupported_endianness";
    case C32SelfFilterStatus::kMalformedLayout:
      return "malformed_layout";
    case C32SelfFilterStatus::kNonFiniteCoordinate:
      return "non_finite_coordinate";
  }
  return "unknown";
}

}  // namespace tjy_forklift_sensors
