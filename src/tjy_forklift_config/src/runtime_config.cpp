#include "tjy_forklift_config/runtime_config.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <chrono>
#include <cstddef>
#include <fstream>
#include <filesystem>
#include <limits>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace tjy_forklift_config
{
namespace
{

constexpr double kPi = 3.14159265358979323846;

[[noreturn]] void fail(const std::string & path, const std::string & reason)
{
  throw std::invalid_argument(path + ": " + reason);
}

void require_map(const YAML::Node & node, const std::string & path)
{
  if (!node || !node.IsMap()) {
    fail(path, "must be a mapping");
  }
}

void reject_unknown(
  const YAML::Node & node, const std::string & path,
  const std::set<std::string> & allowed)
{
  require_map(node, path);
  for (const auto & item : node) {
    if (!item.first.IsScalar()) {
      fail(path, "contains a non-scalar key");
    }
    const auto key = item.first.as<std::string>();
    if (allowed.count(key) == 0U) {
      fail(path + "." + key, "unknown field");
    }
  }
}

template<typename T>
T scalar(const YAML::Node & parent, const char * key, const std::string & path)
{
  const auto node = parent[key];
  if (!node || !node.IsScalar()) {
    fail(path + "." + key, "is required and must be a scalar");
  }
  try {
    return node.as<T>();
  } catch (const YAML::Exception & error) {
    fail(path + "." + key, std::string("invalid scalar: ") + error.what());
  }
}

double finite_scalar(const YAML::Node & parent, const char * key, const std::string & path)
{
  const double value = scalar<double>(parent, key, path);
  if (!std::isfinite(value)) {
    fail(path + "." + key, "must be finite");
  }
  return value;
}

void require_nonempty(const std::string & value, const std::string & path)
{
  if (value.empty()) {
    fail(path, "must not be empty");
  }
}

void require_equal(
  const std::string & actual, const std::string & expected, const std::string & path)
{
  if (actual != expected) {
    fail(path, "must remain '" + expected + "'");
  }
}

Pose2d pose(const YAML::Node & node, const std::string & path)
{
  reject_unknown(node, path, {"x", "y", "yaw"});
  Pose2d output;
  output.x_m = finite_scalar(node, "x", path);
  output.y_m = finite_scalar(node, "y", path);
  output.yaw_rad = finite_scalar(node, "yaw", path);
  if (output.yaw_rad < -kPi || output.yaw_rad > kPi) {
    fail(path + ".yaw", "must be normalized to [-pi, pi]");
  }
  return output;
}

std::vector<FootprintPoint> footprint(const YAML::Node & node, const std::string & path)
{
  if (!node || !node.IsSequence() || node.size() < 3U) {
    fail(path, "must contain at least three [x, y] points");
  }
  std::vector<FootprintPoint> output;
  output.reserve(node.size());
  for (std::size_t index = 0; index < node.size(); ++index) {
    const auto point = node[index];
    const auto point_path = path + "[" + std::to_string(index) + "]";
    if (!point.IsSequence() || point.size() != 2U) {
      fail(point_path, "must be [x_m, y_m]");
    }
    FootprintPoint parsed;
    try {
      parsed.x_m = point[0].as<double>();
      parsed.y_m = point[1].as<double>();
    } catch (const YAML::Exception & error) {
      fail(point_path, error.what());
    }
    if (!std::isfinite(parsed.x_m) || !std::isfinite(parsed.y_m)) {
      fail(point_path, "coordinates must be finite");
    }
    output.push_back(parsed);
  }
  return output;
}

std::vector<MapPoint> optional_map_polygon(
  const YAML::Node & node, const std::string & path)
{
  if (!node || node.IsNull()) {
    return {};
  }
  if (!node.IsSequence() || node.size() < 3U) {
    fail(path, "must be null or contain at least three [x, y] map points");
  }
  std::vector<MapPoint> output;
  output.reserve(node.size());
  for (std::size_t index = 0U; index < node.size(); ++index) {
    const auto point = node[index];
    const auto point_path = path + "[" + std::to_string(index) + "]";
    if (!point.IsSequence() || point.size() != 2U) {
      fail(point_path, "must be [x_m, y_m]");
    }
    MapPoint parsed;
    try {
      parsed.x_m = point[0].as<double>();
      parsed.y_m = point[1].as<double>();
    } catch (const YAML::Exception & error) {
      fail(point_path, error.what());
    }
    if (!std::isfinite(parsed.x_m) || !std::isfinite(parsed.y_m)) {
      fail(point_path, "coordinates must be finite");
    }
    output.push_back(parsed);
  }
  return output;
}

std::optional<double> optional_finite_scalar(
  const YAML::Node & node, const std::string & key, const std::string & path)
{
  const auto value = node[key];
  if (!value || value.IsNull()) {
    return std::nullopt;
  }
  return finite_scalar(node, key.c_str(), path);
}

std::array<double, 4> extent(const YAML::Node & node, const std::string & path)
{
  reject_unknown(node, path, {"x_min", "x_max", "y_min", "y_max"});
  const std::array<double, 4> output = {
    finite_scalar(node, "x_min", path), finite_scalar(node, "x_max", path),
    finite_scalar(node, "y_min", path), finite_scalar(node, "y_max", path)};
  if (output[0] >= output[1] || output[2] >= output[3]) {
    fail(path, "minimum extents must be less than maximum extents");
  }
  return output;
}

void validate_footprint_bounds(
  const std::vector<FootprintPoint> & points, const std::array<double, 4> & bounds,
  const std::string & path)
{
  constexpr double kToleranceM = 1.0e-6;
  for (const auto & point : points) {
    if (point.x_m < bounds[0] - kToleranceM || point.x_m > bounds[1] + kToleranceM ||
      point.y_m < bounds[2] - kToleranceM || point.y_m > bounds[3] + kToleranceM)
    {
      fail(path, "point lies outside geometry.empty_outer_extent_m");
    }
  }
}

void validate_relative_path(const std::string & value, const std::string & path)
{
  require_nonempty(value, path);
  if (value.front() == '/' || value.find("..") != std::string::npos) {
    fail(path, "must be a workspace-relative path without '..'");
  }
}

void validate_absolute_regular_file_path(
  const std::string & value, const std::string & path)
{
  require_nonempty(value, path);
  const std::filesystem::path parsed(value);
  if (!parsed.is_absolute() || parsed.filename().empty() ||
    parsed.lexically_normal() != parsed)
  {
    fail(path, "must be a normalized absolute file path");
  }
  for (const auto & component : parsed) {
    if (component == "..") {
      fail(path, "must not contain '..'");
    }
  }
}

void validate_absolute_topic(const std::string & topic, const std::string & path)
{
  if (topic.size() < 2U || topic.front() != '/' || topic.back() == '/' ||
    topic.find("//") != std::string::npos ||
    std::any_of(
      topic.begin(), topic.end(), [](unsigned char character) {
        return !(std::isalnum(character) || character == '_' || character == '/');
      }))
  {
    fail(path, "must be a non-root absolute ROS topic using alphanumeric, '_' and '/'");
  }
}

void validate_lifecycle_service(const std::string & service, const std::string & path)
{
  validate_absolute_topic(service, path);
  constexpr const char * kSuffix = "/change_state";
  if (service.size() <= std::char_traits<char>::length(kSuffix) ||
    service.compare(
      service.size() - std::char_traits<char>::length(kSuffix),
      std::char_traits<char>::length(kSuffix), kSuffix) != 0)
  {
    fail(path, "must name an exact lifecycle /change_state service");
  }
}

bool valid_can_frame_text(const std::string & value)
{
  const auto delimiter = value.find('#');
  if (delimiter == std::string::npos || delimiter < 3U || delimiter > 8U ||
    value.find('#', delimiter + 1U) != std::string::npos)
  {
    return false;
  }
  const auto hexadecimal = [](unsigned char character) {
      return std::isdigit(character) != 0 ||
             (character >= 'A' && character <= 'F') ||
             (character >= 'a' && character <= 'f');
    };
  if (!std::all_of(value.begin(), value.begin() + static_cast<std::ptrdiff_t>(delimiter), hexadecimal)) {
    return false;
  }
  const auto payload_size = value.size() - delimiter - 1U;
  return payload_size <= 16U && payload_size % 2U == 0U &&
         std::all_of(value.begin() + static_cast<std::ptrdiff_t>(delimiter + 1U), value.end(), hexadecimal);
}

VehicleConfiguration parse_vehicle(const YAML::Node & root)
{
  reject_unknown(root, "vehicle", {"schema_version", "status", "source_workspace", "frames",
    "motion", "geometry", "steering_feedback", "fork", "can"});
  VehicleConfiguration output;
  output.schema_version = scalar<int>(root, "schema_version", "vehicle");
  if (output.schema_version != 1) {
    fail("vehicle.schema_version", "unsupported schema version");
  }
  output.status = scalar<std::string>(root, "status", "vehicle");
  output.source_workspace = scalar<std::string>(root, "source_workspace", "vehicle");
  require_nonempty(output.status, "vehicle.status");
  require_nonempty(output.source_workspace, "vehicle.source_workspace");

  const auto frames = root["frames"];
  reject_unknown(frames, "vehicle.frames", {"base", "origin", "positive_x", "positive_y", "positive_z"});
  output.base_frame = scalar<std::string>(frames, "base", "vehicle.frames");
  output.origin_convention = scalar<std::string>(frames, "origin", "vehicle.frames");
  output.positive_x_convention = scalar<std::string>(frames, "positive_x", "vehicle.frames");
  output.positive_y_convention = scalar<std::string>(frames, "positive_y", "vehicle.frames");
  output.positive_z_convention = scalar<std::string>(frames, "positive_z", "vehicle.frames");
  require_equal(output.base_frame, "base_footprint", "vehicle.frames.base");
  require_equal(output.positive_x_convention, "red_vehicle_front", "vehicle.frames.positive_x");
  require_equal(output.positive_y_convention, "vehicle_left", "vehicle.frames.positive_y");
  require_equal(output.positive_z_convention, "up", "vehicle.frames.positive_z");
  require_nonempty(output.origin_convention, "vehicle.frames.origin");

  const auto motion = root["motion"];
  reject_unknown(motion, "vehicle.motion", {"model", "normal_navigation_approximation",
    "effective_wheelbase_m", "normal_steering_limit_deg", "normal_minimum_turning_radius_m",
    "docking_pivot_steering_deg", "docking_pivot_yaw_rate_rad_s",
    "cruise_speed_mps", "max_steered_wheel_speed_mps",
    "precision_speed_min_mps",
    "precision_speed_max_mps", "insertion_speed_max_mps", "withdrawal_speed_max_mps", "retreat_speed_max_mps", "transfer_acceleration_mps2",
    "stationary_confirmation_s", "pickup_outside_speed_max_mps",
    "docking_correction_steering_limit_deg",
    "min_nonzero_traction_demand", "max_traction_demand",
    "traction_feedback_speed_per_rpm_mps", "traction_feedback_direction_sign"});
  auto & parsed_motion = output.motion;
  parsed_motion.model = scalar<std::string>(motion, "model", "vehicle.motion");
  parsed_motion.normal_navigation_approximation =
    scalar<std::string>(motion, "normal_navigation_approximation", "vehicle.motion");
  require_equal(parsed_motion.model, "single_steered_driven_wheel", "vehicle.motion.model");
  require_equal(parsed_motion.normal_navigation_approximation, "bicycle_equivalent",
    "vehicle.motion.normal_navigation_approximation");
  parsed_motion.effective_wheelbase_m = finite_scalar(motion, "effective_wheelbase_m", "vehicle.motion");
  parsed_motion.normal_steering_limit_deg = finite_scalar(motion, "normal_steering_limit_deg", "vehicle.motion");
  parsed_motion.normal_minimum_turning_radius_m = finite_scalar(motion, "normal_minimum_turning_radius_m", "vehicle.motion");
  parsed_motion.docking_pivot_steering_deg = finite_scalar(motion, "docking_pivot_steering_deg", "vehicle.motion");
  parsed_motion.docking_pivot_yaw_rate_rad_s = finite_scalar(
    motion, "docking_pivot_yaw_rate_rad_s", "vehicle.motion");
  parsed_motion.cruise_speed_mps = finite_scalar(motion, "cruise_speed_mps", "vehicle.motion");
  parsed_motion.maximum_steered_wheel_speed_mps = finite_scalar(
    motion, "max_steered_wheel_speed_mps", "vehicle.motion");
  parsed_motion.precision_speed_min_mps = finite_scalar(motion, "precision_speed_min_mps", "vehicle.motion");
  parsed_motion.precision_speed_max_mps = finite_scalar(motion, "precision_speed_max_mps", "vehicle.motion");
  // Existing vehicle files retain their accepted constant insertion crawl.
  parsed_motion.insertion_speed_max_mps = motion["insertion_speed_max_mps"] ?
    finite_scalar(motion, "insertion_speed_max_mps", "vehicle.motion") :
    parsed_motion.precision_speed_min_mps;
  parsed_motion.withdrawal_speed_max_mps = finite_scalar(motion, "withdrawal_speed_max_mps", "vehicle.motion");
  parsed_motion.retreat_speed_max_mps = finite_scalar(
    motion, "retreat_speed_max_mps", "vehicle.motion");
  parsed_motion.transfer_acceleration_mps2 = finite_scalar(
    motion, "transfer_acceleration_mps2", "vehicle.motion");
  parsed_motion.stationary_confirmation_s = finite_scalar(motion, "stationary_confirmation_s", "vehicle.motion");
  parsed_motion.pickup_outside_speed_max_mps = finite_scalar(motion, "pickup_outside_speed_max_mps", "vehicle.motion");
  parsed_motion.docking_correction_steering_limit_deg = finite_scalar(
    motion, "docking_correction_steering_limit_deg", "vehicle.motion");
  parsed_motion.minimum_nonzero_traction_demand = scalar<std::int64_t>(motion, "min_nonzero_traction_demand", "vehicle.motion");
  parsed_motion.maximum_traction_demand = scalar<std::int64_t>(
    motion, "max_traction_demand", "vehicle.motion");
  parsed_motion.traction_feedback_speed_per_rpm_mps = finite_scalar(motion, "traction_feedback_speed_per_rpm_mps", "vehicle.motion");
  parsed_motion.traction_feedback_direction_sign = scalar<std::int64_t>(
    motion, "traction_feedback_direction_sign", "vehicle.motion");
  if (parsed_motion.effective_wheelbase_m <= 0.0 || parsed_motion.normal_steering_limit_deg <= 0.0 ||
    parsed_motion.normal_steering_limit_deg > 90.0 || parsed_motion.normal_minimum_turning_radius_m <= 0.0 ||
    parsed_motion.docking_pivot_steering_deg != 90.0 ||
    parsed_motion.docking_pivot_yaw_rate_rad_s <= 0.0 ||
    parsed_motion.docking_pivot_yaw_rate_rad_s * parsed_motion.effective_wheelbase_m >
    parsed_motion.maximum_steered_wheel_speed_mps ||
    parsed_motion.cruise_speed_mps <= 0.0 ||
    parsed_motion.maximum_steered_wheel_speed_mps <= 0.0 ||
    parsed_motion.cruise_speed_mps > parsed_motion.maximum_steered_wheel_speed_mps ||
    parsed_motion.precision_speed_min_mps <= 0.0 ||
    parsed_motion.stationary_confirmation_s <= 0.0 ||
    parsed_motion.precision_speed_min_mps > parsed_motion.precision_speed_max_mps ||
    parsed_motion.precision_speed_max_mps > parsed_motion.cruise_speed_mps ||
    parsed_motion.insertion_speed_max_mps < parsed_motion.precision_speed_min_mps ||
    parsed_motion.insertion_speed_max_mps > parsed_motion.cruise_speed_mps ||
    parsed_motion.withdrawal_speed_max_mps < parsed_motion.precision_speed_min_mps ||
    parsed_motion.withdrawal_speed_max_mps > parsed_motion.cruise_speed_mps ||
    parsed_motion.transfer_acceleration_mps2 <= 0.0 ||
    parsed_motion.retreat_speed_max_mps < parsed_motion.precision_speed_min_mps ||
    parsed_motion.retreat_speed_max_mps > parsed_motion.cruise_speed_mps ||
    parsed_motion.pickup_outside_speed_max_mps < parsed_motion.precision_speed_min_mps ||
    parsed_motion.pickup_outside_speed_max_mps > parsed_motion.precision_speed_max_mps ||
    parsed_motion.docking_correction_steering_limit_deg <= 0.0 ||
    parsed_motion.docking_correction_steering_limit_deg >
    parsed_motion.normal_steering_limit_deg ||
    parsed_motion.minimum_nonzero_traction_demand <= 0 ||
    parsed_motion.maximum_traction_demand < parsed_motion.minimum_nonzero_traction_demand ||
    parsed_motion.maximum_traction_demand > 65535 ||
    parsed_motion.traction_feedback_speed_per_rpm_mps <= 0.0 ||
    (parsed_motion.traction_feedback_direction_sign != 1 &&
    parsed_motion.traction_feedback_direction_sign != -1))
  {
    fail("vehicle.motion", "contains contradictory geometry, speed, or calibration values");
  }
  // CommandEncoder rounds positive wheel demand to the nearest integer.
  // Reject a configured crawl or Pivot that would be refused by that same
  // encoder after the vehicle has already entered an action.
  const double minimum_encodable_demand =
    static_cast<double>(parsed_motion.minimum_nonzero_traction_demand) - 0.5;
  if (parsed_motion.precision_speed_min_mps /
    parsed_motion.traction_feedback_speed_per_rpm_mps < minimum_encodable_demand ||
    parsed_motion.docking_pivot_yaw_rate_rad_s * parsed_motion.effective_wheelbase_m /
    parsed_motion.traction_feedback_speed_per_rpm_mps < minimum_encodable_demand)
  {
    fail("vehicle.motion", "crawl or Pivot speed is below the minimum encodable traction demand");
  }
  const double expected_radius = parsed_motion.effective_wheelbase_m /
    std::tan(parsed_motion.normal_steering_limit_deg * kPi / 180.0);
  if (std::abs(expected_radius - parsed_motion.normal_minimum_turning_radius_m) > 1.0e-4) {
    fail("vehicle.motion.normal_minimum_turning_radius_m", "contradicts wheelbase and steering limit");
  }

  const auto geometry = root["geometry"];
  reject_unknown(geometry, "vehicle.geometry", {"fork_tip_x_m", "empty_outer_extent_m",
    "empty_footprint", "loaded_standard_pallet_footprint", "costmap_padding_m", "load_profile"});
  auto & parsed_geometry = output.geometry;
  parsed_geometry.fork_tip_x_m = finite_scalar(geometry, "fork_tip_x_m", "vehicle.geometry");
  parsed_geometry.empty_outer_extent_m = extent(geometry["empty_outer_extent_m"], "vehicle.geometry.empty_outer_extent_m");
  parsed_geometry.empty_footprint = footprint(geometry["empty_footprint"], "vehicle.geometry.empty_footprint");
  parsed_geometry.loaded_standard_pallet_footprint = footprint(
    geometry["loaded_standard_pallet_footprint"], "vehicle.geometry.loaded_standard_pallet_footprint");
  parsed_geometry.costmap_padding_m = finite_scalar(geometry, "costmap_padding_m", "vehicle.geometry");
  validate_footprint_bounds(parsed_geometry.empty_footprint, parsed_geometry.empty_outer_extent_m,
    "vehicle.geometry.empty_footprint");
  const auto profile = geometry["load_profile"];
  reject_unknown(profile, "vehicle.geometry.load_profile", {"id", "insertion_length_m", "width_m",
    "nominal_insertion_depth_m", "self_filter_margin_m"});
  parsed_geometry.load_profile_id = scalar<std::string>(profile, "id", "vehicle.geometry.load_profile");
  parsed_geometry.insertion_length_m = finite_scalar(profile, "insertion_length_m", "vehicle.geometry.load_profile");
  parsed_geometry.load_width_m = finite_scalar(profile, "width_m", "vehicle.geometry.load_profile");
  parsed_geometry.nominal_insertion_depth_m = finite_scalar(profile, "nominal_insertion_depth_m", "vehicle.geometry.load_profile");
  parsed_geometry.self_filter_margin_m = finite_scalar(profile, "self_filter_margin_m", "vehicle.geometry.load_profile");
  if (parsed_geometry.fork_tip_x_m >= 0.0 || parsed_geometry.costmap_padding_m < 0.0 ||
    parsed_geometry.insertion_length_m <= 0.0 || parsed_geometry.load_width_m <= 0.0 ||
    parsed_geometry.nominal_insertion_depth_m <= 0.0 ||
    parsed_geometry.nominal_insertion_depth_m > parsed_geometry.insertion_length_m ||
    parsed_geometry.self_filter_margin_m < 0.0)
  {
    fail("vehicle.geometry", "contains contradictory footprint or load-profile values");
  }
  require_nonempty(parsed_geometry.load_profile_id, "vehicle.geometry.load_profile.id");

  const auto steering = root["steering_feedback"];
  reject_unknown(steering, "vehicle.steering_feedback", {"raw_right_90deg", "raw_zero",
    "raw_left_90deg", "raw_counts_per_degree", "target_reached_tolerance_deg",
    "valid_margin_deg"});
  output.steering.raw_right_90deg = scalar<std::int64_t>(steering, "raw_right_90deg", "vehicle.steering_feedback");
  output.steering.raw_zero = scalar<std::int64_t>(steering, "raw_zero", "vehicle.steering_feedback");
  output.steering.raw_left_90deg = scalar<std::int64_t>(steering, "raw_left_90deg", "vehicle.steering_feedback");
  output.steering.raw_counts_per_degree = finite_scalar(steering, "raw_counts_per_degree", "vehicle.steering_feedback");
  output.steering.target_reached_tolerance_deg = finite_scalar(
    steering, "target_reached_tolerance_deg", "vehicle.steering_feedback");
  output.steering.valid_margin_deg = finite_scalar(
    steering, "valid_margin_deg", "vehicle.steering_feedback");
  if (!(output.steering.raw_right_90deg < output.steering.raw_zero &&
    output.steering.raw_zero < output.steering.raw_left_90deg) ||
    output.steering.raw_counts_per_degree <= 0.0 ||
    output.steering.target_reached_tolerance_deg <= 0.0 ||
    output.steering.target_reached_tolerance_deg > 5.0 ||
    output.steering.valid_margin_deg <= 0.0 ||
    output.steering.valid_margin_deg > 2.0)
  {
    fail("vehicle.steering_feedback", "raw calibration must increase from right through zero to left");
  }
  const double right_scale = static_cast<double>(output.steering.raw_zero - output.steering.raw_right_90deg) / 90.0;
  const double left_scale = static_cast<double>(output.steering.raw_left_90deg - output.steering.raw_zero) / 90.0;
  if (std::abs(right_scale - output.steering.raw_counts_per_degree) /
      output.steering.raw_counts_per_degree > 0.01 ||
    std::abs(left_scale - output.steering.raw_counts_per_degree) /
      output.steering.raw_counts_per_degree > 0.01)
  {
    fail("vehicle.steering_feedback.raw_counts_per_degree", "contradicts +/-90 degree endpoints");
  }

  const auto fork = root["fork"];
  reject_unknown(fork, "vehicle.fork", {"pickup_and_dropoff_height_m", "transport_height_m",
    "maximum_travel_m", "control", "feedback"});
  output.fork.pickup_and_dropoff_height_m = finite_scalar(fork, "pickup_and_dropoff_height_m", "vehicle.fork");
  output.fork.transport_height_m = finite_scalar(fork, "transport_height_m", "vehicle.fork");
  output.fork.maximum_travel_m = finite_scalar(fork, "maximum_travel_m", "vehicle.fork");
  const auto fork_control = fork["control"];
  reject_unknown(fork_control, "vehicle.fork.control", {
    "feedback_valid_min_m", "feedback_valid_max_m", "permitted_target_min_m",
    "permitted_target_max_m", "pickup_dropoff_tolerance_m", "transport_tolerance_m",
    "settle_lower_tolerance_m", "settle_upper_tolerance_m", "settle_duration_s",
    "settle_stability_delta_m", "lift_up_demand", "lift_down_demand",
    "motion_timeout_s"});
  output.fork.feedback_valid_min_m = finite_scalar(
    fork_control, "feedback_valid_min_m", "vehicle.fork.control");
  output.fork.feedback_valid_max_m = finite_scalar(
    fork_control, "feedback_valid_max_m", "vehicle.fork.control");
  output.fork.permitted_target_min_m = finite_scalar(
    fork_control, "permitted_target_min_m", "vehicle.fork.control");
  output.fork.permitted_target_max_m = finite_scalar(
    fork_control, "permitted_target_max_m", "vehicle.fork.control");
  output.fork.pickup_dropoff_tolerance_m = finite_scalar(
    fork_control, "pickup_dropoff_tolerance_m", "vehicle.fork.control");
  output.fork.transport_tolerance_m = finite_scalar(
    fork_control, "transport_tolerance_m", "vehicle.fork.control");
  output.fork.settle_lower_tolerance_m = finite_scalar(
    fork_control, "settle_lower_tolerance_m", "vehicle.fork.control");
  output.fork.settle_upper_tolerance_m = finite_scalar(
    fork_control, "settle_upper_tolerance_m", "vehicle.fork.control");
  output.fork.settle_duration_s = finite_scalar(
    fork_control, "settle_duration_s", "vehicle.fork.control");
  output.fork.settle_stability_delta_m = finite_scalar(
    fork_control, "settle_stability_delta_m", "vehicle.fork.control");
  output.fork.lift_up_demand = scalar<std::int64_t>(
    fork_control, "lift_up_demand", "vehicle.fork.control");
  output.fork.lift_down_demand = scalar<std::int64_t>(
    fork_control, "lift_down_demand", "vehicle.fork.control");
  output.fork.motion_timeout_s = finite_scalar(
    fork_control, "motion_timeout_s", "vehicle.fork.control");
  const auto feedback = fork["feedback"];
  reject_unknown(feedback, "vehicle.fork.feedback", {"reference_encoder_raw", "reference_height_m", "meters_per_count"});
  output.fork.reference_encoder_raw = scalar<std::int64_t>(feedback, "reference_encoder_raw", "vehicle.fork.feedback");
  output.fork.reference_height_m = finite_scalar(feedback, "reference_height_m", "vehicle.fork.feedback");
  output.fork.meters_per_count = finite_scalar(feedback, "meters_per_count", "vehicle.fork.feedback");
  if (output.fork.pickup_and_dropoff_height_m < 0.0 ||
    output.fork.pickup_and_dropoff_height_m > output.fork.transport_height_m ||
    output.fork.transport_height_m > output.fork.maximum_travel_m ||
    output.fork.feedback_valid_min_m < 0.0 ||
    output.fork.feedback_valid_min_m >= output.fork.permitted_target_min_m ||
    output.fork.permitted_target_min_m != output.fork.pickup_and_dropoff_height_m ||
    output.fork.permitted_target_max_m != output.fork.transport_height_m ||
    output.fork.permitted_target_max_m >= output.fork.feedback_valid_max_m ||
    output.fork.feedback_valid_max_m <= output.fork.maximum_travel_m ||
    output.fork.pickup_dropoff_tolerance_m <= 0.0 ||
    output.fork.transport_tolerance_m <= 0.0 ||
    output.fork.pickup_dropoff_tolerance_m > output.fork.settle_lower_tolerance_m ||
    output.fork.transport_tolerance_m > output.fork.settle_lower_tolerance_m ||
    output.fork.settle_lower_tolerance_m <= 0.0 ||
    output.fork.settle_upper_tolerance_m < output.fork.settle_lower_tolerance_m ||
    output.fork.settle_duration_s <= 0.0 ||
    output.fork.settle_stability_delta_m <= 0.0 ||
    output.fork.settle_stability_delta_m > output.fork.pickup_dropoff_tolerance_m ||
    output.fork.permitted_target_min_m - output.fork.settle_lower_tolerance_m <
    output.fork.feedback_valid_min_m ||
    output.fork.permitted_target_max_m + output.fork.settle_upper_tolerance_m >
    output.fork.feedback_valid_max_m ||
    output.fork.lift_up_demand <= 0 || output.fork.lift_up_demand > 255 ||
    output.fork.lift_down_demand <= 0 || output.fork.lift_down_demand > 255 ||
    output.fork.motion_timeout_s <= output.fork.settle_duration_s ||
    output.fork.reference_height_m < 0.0 || output.fork.reference_height_m > output.fork.maximum_travel_m ||
    output.fork.meters_per_count <= 0.0)
  {
    fail("vehicle.fork", "contains contradictory travel heights or encoder scale");
  }

  const auto can = root["can"];
  reject_unknown(can, "vehicle.can", {"topology", "driver", "interface_setup", "owner_runtime", "owner_ros", "owner_lock_directory",
    "frame_gap_s", "intent_timeout_s", "safety_gate_timeout_s",
    "startup", "traction_no_response",
    "required_feedback", "feedback_timeout_s", "feedback_recovery_timeout_s",
    "drive_lift", "steering",
    "parking_heartbeat", "policy"});
  output.can.topology = scalar<std::string>(can, "topology", "vehicle.can");
  require_equal(output.can.topology, "dual_direct", "vehicle.can.topology");
  const auto driver = can["driver"];
  reject_unknown(driver, "vehicle.can.driver", {"module", "version", "api"});
  output.can.driver_module = scalar<std::string>(driver, "module", "vehicle.can.driver");
  output.can.driver_version = scalar<std::string>(driver, "version", "vehicle.can.driver");
  output.can.driver_api = scalar<std::string>(driver, "api", "vehicle.can.driver");
  require_equal(output.can.driver_module, "pcan", "vehicle.can.driver.module");
  require_equal(output.can.driver_api, "socketcan_netdev", "vehicle.can.driver.api");
  require_nonempty(output.can.driver_version, "vehicle.can.driver.version");
  const auto interface_setup = can["interface_setup"];
  reject_unknown(
    interface_setup, "vehicle.can.interface_setup",
    {"usb_path", "tx_queue_length", "restart_ms", "bus_error_reporting",
      "steering", "drive_lift"});
  output.can.interface_setup.usb_path = scalar<std::string>(
    interface_setup, "usb_path", "vehicle.can.interface_setup");
  output.can.interface_setup.tx_queue_length = static_cast<std::uint32_t>(scalar<std::int64_t>(
      interface_setup, "tx_queue_length", "vehicle.can.interface_setup"));
  output.can.interface_setup.restart_ms = static_cast<std::uint32_t>(scalar<std::int64_t>(
      interface_setup, "restart_ms", "vehicle.can.interface_setup"));
  output.can.interface_setup.bus_error_reporting = scalar<bool>(
    interface_setup, "bus_error_reporting", "vehicle.can.interface_setup");
  const auto parse_interface_role = [](const YAML::Node & node, const std::string & path) {
      reject_unknown(node, path, {"device_port", "sample_point", "sjw"});
      CanInterfaceRoleConfig role;
      const auto device_port = scalar<std::int64_t>(node, "device_port", path);
      const auto sjw = scalar<std::int64_t>(node, "sjw", path);
      role.sample_point = finite_scalar(node, "sample_point", path);
      if (device_port < 0 || device_port > 255 || sjw <= 0 || sjw > 128 ||
        role.sample_point <= 0.0 || role.sample_point >= 1.0)
      {
        fail(path, "contains an invalid PCAN channel or bit-timing value");
      }
      role.device_port = static_cast<std::uint32_t>(device_port);
      role.sjw = static_cast<std::uint32_t>(sjw);
      return role;
    };
  output.can.interface_setup.steering = parse_interface_role(
    interface_setup["steering"], "vehicle.can.interface_setup.steering");
  output.can.interface_setup.drive_lift = parse_interface_role(
    interface_setup["drive_lift"], "vehicle.can.interface_setup.drive_lift");
  if (output.can.interface_setup.usb_path.empty() ||
    output.can.interface_setup.usb_path.front() == '/' ||
    output.can.interface_setup.usb_path.find("..") != std::string::npos ||
    output.can.interface_setup.tx_queue_length == 0U ||
    output.can.interface_setup.tx_queue_length > 1024U ||
    output.can.interface_setup.restart_ms > 60000U ||
    !output.can.interface_setup.bus_error_reporting ||
    output.can.interface_setup.steering.device_port ==
    output.can.interface_setup.drive_lift.device_port)
  {
    fail("vehicle.can.interface_setup", "contradicts the reviewed dual-PCAN setup");
  }
  const auto owner_runtime = can["owner_runtime"];
  reject_unknown(
    owner_runtime, "vehicle.can.owner_runtime",
    {"enabled", "park_only_acceptance_enabled", "motion_acceptance_enabled",
      "field_acceptance_accepted", "authority_epoch_state_path"});
  output.can.owner_runtime.enabled = scalar<bool>(
    owner_runtime, "enabled", "vehicle.can.owner_runtime");
  output.can.owner_runtime.park_only_acceptance_enabled = scalar<bool>(
    owner_runtime, "park_only_acceptance_enabled", "vehicle.can.owner_runtime");
  output.can.owner_runtime.motion_acceptance_enabled = scalar<bool>(
    owner_runtime, "motion_acceptance_enabled", "vehicle.can.owner_runtime");
  output.can.owner_runtime.field_acceptance_accepted = scalar<bool>(
    owner_runtime, "field_acceptance_accepted", "vehicle.can.owner_runtime");
  if (output.can.owner_runtime.enabled &&
    !output.can.owner_runtime.field_acceptance_accepted)
  {
    fail("vehicle.can.owner_runtime", "cannot enable the owner before field acceptance");
  }
  const unsigned enabled_modes =
    static_cast<unsigned>(output.can.owner_runtime.enabled) +
    static_cast<unsigned>(output.can.owner_runtime.park_only_acceptance_enabled) +
    static_cast<unsigned>(output.can.owner_runtime.motion_acceptance_enabled);
  if (enabled_modes > 1U)
  {
    fail(
      "vehicle.can.owner_runtime",
      "production, PARK-only and motion acceptance modes are mutually exclusive");
  }
  output.can.owner_runtime.authority_epoch_state_path = scalar<std::string>(
    owner_runtime, "authority_epoch_state_path", "vehicle.can.owner_runtime");
  validate_absolute_regular_file_path(
    output.can.owner_runtime.authority_epoch_state_path,
    "vehicle.can.owner_runtime.authority_epoch_state_path");
  const auto owner_ros = can["owner_ros"];
  reject_unknown(
    owner_ros, "vehicle.can.owner_ros",
    {"control_authority_topic", "vehicle_intent_topic", "mission_load_state_topic",
      "safety_gate_topic", "safety_context_topic", "hardware_feedback_topic",
      "docking_transfer_status_topic", "parking_hold_request_topic",
      "lifecycle_change_state_service"});
  output.can.owner_ros.control_authority_topic = scalar<std::string>(
    owner_ros, "control_authority_topic", "vehicle.can.owner_ros");
  output.can.owner_ros.vehicle_intent_topic = scalar<std::string>(
    owner_ros, "vehicle_intent_topic", "vehicle.can.owner_ros");
  output.can.owner_ros.mission_load_state_topic = scalar<std::string>(
    owner_ros, "mission_load_state_topic", "vehicle.can.owner_ros");
  output.can.owner_ros.safety_gate_topic = scalar<std::string>(
    owner_ros, "safety_gate_topic", "vehicle.can.owner_ros");
  output.can.owner_ros.safety_context_topic = scalar<std::string>(
    owner_ros, "safety_context_topic", "vehicle.can.owner_ros");
  output.can.owner_ros.hardware_feedback_topic = scalar<std::string>(
    owner_ros, "hardware_feedback_topic", "vehicle.can.owner_ros");
  output.can.owner_ros.docking_transfer_status_topic = scalar<std::string>(
    owner_ros, "docking_transfer_status_topic", "vehicle.can.owner_ros");
  output.can.owner_ros.parking_hold_request_topic = scalar<std::string>(
    owner_ros, "parking_hold_request_topic", "vehicle.can.owner_ros");
  output.can.owner_ros.lifecycle_change_state_service = scalar<std::string>(
    owner_ros, "lifecycle_change_state_service", "vehicle.can.owner_ros");
  validate_absolute_topic(
    output.can.owner_ros.control_authority_topic,
    "vehicle.can.owner_ros.control_authority_topic");
  validate_absolute_topic(
    output.can.owner_ros.vehicle_intent_topic,
    "vehicle.can.owner_ros.vehicle_intent_topic");
  validate_absolute_topic(
    output.can.owner_ros.mission_load_state_topic,
    "vehicle.can.owner_ros.mission_load_state_topic");
  validate_absolute_topic(
    output.can.owner_ros.safety_gate_topic,
    "vehicle.can.owner_ros.safety_gate_topic");
  validate_absolute_topic(
    output.can.owner_ros.safety_context_topic,
    "vehicle.can.owner_ros.safety_context_topic");
  validate_absolute_topic(
    output.can.owner_ros.hardware_feedback_topic,
    "vehicle.can.owner_ros.hardware_feedback_topic");
  validate_absolute_topic(
    output.can.owner_ros.docking_transfer_status_topic,
    "vehicle.can.owner_ros.docking_transfer_status_topic");
  validate_absolute_topic(
    output.can.owner_ros.parking_hold_request_topic,
    "vehicle.can.owner_ros.parking_hold_request_topic");
  validate_lifecycle_service(
    output.can.owner_ros.lifecycle_change_state_service,
    "vehicle.can.owner_ros.lifecycle_change_state_service");
  const std::set<std::string> owner_topics{
    output.can.owner_ros.control_authority_topic,
    output.can.owner_ros.vehicle_intent_topic,
    output.can.owner_ros.mission_load_state_topic,
    output.can.owner_ros.safety_gate_topic,
    output.can.owner_ros.safety_context_topic,
    output.can.owner_ros.hardware_feedback_topic,
    output.can.owner_ros.docking_transfer_status_topic,
    output.can.owner_ros.parking_hold_request_topic,
    output.can.owner_ros.lifecycle_change_state_service};
  if (owner_topics.size() != 9U) {
    fail("vehicle.can.owner_ros", "owner ROS topics and lifecycle service must be distinct");
  }
  output.can.owner_lock_directory = scalar<std::string>(
    can, "owner_lock_directory", "vehicle.can");
  require_equal(
    output.can.owner_lock_directory, "/run/lock",
    "vehicle.can.owner_lock_directory");
  output.can.frame_gap_s = finite_scalar(can, "frame_gap_s", "vehicle.can");
  output.can.intent_timeout_s = finite_scalar(can, "intent_timeout_s", "vehicle.can");
  output.can.safety_gate_timeout_s = finite_scalar(can, "safety_gate_timeout_s", "vehicle.can");
  if (output.can.intent_timeout_s <= 0.0 || output.can.safety_gate_timeout_s <= 0.0) {
    fail("vehicle.can", "intent and safety-gate timeouts must be positive");
  }
  const auto startup = can["startup"];
  reject_unknown(
    startup, "vehicle.can.startup",
    {"fault_clear_settle_s", "contactor_settle_s"});
  output.can.startup.fault_clear_settle_s = finite_scalar(
    startup, "fault_clear_settle_s", "vehicle.can.startup");
  output.can.startup.contactor_settle_s = finite_scalar(
    startup, "contactor_settle_s", "vehicle.can.startup");
  if (output.can.startup.fault_clear_settle_s < 0.30 ||
    output.can.startup.contactor_settle_s < 0.20)
  {
    fail("vehicle.can.startup", "violates the verified minimum startup settling time");
  }
  const auto traction_no_response = can["traction_no_response"];
  reject_unknown(
    traction_no_response, "vehicle.can.traction_no_response",
    {"minimum_motion_feedback_rpm", "motion_confirmation_s",
      "recovery_timeout_s", "fault_timeout_s"});
  output.can.traction_no_response.minimum_motion_feedback_rpm = finite_scalar(
    traction_no_response, "minimum_motion_feedback_rpm", "vehicle.can.traction_no_response");
  output.can.traction_no_response.motion_confirmation_s = finite_scalar(
    traction_no_response, "motion_confirmation_s", "vehicle.can.traction_no_response");
  output.can.traction_no_response.recovery_timeout_s = finite_scalar(
    traction_no_response, "recovery_timeout_s", "vehicle.can.traction_no_response");
  output.can.traction_no_response.fault_timeout_s = finite_scalar(
    traction_no_response, "fault_timeout_s", "vehicle.can.traction_no_response");
  if (output.can.traction_no_response.minimum_motion_feedback_rpm <= 1.0 ||
    output.can.traction_no_response.minimum_motion_feedback_rpm >=
    output.motion.minimum_nonzero_traction_demand ||
    output.can.traction_no_response.motion_confirmation_s <= 0.0 ||
    output.can.traction_no_response.motion_confirmation_s >=
    output.can.traction_no_response.recovery_timeout_s ||
    output.can.traction_no_response.recovery_timeout_s < 1.0 ||
    output.can.traction_no_response.fault_timeout_s <=
    output.can.traction_no_response.recovery_timeout_s)
  {
    fail(
      "vehicle.can.traction_no_response",
      "motion threshold must exceed one feedback count and stay below the command floor; "
      "positive motion confirmation must precede recovery; "
      "recovery must be at least 1 s and fault timeout must be longer");
  }
  const auto required_feedback = can["required_feedback"];
  if (!required_feedback || !required_feedback.IsSequence() ||
    required_feedback.size() != 4U)
  {
    fail("vehicle.can.required_feedback", "must contain all four required channels");
  }
  std::vector<std::string> required_feedback_names;
  required_feedback_names.reserve(required_feedback.size());
  for (std::size_t index = 0; index < required_feedback.size(); ++index) {
    if (!required_feedback[index].IsScalar()) {
      fail("vehicle.can.required_feedback", "all channel names must be scalar");
    }
    required_feedback_names.push_back(required_feedback[index].as<std::string>());
  }
  const std::vector<std::string> admitted_feedback{
    "traction", "steering", "fork_height", "controller_fault"};
  if (required_feedback_names != admitted_feedback) {
    fail("vehicle.can.required_feedback", "required channel order or membership changed");
  }
  const auto feedback_timeout = can["feedback_timeout_s"];
  reject_unknown(feedback_timeout, "vehicle.can.feedback_timeout_s",
    {"traction", "steering", "fork_height", "controller_fault"});
  output.can.feedback_timeout_s = {
    finite_scalar(feedback_timeout, "traction", "vehicle.can.feedback_timeout_s"),
    finite_scalar(feedback_timeout, "steering", "vehicle.can.feedback_timeout_s"),
    finite_scalar(feedback_timeout, "fork_height", "vehicle.can.feedback_timeout_s"),
    finite_scalar(feedback_timeout, "controller_fault", "vehicle.can.feedback_timeout_s")};
  if (std::any_of(
      output.can.feedback_timeout_s.begin(), output.can.feedback_timeout_s.end(),
      [](double timeout_s) {return timeout_s <= 0.0;}))
  {
    fail("vehicle.can.feedback_timeout_s", "all feedback leases must be positive");
  }
  output.can.feedback_recovery_timeout_s = finite_scalar(
    can, "feedback_recovery_timeout_s", "vehicle.can");
  if (output.can.feedback_recovery_timeout_s <=
    *std::max_element(
      output.can.feedback_timeout_s.begin(), output.can.feedback_timeout_s.end()))
  {
    fail(
      "vehicle.can.feedback_recovery_timeout_s",
      "must be longer than every feedback freshness lease");
  }
  const auto parse_bus = [](const YAML::Node & node, const std::string & path, bool steering_bus) {
      reject_unknown(node, path, steering_bus ?
        std::set<std::string>{"interface", "bitrate", "group_period_s", "command_gap_stop_s"} :
        std::set<std::string>{"interface", "bitrate", "group_period_s"});
      CanBusConfig bus;
      bus.interface = scalar<std::string>(node, "interface", path);
      const auto bitrate = scalar<std::int64_t>(node, "bitrate", path);
      if (bitrate <= 0 || bitrate > 10000000) {
        fail(path + ".bitrate", "must be in (0, 10000000]");
      }
      bus.bitrate = static_cast<std::uint32_t>(bitrate);
      bus.group_period_s = finite_scalar(node, "group_period_s", path);
      bus.command_gap_stop_s = steering_bus ? finite_scalar(node, "command_gap_stop_s", path) : 0.0;
      if (bus.interface.empty() || bus.group_period_s <= 0.0 ||
        (steering_bus && bus.command_gap_stop_s <= bus.group_period_s))
      {
        fail(path, "contains invalid interface or timing");
      }
      return bus;
    };
  output.can.drive_lift = parse_bus(can["drive_lift"], "vehicle.can.drive_lift", false);
  output.can.steering = parse_bus(can["steering"], "vehicle.can.steering", true);
  if (output.can.drive_lift.interface == output.can.steering.interface || output.can.frame_gap_s <= 0.0 ||
    output.can.frame_gap_s >= output.can.drive_lift.group_period_s ||
    output.can.frame_gap_s >= output.can.steering.group_period_s)
  {
    fail("vehicle.can", "buses must be distinct and frame gap shorter than both group periods");
  }
  if (output.can.drive_lift.bitrate != 125000U || output.can.steering.bitrate != 1000000U) {
    fail("vehicle.can", "dual-PCAN roles must remain 125 kbit/s drive/lift and 1 Mbit/s steering");
  }
  const auto heartbeat = can["parking_heartbeat"];
  reject_unknown(heartbeat, "vehicle.can.parking_heartbeat", {"frames"});
  const auto frame_nodes = heartbeat["frames"];
  if (!frame_nodes || !frame_nodes.IsSequence() || frame_nodes.size() != 3U) {
    fail("vehicle.can.parking_heartbeat.frames", "must contain the three verified stop frames");
  }
  for (std::size_t index = 0; index < frame_nodes.size(); ++index) {
    if (!frame_nodes[index].IsScalar()) {
      fail("vehicle.can.parking_heartbeat.frames", "all frames must be scalar candump text");
    }
    const auto frame = frame_nodes[index].as<std::string>();
    if (!valid_can_frame_text(frame)) {
      fail("vehicle.can.parking_heartbeat.frames[" + std::to_string(index) + "]", "invalid CAN frame text");
    }
    output.can.parking_heartbeat_frames.push_back(frame);
  }
  const std::vector<std::string> required_frames = {
    "080#", "308#0000000000000000", "208#0000130000000000"};
  if (output.can.parking_heartbeat_frames != required_frames) {
    fail("vehicle.can.parking_heartbeat.frames", "verified parking heartbeat order or payload changed");
  }
  const auto policy = can["policy"];
  reject_unknown(policy, "vehicle.can.policy", {"sole_writer_required", "ordinary_bus_error_is_terminal",
    "bus_off_or_send_failure_enters_safe_hold", "safe_hold_exits_process"});
  output.can.policy.sole_writer_required = scalar<bool>(policy, "sole_writer_required", "vehicle.can.policy");
  output.can.policy.ordinary_bus_error_is_terminal = scalar<bool>(policy, "ordinary_bus_error_is_terminal", "vehicle.can.policy");
  output.can.policy.bus_off_or_send_failure_enters_safe_hold = scalar<bool>(policy, "bus_off_or_send_failure_enters_safe_hold", "vehicle.can.policy");
  output.can.policy.safe_hold_exits_process = scalar<bool>(policy, "safe_hold_exits_process", "vehicle.can.policy");
  if (!output.can.policy.sole_writer_required || output.can.policy.ordinary_bus_error_is_terminal ||
    !output.can.policy.bus_off_or_send_failure_enters_safe_hold || output.can.policy.safe_hold_exits_process)
  {
    fail("vehicle.can.policy", "contradicts the fail-stationary single-writer safety contract");
  }
  return output;
}

MissionConfiguration parse_mission(const YAML::Node & root)
{
  reject_unknown(root, "mission", {"schema_version", "status", "frame_id", "maps", "cycle",
    "localization", "mapping_2d", "navigation", "runtime", "bringup_runtime",
    "docking_runtime", "stations",
    "acceptance", "recovery", "failure_policy"});
  MissionConfiguration output;
  output.schema_version = scalar<int>(root, "schema_version", "mission");
  if (output.schema_version != 1) {
    fail("mission.schema_version", "unsupported schema version");
  }
  output.status = scalar<std::string>(root, "status", "mission");
  output.frame_id = scalar<std::string>(root, "frame_id", "mission");
  require_nonempty(output.status, "mission.status");
  require_equal(output.frame_id, "map", "mission.frame_id");

  const auto maps = root["maps"];
  reject_unknown(maps, "mission.maps", {"manifest", "localization_state", "navigation_yaml"});
  output.map_manifest = scalar<std::string>(maps, "manifest", "mission.maps");
  output.localization_state = scalar<std::string>(maps, "localization_state", "mission.maps");
  output.navigation_yaml = scalar<std::string>(maps, "navigation_yaml", "mission.maps");
  validate_relative_path(output.map_manifest, "mission.maps.manifest");
  validate_relative_path(output.localization_state, "mission.maps.localization_state");
  validate_relative_path(output.navigation_yaml, "mission.maps.navigation_yaml");

  const auto localization = root["localization"];
  reject_unknown(localization, "mission.localization", {
    "implementation", "field_acceptance_accepted", "odom_frame",
    "tracked_pose_topic", "quality_topic",
    "diagnostics_topic", "tracked_pose_timeout_s", "cartographer"});
  output.localization.implementation = scalar<std::string>(
    localization, "implementation", "mission.localization");
  output.localization.field_acceptance_accepted = scalar<bool>(
    localization, "field_acceptance_accepted", "mission.localization");
  output.localization.odom_frame = scalar<std::string>(
    localization, "odom_frame", "mission.localization");
  output.localization.tracked_pose_topic = scalar<std::string>(
    localization, "tracked_pose_topic", "mission.localization");
  output.localization.quality_topic = scalar<std::string>(
    localization, "quality_topic", "mission.localization");
  output.localization.diagnostics_topic = scalar<std::string>(
    localization, "diagnostics_topic", "mission.localization");
  output.localization.tracked_pose_timeout_s = finite_scalar(
    localization, "tracked_pose_timeout_s", "mission.localization");
  require_equal(
    output.localization.implementation, "cartographer_ros_2d_frozen_map",
    "mission.localization.implementation");
  require_equal(output.localization.odom_frame, "odom", "mission.localization.odom_frame");
  validate_absolute_topic(
    output.localization.tracked_pose_topic, "mission.localization.tracked_pose_topic");
  validate_absolute_topic(
    output.localization.quality_topic, "mission.localization.quality_topic");
  validate_absolute_topic(
    output.localization.diagnostics_topic, "mission.localization.diagnostics_topic");
  const std::set<std::string> localization_topics{
    output.localization.tracked_pose_topic, output.localization.quality_topic,
    output.localization.diagnostics_topic};
  if (localization_topics.size() != 3U || output.localization.tracked_pose_timeout_s <= 0.0) {
    fail("mission.localization", "topics must be unique and tracked-pose timeout positive");
  }

  const auto cartographer = localization["cartographer"];
  reject_unknown(cartographer, "mission.localization.cartographer", {
    "provide_odom_frame", "publish_frame_projected_to_2d", "publish_tracked_pose",
    "use_pose_extrapolator", "use_odometry", "use_imu_data",
    "rangefinder_sampling_ratio", "imu_sampling_ratio",
    "num_background_threads", "lookup_transform_timeout_s", "submap_publish_period_s",
    "pose_publish_period_s", "trajectory_publish_period_s", "min_range_m", "max_range_m",
    "min_z_m", "max_z_m", "missing_data_ray_length_m", "num_accumulated_range_data",
    "voxel_filter_size_m", "use_online_correlative_scan_matching",
    "linear_search_window_m", "angular_search_window_rad", "motion_filter_max_time_s",
    "motion_filter_max_distance_m", "motion_filter_max_angle_rad", "submap_num_range_data",
    "submap_resolution_m", "pure_localization_max_submaps", "optimize_every_n_nodes",
    "constraint_sampling_ratio", "global_sampling_ratio", "constraint_min_score",
    "global_localization_min_score", "global_constraint_search_after_s"});
  auto & cart = output.localization.cartographer;
  cart.provide_odom_frame = scalar<bool>(
    cartographer, "provide_odom_frame", "mission.localization.cartographer");
  cart.publish_frame_projected_to_2d = scalar<bool>(
    cartographer, "publish_frame_projected_to_2d", "mission.localization.cartographer");
  cart.publish_tracked_pose = scalar<bool>(
    cartographer, "publish_tracked_pose", "mission.localization.cartographer");
  cart.use_pose_extrapolator = scalar<bool>(
    cartographer, "use_pose_extrapolator", "mission.localization.cartographer");
  cart.use_odometry = scalar<bool>(
    cartographer, "use_odometry", "mission.localization.cartographer");
  cart.use_imu_data = scalar<bool>(
    cartographer, "use_imu_data", "mission.localization.cartographer");
  const auto positive_count = [&cartographer](const char * key) {
      const auto value = scalar<std::int64_t>(
        cartographer, key, "mission.localization.cartographer");
      if (value <= 0 || value > static_cast<std::int64_t>(
          std::numeric_limits<std::uint32_t>::max()))
      {
        fail(std::string("mission.localization.cartographer.") + key, "must be a positive uint32");
      }
      return static_cast<std::uint32_t>(value);
    };
  const auto value = [&cartographer](const char * key) {
      return finite_scalar(cartographer, key, "mission.localization.cartographer");
    };
  cart.num_background_threads = positive_count("num_background_threads");
  cart.rangefinder_sampling_ratio = value("rangefinder_sampling_ratio");
  cart.imu_sampling_ratio = value("imu_sampling_ratio");
  cart.lookup_transform_timeout_s = value("lookup_transform_timeout_s");
  cart.submap_publish_period_s = value("submap_publish_period_s");
  cart.pose_publish_period_s = value("pose_publish_period_s");
  cart.trajectory_publish_period_s = value("trajectory_publish_period_s");
  cart.min_range_m = value("min_range_m");
  cart.max_range_m = value("max_range_m");
  cart.min_z_m = value("min_z_m");
  cart.max_z_m = value("max_z_m");
  cart.missing_data_ray_length_m = value("missing_data_ray_length_m");
  cart.num_accumulated_range_data = positive_count("num_accumulated_range_data");
  cart.voxel_filter_size_m = value("voxel_filter_size_m");
  cart.use_online_correlative_scan_matching = scalar<bool>(
    cartographer, "use_online_correlative_scan_matching", "mission.localization.cartographer");
  cart.linear_search_window_m = value("linear_search_window_m");
  cart.angular_search_window_rad = value("angular_search_window_rad");
  cart.motion_filter_max_time_s = value("motion_filter_max_time_s");
  cart.motion_filter_max_distance_m = value("motion_filter_max_distance_m");
  cart.motion_filter_max_angle_rad = value("motion_filter_max_angle_rad");
  cart.submap_num_range_data = positive_count("submap_num_range_data");
  cart.submap_resolution_m = value("submap_resolution_m");
  cart.pure_localization_max_submaps = positive_count("pure_localization_max_submaps");
  cart.optimize_every_n_nodes = positive_count("optimize_every_n_nodes");
  cart.constraint_sampling_ratio = value("constraint_sampling_ratio");
  cart.global_sampling_ratio = value("global_sampling_ratio");
  cart.global_constraint_search_after_s = value("global_constraint_search_after_s");
  cart.constraint_min_score = value("constraint_min_score");
  cart.global_localization_min_score = value("global_localization_min_score");
  if (!cart.provide_odom_frame || !cart.publish_frame_projected_to_2d ||
    !cart.publish_tracked_pose || cart.use_pose_extrapolator || cart.use_odometry ||
    !cart.use_imu_data || !cart.use_online_correlative_scan_matching ||
    cart.rangefinder_sampling_ratio <= 0.0 || cart.rangefinder_sampling_ratio > 1.0 ||
    cart.imu_sampling_ratio <= 0.0 || cart.imu_sampling_ratio > 1.0 ||
    cart.lookup_transform_timeout_s <= 0.0 || cart.submap_publish_period_s <= 0.0 ||
    cart.pose_publish_period_s <= 0.0 || cart.trajectory_publish_period_s <= 0.0 ||
    cart.min_range_m <= 0.0 || cart.min_range_m >= cart.max_range_m ||
    cart.min_z_m >= cart.max_z_m || cart.missing_data_ray_length_m <= 0.0 ||
    cart.voxel_filter_size_m <= 0.0 || cart.linear_search_window_m <= 0.0 ||
    cart.angular_search_window_rad <= 0.0 || cart.motion_filter_max_time_s <= 0.0 ||
    cart.motion_filter_max_distance_m <= 0.0 || cart.motion_filter_max_angle_rad <= 0.0 ||
    cart.submap_resolution_m <= 0.0 || cart.constraint_sampling_ratio <= 0.0 ||
    cart.constraint_sampling_ratio > 1.0 || cart.global_sampling_ratio != 0.0 ||
    cart.global_constraint_search_after_s <= 0.0 ||
    cart.global_constraint_search_after_s >
    std::chrono::duration<double>(std::chrono::nanoseconds::max()).count() ||
    cart.global_sampling_ratio > 1.0 || cart.constraint_min_score < 0.0 ||
    cart.constraint_min_score > 1.0 || cart.global_localization_min_score < 0.0 ||
    cart.global_localization_min_score > 1.0)
  {
    fail("mission.localization.cartographer", "contains unsafe or contradictory values");
  }

  const auto mapping_2d = root["mapping_2d"];
  reject_unknown(mapping_2d, "mission.mapping_2d", {
    "implementation", "sensor_profile", "use_bag_transforms",
    "candidate_output_directory", "promotion_policy", "cartographer_parameter_source"});
  auto & mapping = output.mapping_2d;
  mapping.implementation = scalar<std::string>(
    mapping_2d, "implementation", "mission.mapping_2d");
  mapping.sensor_profile = scalar<std::string>(
    mapping_2d, "sensor_profile", "mission.mapping_2d");
  mapping.use_bag_transforms = scalar<bool>(
    mapping_2d, "use_bag_transforms", "mission.mapping_2d");
  mapping.candidate_output_directory = scalar<std::string>(
    mapping_2d, "candidate_output_directory", "mission.mapping_2d");
  mapping.promotion_policy = scalar<std::string>(
    mapping_2d, "promotion_policy", "mission.mapping_2d");
  mapping.cartographer_parameter_source = scalar<std::string>(
    mapping_2d, "cartographer_parameter_source", "mission.mapping_2d");
  require_equal(
    mapping.implementation, "cartographer_ros_2d_offline",
    "mission.mapping_2d.implementation");
  require_equal(
    mapping.sensor_profile, "c32_laserscan_and_h30_conditioned_imu",
    "mission.mapping_2d.sensor_profile");
  if (mapping.use_bag_transforms) {
    fail(
      "mission.mapping_2d.use_bag_transforms",
      "recorded transforms cannot override the reviewed YAML extrinsics");
  }
  validate_relative_path(
    mapping.candidate_output_directory,
    "mission.mapping_2d.candidate_output_directory");
  require_equal(
    mapping.candidate_output_directory, "maps/candidates",
    "mission.mapping_2d.candidate_output_directory");
  require_equal(
    mapping.promotion_policy, "manifest_hash_review_then_mission_switch",
    "mission.mapping_2d.promotion_policy");
  require_equal(
    mapping.cartographer_parameter_source,
    "localization_cartographer_without_pure_localization_trimmer",
    "mission.mapping_2d.cartographer_parameter_source");

  const auto navigation = root["navigation"];
  reject_unknown(navigation, "mission.navigation", {
    "implementation", "field_acceptance_accepted", "navigate_to_pose_action", "map_topic",
    "runtime", "planner_plugin",
    "motion_model", "controller_plugin", "costmap_observation_topic",
    "near_field_costmap_sources", "recovery_behaviors", "nav2_status_timeout_s",
    "c32_assessment_timeout_s", "progress_checker", "keepout", "nav2"});
  auto & nav = output.navigation;
  nav.implementation = scalar<std::string>(
    navigation, "implementation", "mission.navigation");
  nav.field_acceptance_accepted = scalar<bool>(
    navigation, "field_acceptance_accepted", "mission.navigation");
  nav.navigate_to_pose_action = scalar<std::string>(
    navigation, "navigate_to_pose_action", "mission.navigation");
  nav.map_topic = scalar<std::string>(
    navigation, "map_topic", "mission.navigation");
  validate_absolute_topic(nav.map_topic, "mission.navigation.map_topic");
  const auto navigation_runtime = navigation["runtime"];
  reject_unknown(navigation_runtime, "mission.navigation.runtime", {
    "controller_cmd_vel_topic", "cmd_vel_topic", "odometry_topic", "odometry_status_topic",
    "docking_alignment_behavior_tree_path", "parking_handoff_behavior_tree_path",
    "cmd_vel_timeout_s", "intent_publish_period_s"});
  nav.runtime.controller_cmd_vel_topic = scalar<std::string>(
    navigation_runtime, "controller_cmd_vel_topic", "mission.navigation.runtime");
  nav.runtime.cmd_vel_topic = scalar<std::string>(
    navigation_runtime, "cmd_vel_topic", "mission.navigation.runtime");
  nav.runtime.odometry_topic = scalar<std::string>(
    navigation_runtime, "odometry_topic", "mission.navigation.runtime");
  nav.runtime.odometry_status_topic = scalar<std::string>(
    navigation_runtime, "odometry_status_topic", "mission.navigation.runtime");
  nav.runtime.docking_alignment_behavior_tree_path = scalar<std::string>(
    navigation_runtime, "docking_alignment_behavior_tree_path", "mission.navigation.runtime");
  nav.runtime.parking_handoff_behavior_tree_path = scalar<std::string>(
    navigation_runtime, "parking_handoff_behavior_tree_path", "mission.navigation.runtime");
  nav.runtime.cmd_vel_timeout_s = finite_scalar(
    navigation_runtime, "cmd_vel_timeout_s", "mission.navigation.runtime");
  nav.runtime.intent_publish_period_s = finite_scalar(
    navigation_runtime, "intent_publish_period_s", "mission.navigation.runtime");
  nav.planner_plugin = scalar<std::string>(
    navigation, "planner_plugin", "mission.navigation");
  nav.motion_model = scalar<std::string>(
    navigation, "motion_model", "mission.navigation");
  nav.controller_plugin = scalar<std::string>(
    navigation, "controller_plugin", "mission.navigation");
  nav.costmap_observation_topic = scalar<std::string>(
    navigation, "costmap_observation_topic", "mission.navigation");
  nav.nav2_status_timeout_s = finite_scalar(
    navigation, "nav2_status_timeout_s", "mission.navigation");
  nav.c32_assessment_timeout_s = finite_scalar(
    navigation, "c32_assessment_timeout_s", "mission.navigation");
  const auto progress_checker = navigation["progress_checker"];
  reject_unknown(progress_checker, "mission.navigation.progress_checker", {
    "required_movement_radius_m", "movement_time_allowance_s"});
  nav.progress_checker.required_movement_radius_m = finite_scalar(
    progress_checker, "required_movement_radius_m",
    "mission.navigation.progress_checker");
  nav.progress_checker.movement_time_allowance_s = finite_scalar(
    progress_checker, "movement_time_allowance_s",
    "mission.navigation.progress_checker");

  const auto keepout = navigation["keepout"];
  const std::string keepout_path = "mission.navigation.keepout";
  reject_unknown(keepout, keepout_path, {
    "enabled", "dds_transport", "state_topic", "mask_topic", "filter_info_topic", "status_topic",
    "state_timeout_s", "global_costmap_topic", "global_costmap_timeout_s",
    "station_1_polygon", "station_2_polygon", "station_3_polygon"});
  nav.keepout.enabled = scalar<bool>(keepout, "enabled", keepout_path);
  nav.keepout.dds_transport = scalar<std::string>(keepout, "dds_transport", keepout_path);
  if (nav.keepout.dds_transport != "udp") {
    throw std::invalid_argument("mission.navigation.keepout.dds_transport must be udp");
  }
  nav.keepout.state_topic = scalar<std::string>(keepout, "state_topic", keepout_path);
  nav.keepout.mask_topic = scalar<std::string>(keepout, "mask_topic", keepout_path);
  nav.keepout.filter_info_topic = scalar<std::string>(
    keepout, "filter_info_topic", keepout_path);
  nav.keepout.status_topic = scalar<std::string>(keepout, "status_topic", keepout_path);
  nav.keepout.state_timeout_s = finite_scalar(keepout, "state_timeout_s", keepout_path);
  nav.keepout.global_costmap_topic = scalar<std::string>(
    keepout, "global_costmap_topic", keepout_path);
  nav.keepout.global_costmap_timeout_s = finite_scalar(
    keepout, "global_costmap_timeout_s", keepout_path);
  nav.keepout.station_1_polygon = optional_map_polygon(
    keepout["station_1_polygon"], keepout_path + ".station_1_polygon");
  nav.keepout.station_2_polygon = optional_map_polygon(
    keepout["station_2_polygon"], keepout_path + ".station_2_polygon");
  nav.keepout.station_3_polygon = optional_map_polygon(
    keepout["station_3_polygon"], keepout_path + ".station_3_polygon");
  validate_absolute_topic(nav.keepout.state_topic, keepout_path + ".state_topic");
  validate_absolute_topic(nav.keepout.mask_topic, keepout_path + ".mask_topic");
  validate_absolute_topic(
    nav.keepout.filter_info_topic, keepout_path + ".filter_info_topic");
  validate_absolute_topic(nav.keepout.status_topic, keepout_path + ".status_topic");
  validate_absolute_topic(
    nav.keepout.global_costmap_topic, keepout_path + ".global_costmap_topic");
  const std::set<std::string> keepout_topics{
    nav.map_topic, nav.keepout.state_topic, nav.keepout.mask_topic,
    nav.keepout.filter_info_topic, nav.keepout.status_topic,
    nav.keepout.global_costmap_topic};
  if (keepout_topics.size() != 6U || nav.keepout.state_timeout_s <= 0.0 ||
    nav.keepout.global_costmap_timeout_s <= 0.0)
  {
    fail(keepout_path, "topics must be distinct and keepout leases positive");
  }
  if (nav.keepout.enabled) {
    if (nav.keepout.station_1_polygon.size() < 3U ||
      nav.keepout.station_2_polygon.size() < 3U ||
      nav.keepout.station_3_polygon.size() < 3U)
    {
      fail(keepout_path, "enabled keepout requires all three reviewed map polygons");
    }
  } else if (!nav.keepout.station_1_polygon.empty() ||
    !nav.keepout.station_2_polygon.empty() ||
    !nav.keepout.station_3_polygon.empty())
  {
    fail(keepout_path, "disabled keepout polygons must remain null");
  }

  const auto nav2 = navigation["nav2"];
  const std::string nav2_path = "mission.navigation.nav2";
  reject_unknown(nav2, nav2_path, {
    "bt_loop_duration_ms", "default_server_timeout_ms", "wait_for_service_timeout_ms",
    "controller_frequency_hz", "replan_frequency_hz", "wait_retry_duration_s",
    "transform_tolerance_s", "goal_xy_tolerance_m", "parking_handoff_xy_tolerance_m", "goal_yaw_tolerance_rad",
    "local_costmap_size_m", "local_costmap_update_frequency_hz",
    "local_costmap_publish_frequency_hz", "global_costmap_update_frequency_hz",
    "global_costmap_publish_frequency_hz", "inflation_radius_m",
    "inflation_cost_scaling_factor", "obstacle_max_range_m", "raytrace_max_range_m",
    "planner_max_iterations", "planner_max_on_approach_iterations",
    "planner_max_time_s", "planner_downsampling_factor", "angle_quantization_bins", "analytic_expansion_ratio",
    "analytic_expansion_max_length_m", "reverse_penalty", "change_penalty", "retrospective_penalty",
    "non_straight_penalty", "obstacle_cost_penalty", "lookup_table_size_m",
    "lookahead_distance_m", "min_lookahead_distance_m", "max_lookahead_distance_m",
    "lookahead_time_s", "approach_velocity_scaling_distance_m",
    "collision_time_horizon_s", "cost_scaling_distance_m", "cost_scaling_gain",
    "max_angular_acceleration_radps2", "smoother_max_acceleration_mps2",
    "smoother_max_deceleration_mps2"});
  const auto nav2_positive_count = [&nav2, &nav2_path](const char * key) {
      const auto parsed = scalar<std::int64_t>(nav2, key, nav2_path);
      if (parsed <= 0 || parsed > static_cast<std::int64_t>(
          std::numeric_limits<std::uint32_t>::max()))
      {
        fail(nav2_path + "." + key, "must be a positive uint32");
      }
      return static_cast<std::uint32_t>(parsed);
    };
  const auto nav2_value = [&nav2, &nav2_path](const char * key) {
      return finite_scalar(nav2, key, nav2_path);
    };
  auto & upstream = nav.nav2;
  upstream.bt_loop_duration_ms = nav2_positive_count("bt_loop_duration_ms");
  upstream.default_server_timeout_ms = nav2_positive_count("default_server_timeout_ms");
  upstream.wait_for_service_timeout_ms = nav2_positive_count("wait_for_service_timeout_ms");
  upstream.controller_frequency_hz = nav2_value("controller_frequency_hz");
  upstream.replan_frequency_hz = nav2_value("replan_frequency_hz");
  upstream.wait_retry_duration_s = nav2_value("wait_retry_duration_s");
  upstream.transform_tolerance_s = nav2_value("transform_tolerance_s");
  upstream.goal_xy_tolerance_m = nav2_value("goal_xy_tolerance_m");
  upstream.parking_handoff_xy_tolerance_m = nav2_value("parking_handoff_xy_tolerance_m");
  upstream.goal_yaw_tolerance_rad = nav2_value("goal_yaw_tolerance_rad");
  upstream.local_costmap_size_m = nav2_value("local_costmap_size_m");
  upstream.local_costmap_update_frequency_hz =
    nav2_value("local_costmap_update_frequency_hz");
  upstream.local_costmap_publish_frequency_hz =
    nav2_value("local_costmap_publish_frequency_hz");
  upstream.global_costmap_update_frequency_hz =
    nav2_value("global_costmap_update_frequency_hz");
  upstream.global_costmap_publish_frequency_hz =
    nav2_value("global_costmap_publish_frequency_hz");
  upstream.inflation_radius_m = nav2_value("inflation_radius_m");
  upstream.inflation_cost_scaling_factor = nav2_value("inflation_cost_scaling_factor");
  upstream.obstacle_max_range_m = nav2_value("obstacle_max_range_m");
  upstream.raytrace_max_range_m = nav2_value("raytrace_max_range_m");
  upstream.planner_max_iterations = nav2_positive_count("planner_max_iterations");
  upstream.planner_max_on_approach_iterations =
    nav2_positive_count("planner_max_on_approach_iterations");
  upstream.planner_max_time_s = nav2_value("planner_max_time_s");
  upstream.planner_downsampling_factor = nav2_positive_count("planner_downsampling_factor");
  if (upstream.planner_downsampling_factor > 2U) {
    fail(nav2_path + ".planner_downsampling_factor", "reviewed search profiles are 1 and 2");
  }
  upstream.angle_quantization_bins = nav2_positive_count("angle_quantization_bins");
  upstream.analytic_expansion_ratio = nav2_value("analytic_expansion_ratio");
  upstream.analytic_expansion_max_length_m =
    nav2_value("analytic_expansion_max_length_m");
  upstream.reverse_penalty = nav2_value("reverse_penalty");
  upstream.change_penalty = nav2_value("change_penalty");
  upstream.retrospective_penalty = nav2_value("retrospective_penalty");
  upstream.non_straight_penalty = nav2_value("non_straight_penalty");
  upstream.obstacle_cost_penalty = nav2_value("obstacle_cost_penalty");
  upstream.lookup_table_size_m = nav2_value("lookup_table_size_m");
  upstream.lookahead_distance_m = nav2_value("lookahead_distance_m");
  upstream.min_lookahead_distance_m = nav2_value("min_lookahead_distance_m");
  upstream.max_lookahead_distance_m = nav2_value("max_lookahead_distance_m");
  upstream.lookahead_time_s = nav2_value("lookahead_time_s");
  upstream.approach_velocity_scaling_distance_m =
    nav2_value("approach_velocity_scaling_distance_m");
  upstream.collision_time_horizon_s = nav2_value("collision_time_horizon_s");
  upstream.cost_scaling_distance_m = nav2_value("cost_scaling_distance_m");
  upstream.cost_scaling_gain = nav2_value("cost_scaling_gain");
  upstream.max_angular_acceleration_radps2 =
    nav2_value("max_angular_acceleration_radps2");
  upstream.smoother_max_acceleration_mps2 =
    nav2_value("smoother_max_acceleration_mps2");
  upstream.smoother_max_deceleration_mps2 =
    nav2_value("smoother_max_deceleration_mps2");
  const auto string_sequence = [](const YAML::Node & node, const std::string & path) {
      if (!node || !node.IsSequence()) {
        fail(path, "must be a sequence");
      }
      std::vector<std::string> values;
      values.reserve(node.size());
      for (std::size_t index = 0; index < node.size(); ++index) {
        if (!node[index].IsScalar()) {
          fail(path + "[" + std::to_string(index) + "]", "must be a string");
        }
        try {
          values.push_back(node[index].as<std::string>());
        } catch (const YAML::Exception & error) {
          fail(path + "[" + std::to_string(index) + "]", error.what());
        }
      }
      return values;
    };
  nav.near_field_costmap_sources = string_sequence(
    navigation["near_field_costmap_sources"],
    "mission.navigation.near_field_costmap_sources");
  nav.recovery_behaviors = string_sequence(
    navigation["recovery_behaviors"], "mission.navigation.recovery_behaviors");
  require_equal(
    nav.implementation, "nav2_humble_smac_hybrid_rpp",
    "mission.navigation.implementation");
  require_equal(
    nav.planner_plugin, "nav2_smac_planner/SmacPlannerHybrid",
    "mission.navigation.planner_plugin");
  require_equal(nav.motion_model, "REEDS_SHEPP", "mission.navigation.motion_model");
  require_equal(
    nav.controller_plugin,
    "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController",
    "mission.navigation.controller_plugin");
  validate_absolute_topic(
    nav.navigate_to_pose_action, "mission.navigation.navigate_to_pose_action");
  validate_absolute_topic(
    nav.runtime.controller_cmd_vel_topic,
    "mission.navigation.runtime.controller_cmd_vel_topic");
  validate_absolute_topic(
    nav.runtime.cmd_vel_topic, "mission.navigation.runtime.cmd_vel_topic");
  validate_absolute_topic(
    nav.runtime.odometry_topic, "mission.navigation.runtime.odometry_topic");
  validate_absolute_topic(
    nav.runtime.odometry_status_topic,
    "mission.navigation.runtime.odometry_status_topic");
  validate_absolute_regular_file_path(
    nav.runtime.docking_alignment_behavior_tree_path,
    "mission.navigation.runtime.docking_alignment_behavior_tree_path");
  validate_absolute_regular_file_path(
    nav.runtime.parking_handoff_behavior_tree_path,
    "mission.navigation.runtime.parking_handoff_behavior_tree_path");
  if (nav.runtime.parking_handoff_behavior_tree_path ==
    nav.runtime.docking_alignment_behavior_tree_path)
  {
    fail("mission.navigation.runtime", "parking and pallet alignment trees must have distinct paths");
  }
  const std::set<std::string> navigation_topics{
    nav.runtime.controller_cmd_vel_topic, nav.runtime.cmd_vel_topic,
    nav.runtime.odometry_topic, nav.runtime.odometry_status_topic};
  if (navigation_topics.size() != 4U)
  {
    fail("mission.navigation.runtime", "navigation runtime topics must be distinct");
  }
  validate_absolute_topic(
    nav.costmap_observation_topic, "mission.navigation.costmap_observation_topic");
  if (!nav.near_field_costmap_sources.empty()) {
    fail(
      "mission.navigation.near_field_costmap_sources",
      "OLEI near-field sources must not enter Nav2 costmaps");
  }
  if (nav.recovery_behaviors != std::vector<std::string>({"wait"})) {
    fail(
      "mission.navigation.recovery_behaviors",
      "only wait recovery is admitted; automatic spin/back-up/drive-on-heading are prohibited");
  }
  if (nav.nav2_status_timeout_s <= 0.0 || nav.c32_assessment_timeout_s <= 0.0 ||
    nav.runtime.intent_publish_period_s <= 0.0 ||
    nav.runtime.cmd_vel_timeout_s <= nav.runtime.intent_publish_period_s ||
    nav.progress_checker.required_movement_radius_m <= 0.0 ||
    nav.progress_checker.movement_time_allowance_s <= 0.0)
  {
    fail("mission.navigation", "freshness timeouts must be positive");
  }
  if (upstream.controller_frequency_hz <= 0.0 || upstream.replan_frequency_hz <= 0.0 ||
    upstream.wait_retry_duration_s <= 0.0 || upstream.transform_tolerance_s <= 0.0 ||
    upstream.goal_xy_tolerance_m <= 0.0 || upstream.goal_yaw_tolerance_rad <= 0.0 ||
    upstream.parking_handoff_xy_tolerance_m < upstream.goal_xy_tolerance_m ||
    upstream.parking_handoff_xy_tolerance_m > 0.30 ||
    upstream.goal_yaw_tolerance_rad > kPi || upstream.local_costmap_size_m <= 0.0 ||
    upstream.local_costmap_update_frequency_hz <= 0.0 ||
    upstream.local_costmap_publish_frequency_hz <= 0.0 ||
    upstream.local_costmap_publish_frequency_hz >
    upstream.local_costmap_update_frequency_hz ||
    upstream.global_costmap_update_frequency_hz <= 0.0 ||
    upstream.global_costmap_publish_frequency_hz <= 0.0 ||
    upstream.global_costmap_publish_frequency_hz >
    upstream.global_costmap_update_frequency_hz ||
    upstream.inflation_radius_m <= 0.0 || upstream.inflation_cost_scaling_factor <= 0.0 ||
    upstream.obstacle_max_range_m <= 0.0 ||
    upstream.raytrace_max_range_m < upstream.obstacle_max_range_m ||
    upstream.planner_max_time_s <= 0.0 || upstream.analytic_expansion_ratio <= 0.0 ||
    upstream.analytic_expansion_max_length_m <= 0.0 || upstream.reverse_penalty < 1.0 ||
    upstream.change_penalty < 0.0 || upstream.retrospective_penalty < 0.0 ||
    upstream.retrospective_penalty >= 1.0 || upstream.non_straight_penalty < 1.0 ||
    upstream.obstacle_cost_penalty <= 0.0 || upstream.lookup_table_size_m <= 0.0 ||
    upstream.min_lookahead_distance_m <= 0.0 ||
    upstream.lookahead_distance_m < upstream.min_lookahead_distance_m ||
    upstream.max_lookahead_distance_m < upstream.lookahead_distance_m ||
    upstream.lookahead_time_s <= 0.0 ||
    upstream.approach_velocity_scaling_distance_m <= 0.0 ||
    upstream.collision_time_horizon_s <= 0.0 ||
    upstream.cost_scaling_distance_m <= 0.0 || upstream.cost_scaling_gain <= 0.0 ||
    upstream.max_angular_acceleration_radps2 <= 0.0 ||
    upstream.smoother_max_acceleration_mps2 <= 0.0 ||
    upstream.smoother_max_deceleration_mps2 >= 0.0 ||
    upstream.replan_frequency_hz > upstream.controller_frequency_hz ||
    1.0 / upstream.controller_frequency_hz >= nav.runtime.cmd_vel_timeout_s ||
    upstream.planner_max_on_approach_iterations > upstream.planner_max_iterations ||
    upstream.angle_quantization_bins < 8U || upstream.angle_quantization_bins % 2U != 0U)
  {
    fail("mission.navigation.nav2", "contains unsafe or contradictory values");
  }

  const auto cycle = root["cycle"];
  if (!cycle || !cycle.IsSequence()) {
    fail("mission.cycle", "must be a station sequence");
  }
  for (std::size_t index = 0; index < cycle.size(); ++index) {
    try {
      output.cycle.push_back(cycle[index].as<int>());
    } catch (const YAML::Exception & error) {
      fail("mission.cycle[" + std::to_string(index) + "]", error.what());
    }
  }
  if (output.cycle != std::vector<int>({4, 1, 2, 1, 3, 4})) {
    fail("mission.cycle", "must remain the approved 4 -> 1 -> 2 -> 1 -> 3 -> 4 sequence");
  }

  const auto runtime = root["runtime"];
  reject_unknown(
    runtime, "mission.runtime",
    {"snapshot_path", "operator_confirmation_service"});
  output.runtime.snapshot_path = scalar<std::string>(
    runtime, "snapshot_path", "mission.runtime");
  output.runtime.operator_confirmation_service = scalar<std::string>(
    runtime, "operator_confirmation_service", "mission.runtime");
  validate_absolute_regular_file_path(
    output.runtime.snapshot_path, "mission.runtime.snapshot_path");
  validate_absolute_topic(
    output.runtime.operator_confirmation_service,
    "mission.runtime.operator_confirmation_service");

  const auto bringup_runtime = root["bringup_runtime"];
  reject_unknown(
    bringup_runtime, "mission.bringup_runtime",
    {"enabled", "authoritative_topology_accepted",
      "diagnostics_field_acceptance_accepted", "safety_field_acceptance_accepted",
      "docking_field_acceptance_accepted",
      "mission_field_acceptance_accepted",
      "readiness_topic",
      "live_test_envelope_topic", "status_topic",
      "tick_period_s", "evidence_timeout_s", "envelope_timeout_s",
      "lifecycle_response_timeout_s", "parking_hold_publish_period_s",
      "lifecycle_change_state_services"});
  auto & bringup = output.bringup_runtime;
  bringup.enabled = scalar<bool>(bringup_runtime, "enabled", "mission.bringup_runtime");
  bringup.authoritative_topology_accepted = scalar<bool>(
    bringup_runtime, "authoritative_topology_accepted", "mission.bringup_runtime");
  bringup.diagnostics_field_acceptance_accepted = scalar<bool>(
    bringup_runtime, "diagnostics_field_acceptance_accepted", "mission.bringup_runtime");
  bringup.safety_field_acceptance_accepted = scalar<bool>(
    bringup_runtime, "safety_field_acceptance_accepted", "mission.bringup_runtime");
  bringup.docking_field_acceptance_accepted = scalar<bool>(
    bringup_runtime, "docking_field_acceptance_accepted", "mission.bringup_runtime");
  bringup.mission_field_acceptance_accepted = scalar<bool>(
    bringup_runtime, "mission_field_acceptance_accepted", "mission.bringup_runtime");
  bringup.readiness_topic = scalar<std::string>(
    bringup_runtime, "readiness_topic", "mission.bringup_runtime");
  bringup.live_test_envelope_topic = scalar<std::string>(
    bringup_runtime, "live_test_envelope_topic", "mission.bringup_runtime");
  bringup.status_topic = scalar<std::string>(
    bringup_runtime, "status_topic", "mission.bringup_runtime");
  bringup.tick_period_s = finite_scalar(
    bringup_runtime, "tick_period_s", "mission.bringup_runtime");
  bringup.evidence_timeout_s = finite_scalar(
    bringup_runtime, "evidence_timeout_s", "mission.bringup_runtime");
  bringup.envelope_timeout_s = finite_scalar(
    bringup_runtime, "envelope_timeout_s", "mission.bringup_runtime");
  bringup.lifecycle_response_timeout_s = finite_scalar(
    bringup_runtime, "lifecycle_response_timeout_s", "mission.bringup_runtime");
  bringup.parking_hold_publish_period_s = finite_scalar(
    bringup_runtime, "parking_hold_publish_period_s", "mission.bringup_runtime");
  const auto services = bringup_runtime["lifecycle_change_state_services"];
  reject_unknown(
    services, "mission.bringup_runtime.lifecycle_change_state_services",
    {"diagnostics", "localization", "safety", "navigation", "docking", "mission"});
  bringup.diagnostics_change_state_service = scalar<std::string>(
    services, "diagnostics", "mission.bringup_runtime.lifecycle_change_state_services");
  bringup.localization_change_state_service = scalar<std::string>(
    services, "localization", "mission.bringup_runtime.lifecycle_change_state_services");
  bringup.safety_change_state_service = scalar<std::string>(
    services, "safety", "mission.bringup_runtime.lifecycle_change_state_services");
  bringup.navigation_change_state_service = scalar<std::string>(
    services, "navigation", "mission.bringup_runtime.lifecycle_change_state_services");
  bringup.docking_change_state_service = scalar<std::string>(
    services, "docking", "mission.bringup_runtime.lifecycle_change_state_services");
  bringup.mission_change_state_service = scalar<std::string>(
    services, "mission", "mission.bringup_runtime.lifecycle_change_state_services");
  const std::array<const std::string *, 9> bringup_endpoints = {
    &bringup.readiness_topic, &bringup.live_test_envelope_topic, &bringup.status_topic,
    &bringup.diagnostics_change_state_service, &bringup.localization_change_state_service,
    &bringup.safety_change_state_service, &bringup.navigation_change_state_service,
    &bringup.docking_change_state_service, &bringup.mission_change_state_service};
  for (std::size_t index = 0U; index < bringup_endpoints.size(); ++index) {
    if (index < 3U) {
      validate_absolute_topic(*bringup_endpoints[index], "mission.bringup_runtime topic");
    } else {
      validate_lifecycle_service(
        *bringup_endpoints[index], "mission.bringup_runtime lifecycle service");
    }
  }
  std::set<std::string> unique_bringup_endpoints;
  for (const auto * endpoint : bringup_endpoints) {
    unique_bringup_endpoints.insert(*endpoint);
  }
  if (unique_bringup_endpoints.size() != bringup_endpoints.size()) {
    fail("mission.bringup_runtime", "topics and lifecycle services must be distinct");
  }
  if (bringup.tick_period_s <= 0.0 ||
    bringup.parking_hold_publish_period_s < bringup.tick_period_s ||
    bringup.evidence_timeout_s <= bringup.tick_period_s ||
    bringup.envelope_timeout_s <= bringup.tick_period_s ||
    bringup.lifecycle_response_timeout_s <= bringup.tick_period_s)
  {
    fail("mission.bringup_runtime", "contains contradictory heartbeat or lease timing");
  }

  const auto docking_runtime = root["docking_runtime"];
  reject_unknown(
    docking_runtime, "mission.docking_runtime",
    {"enabled", "transfer_load_action", "station_pivot_action", "precision_dock_action",
      "set_fork_height_action", "retreat_clear_action",
      "authority_lease_request_topic", "authority_lease_grant_topic",
      "precision_intent_publish_period_s", "precision_longitudinal_tolerance_m",
      "precision_longitudinal_gain", "precision_action_timeout_s", "insertion_evidence"});
  output.docking_runtime.enabled = scalar<bool>(
    docking_runtime, "enabled", "mission.docking_runtime");
  output.docking_runtime.transfer_load_action = scalar<std::string>(
    docking_runtime, "transfer_load_action", "mission.docking_runtime");
  output.docking_runtime.station_pivot_action = scalar<std::string>(
    docking_runtime, "station_pivot_action", "mission.docking_runtime");
  output.docking_runtime.precision_dock_action = scalar<std::string>(
    docking_runtime, "precision_dock_action", "mission.docking_runtime");
  output.docking_runtime.set_fork_height_action = scalar<std::string>(
    docking_runtime, "set_fork_height_action", "mission.docking_runtime");
  output.docking_runtime.retreat_clear_action = scalar<std::string>(
    docking_runtime, "retreat_clear_action", "mission.docking_runtime");
  output.docking_runtime.authority_lease_request_topic = scalar<std::string>(
    docking_runtime, "authority_lease_request_topic", "mission.docking_runtime");
  output.docking_runtime.authority_lease_grant_topic = scalar<std::string>(
    docking_runtime, "authority_lease_grant_topic", "mission.docking_runtime");
  output.docking_runtime.precision_intent_publish_period_s = finite_scalar(
    docking_runtime, "precision_intent_publish_period_s", "mission.docking_runtime");
  output.docking_runtime.precision_longitudinal_tolerance_m = finite_scalar(
    docking_runtime, "precision_longitudinal_tolerance_m", "mission.docking_runtime");
  output.docking_runtime.precision_longitudinal_gain = finite_scalar(
    docking_runtime, "precision_longitudinal_gain", "mission.docking_runtime");
  output.docking_runtime.precision_action_timeout_s = finite_scalar(
    docking_runtime, "precision_action_timeout_s", "mission.docking_runtime");
  const auto insertion_evidence = docking_runtime["insertion_evidence"];
  reject_unknown(
    insertion_evidence, "mission.docking_runtime.insertion_evidence",
    {"enabled", "consistency_tolerance_m", "reverse_tolerance_m",
      "visual_handoff_depth_m", "irreversible_depth_m"});
  output.docking_runtime.insertion_evidence.enabled = scalar<bool>(
    insertion_evidence, "enabled", "mission.docking_runtime.insertion_evidence");
  output.docking_runtime.insertion_evidence.consistency_tolerance_m = finite_scalar(
    insertion_evidence, "consistency_tolerance_m",
    "mission.docking_runtime.insertion_evidence");
  output.docking_runtime.insertion_evidence.reverse_tolerance_m = finite_scalar(
    insertion_evidence, "reverse_tolerance_m",
    "mission.docking_runtime.insertion_evidence");
  output.docking_runtime.insertion_evidence.visual_handoff_depth_m = finite_scalar(
    insertion_evidence, "visual_handoff_depth_m",
    "mission.docking_runtime.insertion_evidence");
  output.docking_runtime.insertion_evidence.irreversible_depth_m = finite_scalar(
    insertion_evidence, "irreversible_depth_m",
    "mission.docking_runtime.insertion_evidence");
  validate_absolute_topic(
    output.docking_runtime.transfer_load_action,
    "mission.docking_runtime.transfer_load_action");
  validate_absolute_topic(
    output.docking_runtime.station_pivot_action,
    "mission.docking_runtime.station_pivot_action");
  validate_absolute_topic(
    output.docking_runtime.precision_dock_action,
    "mission.docking_runtime.precision_dock_action");
  validate_absolute_topic(
    output.docking_runtime.set_fork_height_action,
    "mission.docking_runtime.set_fork_height_action");
  validate_absolute_topic(
    output.docking_runtime.retreat_clear_action,
    "mission.docking_runtime.retreat_clear_action");
  validate_absolute_topic(
    output.docking_runtime.authority_lease_request_topic,
    "mission.docking_runtime.authority_lease_request_topic");
  validate_absolute_topic(
    output.docking_runtime.authority_lease_grant_topic,
    "mission.docking_runtime.authority_lease_grant_topic");
  const std::array<std::string, 7> docking_endpoints = {
    output.docking_runtime.transfer_load_action,
    output.docking_runtime.station_pivot_action,
    output.docking_runtime.precision_dock_action,
    output.docking_runtime.set_fork_height_action,
    output.docking_runtime.retreat_clear_action,
    output.docking_runtime.authority_lease_request_topic,
    output.docking_runtime.authority_lease_grant_topic};
  if (std::set<std::string>(docking_endpoints.begin(), docking_endpoints.end()).size() !=
    docking_endpoints.size())
  {
    fail("mission.docking_runtime", "docking action and authority endpoints must be distinct");
  }
  if (output.docking_runtime.precision_intent_publish_period_s <= 0.0 ||
    output.docking_runtime.precision_intent_publish_period_s >= 0.25 ||
    output.docking_runtime.precision_longitudinal_tolerance_m <= 0.0 ||
    output.docking_runtime.precision_longitudinal_gain <= 0.0 ||
    output.docking_runtime.precision_action_timeout_s <=
    output.docking_runtime.precision_intent_publish_period_s)
  {
    fail("mission.docking_runtime", "contains unsafe precision-control timing or gain");
  }
  const auto & insertion = output.docking_runtime.insertion_evidence;
  if (insertion.consistency_tolerance_m <= 0.0 ||
    insertion.reverse_tolerance_m <= 0.0 ||
    insertion.visual_handoff_depth_m <= insertion.irreversible_depth_m ||
    insertion.irreversible_depth_m <= 0.0 ||
    insertion.reverse_tolerance_m >= insertion.irreversible_depth_m)
  {
    fail(
      "mission.docking_runtime.insertion_evidence",
      "contains unsafe evidence tolerances or irreversible depth");
  }

  const auto stations = root["stations"];
  reject_unknown(stations, "mission.stations", {"station_4", "station_1", "station_2", "station_3"});
  const auto station4 = stations["station_4"];
  reject_unknown(station4, "mission.stations.station_4", {"navigation_pose", "return_approach_pose"});
  output.station_4.navigation_pose = pose(station4["navigation_pose"], "mission.stations.station_4.navigation_pose");
  output.station_4.return_approach_pose = pose(station4["return_approach_pose"], "mission.stations.station_4.return_approach_pose");
  const auto station1 = stations["station_1"];
  reject_unknown(station1, "mission.stations.station_1", {"pivot_axis_pose",
    "first_arrival_yaw_offset_rad", "return_arrival_yaw_offset_rad", "pre_dock_pose", "dock_pose"});
  output.station_1.pivot_axis_pose = pose(
    station1["pivot_axis_pose"], "mission.stations.station_1.pivot_axis_pose");
  output.station_1.first_arrival_yaw_offset_rad = finite_scalar(station1, "first_arrival_yaw_offset_rad", "mission.stations.station_1");
  output.station_1.return_arrival_yaw_offset_rad = finite_scalar(station1, "return_arrival_yaw_offset_rad", "mission.stations.station_1");
  output.station_1.pre_dock_pose = pose(station1["pre_dock_pose"], "mission.stations.station_1.pre_dock_pose");
  output.station_1.dock_pose = pose(station1["dock_pose"], "mission.stations.station_1.dock_pose");
  const double first_arrival_yaw = std::remainder(
    output.station_1.dock_pose.yaw_rad +
    output.station_1.first_arrival_yaw_offset_rad, 2.0 * kPi);
  if (std::abs(output.station_1.first_arrival_yaw_offset_rad) > kPi ||
    std::abs(output.station_1.return_arrival_yaw_offset_rad) > kPi ||
    output.station_1.first_arrival_yaw_offset_rad *
    output.station_1.return_arrival_yaw_offset_rad >= 0.0 ||
    std::abs(std::remainder(
      output.station_1.pivot_axis_pose.yaw_rad - first_arrival_yaw,
      2.0 * kPi)) > 0.01)
  {
    fail(
      "mission.stations.station_1",
      "arrival offsets must be opposing rotations and pivot yaw must match first arrival");
  }
  const auto parse_transfer = [](const YAML::Node & node, const std::string & path) {
      reject_unknown(node, path, {
        "arrival_yaw_offset_rad", "retreat_clear_pose", "pre_dock_pose", "dock_pose"});
      StationTransferConfig station;
      station.arrival_yaw_offset_rad = optional_finite_scalar(
        node, "arrival_yaw_offset_rad", path);
      if (station.arrival_yaw_offset_rad.has_value() &&
        (std::abs(*station.arrival_yaw_offset_rad) < 0.25 * kPi ||
        std::abs(*station.arrival_yaw_offset_rad) > 0.75 * kPi))
      {
        fail(
          path + ".arrival_yaw_offset_rad",
          "must be null pending review or a centerline-to-dock quarter-turn in [45, 135] degrees");
      }
      station.retreat_clear_pose = pose(node["retreat_clear_pose"], path + ".retreat_clear_pose");
      station.pre_dock_pose = pose(node["pre_dock_pose"], path + ".pre_dock_pose");
      station.dock_pose = pose(node["dock_pose"], path + ".dock_pose");
      return station;
    };
  output.station_2 = parse_transfer(stations["station_2"], "mission.stations.station_2");
  output.station_3 = parse_transfer(stations["station_3"], "mission.stations.station_3");
  if (output.bringup_runtime.docking_field_acceptance_accepted &&
    (!output.station_2.arrival_yaw_offset_rad.has_value() ||
    !output.station_3.arrival_yaw_offset_rad.has_value()))
  {
    fail(
      "mission.stations",
      "docking field acceptance requires reviewed station 2/3 arrival yaw offsets");
  }

  const auto acceptance = root["acceptance"];
  reject_unknown(
    acceptance, "mission.acceptance",
    {"stable_observations", "motion_test", "pickup", "placement", "station_4"});
  const auto stable_observations = scalar<std::int64_t>(acceptance, "stable_observations", "mission.acceptance");
  if (stable_observations <= 0 || stable_observations > 1000000) {
    fail("mission.acceptance.stable_observations", "must be in [1, 1000000]");
  }
  output.acceptance.stable_observations = static_cast<std::uint32_t>(stable_observations);
  const auto motion_test = acceptance["motion_test"];
  reject_unknown(
    motion_test, "mission.acceptance.motion_test",
    {"straight_distance_m", "pivot_body_yaw_rad"});
  output.acceptance.motion_test_straight_distance_m = finite_scalar(
    motion_test, "straight_distance_m", "mission.acceptance.motion_test");
  output.acceptance.motion_test_pivot_body_yaw_rad = finite_scalar(
    motion_test, "pivot_body_yaw_rad", "mission.acceptance.motion_test");
  const auto pickup = acceptance["pickup"];
  reject_unknown(pickup, "mission.acceptance.pickup", {"lateral_tolerance_m", "heading_limit_rad",
    "heading_limit_exclusive", "arrival_axis_tolerance_m", "initial_pivot_axis_admission_m",
    "correction_max_lateral_error_m", "correction_max_heading_error_rad",
    "correction_curve_max_lateral_error_m", "correction_recenter_heading_rad",
    "correction_recenter_min_distance_m",
    "correction_max_distance_m", "correction_recovery_min_distance_m",
    "correction_recovery_max_distance_m", "correction_straight_tail_distance_m",
    "correction_curve_target_offset_m"});
  output.acceptance.pickup_lateral_tolerance_m = finite_scalar(pickup, "lateral_tolerance_m", "mission.acceptance.pickup");
  output.acceptance.pickup_heading_limit_rad = finite_scalar(pickup, "heading_limit_rad", "mission.acceptance.pickup");
  output.acceptance.pickup_heading_limit_exclusive = scalar<bool>(pickup, "heading_limit_exclusive", "mission.acceptance.pickup");
  output.acceptance.pickup_arrival_axis_tolerance_m = finite_scalar(
    pickup, "arrival_axis_tolerance_m", "mission.acceptance.pickup");
  output.acceptance.pickup_initial_pivot_axis_admission_m = finite_scalar(pickup, "initial_pivot_axis_admission_m", "mission.acceptance.pickup");
  output.acceptance.pickup_correction_max_lateral_error_m = finite_scalar(
    pickup, "correction_max_lateral_error_m", "mission.acceptance.pickup");
  output.acceptance.pickup_correction_max_heading_error_rad = finite_scalar(
    pickup, "correction_max_heading_error_rad", "mission.acceptance.pickup");
  output.acceptance.pickup_correction_curve_max_lateral_error_m = finite_scalar(
    pickup, "correction_curve_max_lateral_error_m", "mission.acceptance.pickup");
  output.acceptance.pickup_correction_recenter_heading_rad = finite_scalar(
    pickup, "correction_recenter_heading_rad", "mission.acceptance.pickup");
  output.acceptance.pickup_correction_recenter_min_distance_m = finite_scalar(
    pickup, "correction_recenter_min_distance_m", "mission.acceptance.pickup");
  output.acceptance.pickup_correction_max_distance_m = finite_scalar(
    pickup, "correction_max_distance_m", "mission.acceptance.pickup");
  output.acceptance.pickup_correction_recovery_min_distance_m = finite_scalar(
    pickup, "correction_recovery_min_distance_m", "mission.acceptance.pickup");
  output.acceptance.pickup_correction_recovery_max_distance_m = finite_scalar(
    pickup, "correction_recovery_max_distance_m", "mission.acceptance.pickup");
  output.acceptance.pickup_correction_straight_tail_distance_m = finite_scalar(
    pickup, "correction_straight_tail_distance_m", "mission.acceptance.pickup");
  output.acceptance.pickup_correction_curve_target_offset_m = finite_scalar(
    pickup, "correction_curve_target_offset_m", "mission.acceptance.pickup");
  const auto placement = acceptance["placement"];
  reject_unknown(placement, "mission.acceptance.placement", {"center_tolerance_m", "yaw_tolerance_rad"});
  output.acceptance.placement_center_tolerance_m = finite_scalar(placement, "center_tolerance_m", "mission.acceptance.placement");
  output.acceptance.placement_yaw_tolerance_rad = finite_scalar(placement, "yaw_tolerance_rad", "mission.acceptance.placement");
  const auto station4_acceptance = acceptance["station_4"];
  reject_unknown(station4_acceptance, "mission.acceptance.station_4", {
    "x_tolerance_m", "y_tolerance_m", "yaw_tolerance_rad",
    "max_approach_distance_m", "max_alignment_corrections"});
  output.acceptance.station4_x_tolerance_m = finite_scalar(station4_acceptance, "x_tolerance_m", "mission.acceptance.station_4");
  output.acceptance.station4_y_tolerance_m = finite_scalar(station4_acceptance, "y_tolerance_m", "mission.acceptance.station_4");
  output.acceptance.station4_yaw_tolerance_rad = finite_scalar(station4_acceptance, "yaw_tolerance_rad", "mission.acceptance.station_4");
  output.acceptance.station4_max_approach_distance_m = finite_scalar(
    station4_acceptance, "max_approach_distance_m", "mission.acceptance.station_4");
  const auto parking_corrections = scalar<std::int64_t>(
    station4_acceptance, "max_alignment_corrections", "mission.acceptance.station_4");
  if (parking_corrections < 0 || parking_corrections > 1) {
    fail("mission.acceptance.station_4.max_alignment_corrections", "must be 0 or 1");
  }
  output.acceptance.station4_max_alignment_corrections =
    static_cast<std::uint32_t>(parking_corrections);
  if (output.acceptance.motion_test_straight_distance_m <= 0.0 ||
    output.acceptance.motion_test_straight_distance_m > 0.10 ||
    output.acceptance.motion_test_pivot_body_yaw_rad <= 0.0 ||
    output.acceptance.motion_test_pivot_body_yaw_rad > 10.0 * kPi / 180.0 ||
    output.acceptance.pickup_lateral_tolerance_m <= 0.0 ||
    output.acceptance.pickup_lateral_tolerance_m > 0.03 ||
    output.acceptance.pickup_heading_limit_rad <= 0.0 ||
    output.acceptance.pickup_heading_limit_rad > kPi / 180.0 ||
    !output.acceptance.pickup_heading_limit_exclusive ||
    output.acceptance.pickup_arrival_axis_tolerance_m <= 0.0 ||
    output.acceptance.pickup_arrival_axis_tolerance_m > 0.01 ||
    output.acceptance.pickup_initial_pivot_axis_admission_m <= 0.0 ||
    output.acceptance.pickup_arrival_axis_tolerance_m >
    output.acceptance.pickup_initial_pivot_axis_admission_m ||
    output.acceptance.pickup_initial_pivot_axis_admission_m >
    output.acceptance.pickup_correction_max_lateral_error_m ||
    output.acceptance.pickup_correction_max_lateral_error_m <
    output.acceptance.pickup_lateral_tolerance_m ||
    output.acceptance.pickup_correction_max_lateral_error_m > 0.15 ||
    output.acceptance.pickup_correction_curve_max_lateral_error_m <
    output.acceptance.pickup_lateral_tolerance_m ||
    output.acceptance.pickup_correction_curve_max_lateral_error_m >
    output.acceptance.pickup_correction_max_lateral_error_m ||
    output.acceptance.pickup_correction_recenter_heading_rad <=
    output.acceptance.pickup_heading_limit_rad ||
    output.acceptance.pickup_correction_recenter_heading_rad >
    output.acceptance.pickup_correction_max_heading_error_rad ||
    output.acceptance.pickup_correction_recenter_min_distance_m <=
    output.acceptance.pickup_correction_straight_tail_distance_m ||
    output.acceptance.pickup_correction_recenter_min_distance_m >=
    output.acceptance.pickup_correction_max_distance_m ||
    output.acceptance.pickup_correction_max_heading_error_rad <
    output.acceptance.pickup_heading_limit_rad ||
    output.acceptance.pickup_correction_max_heading_error_rad > 12.0 * kPi / 180.0 ||
    output.acceptance.pickup_correction_curve_target_offset_m < 0.20 ||
    output.acceptance.pickup_correction_curve_target_offset_m >=
    output.acceptance.pickup_correction_straight_tail_distance_m ||
    output.acceptance.pickup_correction_straight_tail_distance_m > 0.35 ||
    output.acceptance.pickup_correction_straight_tail_distance_m >=
    output.acceptance.pickup_correction_recovery_min_distance_m ||
    output.acceptance.pickup_correction_recovery_min_distance_m >
    output.acceptance.pickup_correction_recovery_max_distance_m ||
    output.acceptance.pickup_correction_recovery_max_distance_m >=
    output.acceptance.pickup_correction_max_distance_m ||
    output.acceptance.pickup_correction_max_distance_m > 2.0 ||
    output.acceptance.placement_center_tolerance_m < output.acceptance.pickup_lateral_tolerance_m ||
    output.acceptance.placement_yaw_tolerance_rad < output.acceptance.pickup_heading_limit_rad ||
    output.acceptance.station4_x_tolerance_m <= 0.0 || output.acceptance.station4_y_tolerance_m <= 0.0 ||
    output.acceptance.station4_yaw_tolerance_rad <= 0.0 || output.acceptance.station4_yaw_tolerance_rad > kPi ||
    output.acceptance.station4_max_approach_distance_m <= 0.0 ||
    output.acceptance.station4_max_approach_distance_m > 1.50)
  {
    fail("mission.acceptance", "contains unsafe or contradictory tolerances");
  }

  const auto recovery = root["recovery"];
  reject_unknown(recovery, "mission.recovery", {"pose_error_before_contact", "obstacle_during_transport",
    "obstacle_during_docking", "feedback_gap", "insertion_or_transfer_uncertain"});
  output.recovery.pose_error_before_contact = scalar<std::string>(recovery, "pose_error_before_contact", "mission.recovery");
  output.recovery.obstacle_during_transport = scalar<std::string>(recovery, "obstacle_during_transport", "mission.recovery");
  output.recovery.obstacle_during_docking = scalar<std::string>(recovery, "obstacle_during_docking", "mission.recovery");
  output.recovery.feedback_gap = scalar<std::string>(recovery, "feedback_gap", "mission.recovery");
  output.recovery.insertion_or_transfer_uncertain = scalar<std::string>(recovery, "insertion_or_transfer_uncertain", "mission.recovery");
  require_equal(output.recovery.pose_error_before_contact,
    "navigate_to_reviewed_alignment_then_redock", "mission.recovery.pose_error_before_contact");
  require_equal(output.recovery.obstacle_during_transport,
    "wait_and_replan", "mission.recovery.obstacle_during_transport");
  require_equal(output.recovery.obstacle_during_docking,
    "wait_without_local_detour", "mission.recovery.obstacle_during_docking");
  require_equal(output.recovery.feedback_gap,
    "bounded_stationary_recovery_then_safe_hold", "mission.recovery.feedback_gap");
  require_equal(output.recovery.insertion_or_transfer_uncertain,
    "safe_hold_and_require_physical_review", "mission.recovery.insertion_or_transfer_uncertain");

  const auto failure = root["failure_policy"];
  reject_unknown(failure, "mission.failure_policy", {"operational_hold_exits_process",
    "parking_heartbeat_required_during_hold", "skip_failed_operation", "invisible_failure_allowed",
    "max_navigation_retries_per_step", "unbounded_identical_retry_allowed"});
  output.failure_policy.operational_hold_exits_process = scalar<bool>(failure, "operational_hold_exits_process", "mission.failure_policy");
  output.failure_policy.parking_heartbeat_required_during_hold = scalar<bool>(failure, "parking_heartbeat_required_during_hold", "mission.failure_policy");
  output.failure_policy.skip_failed_operation = scalar<bool>(failure, "skip_failed_operation", "mission.failure_policy");
  output.failure_policy.invisible_failure_allowed = scalar<bool>(failure, "invisible_failure_allowed", "mission.failure_policy");
  const auto max_navigation_retries = scalar<std::int64_t>(
    failure, "max_navigation_retries_per_step", "mission.failure_policy");
  if (max_navigation_retries < 0 || max_navigation_retries > 1) {
    fail(
      "mission.failure_policy.max_navigation_retries_per_step",
      "must be 0 or 1; repeated retries would hide a navigation fault");
  }
  output.failure_policy.max_navigation_retries_per_step =
    static_cast<std::uint32_t>(max_navigation_retries);
  output.failure_policy.unbounded_identical_retry_allowed = scalar<bool>(failure, "unbounded_identical_retry_allowed", "mission.failure_policy");
  if (output.failure_policy.operational_hold_exits_process ||
    !output.failure_policy.parking_heartbeat_required_during_hold ||
    output.failure_policy.skip_failed_operation || output.failure_policy.invisible_failure_allowed ||
    output.failure_policy.unbounded_identical_retry_allowed)
  {
    fail("mission.failure_policy", "contradicts the non-terminating visible-hold contract");
  }
  return output;
}

template<typename Result, typename Parser>
Result parse_file(const std::string & path, Parser parser)
{
  std::ifstream stream(path);
  if (!stream) {
    throw std::runtime_error("cannot open configuration file: " + path);
  }
  std::ostringstream bytes;
  bytes << stream.rdbuf();
  try {
    return parser(YAML::Load(bytes.str()));
  } catch (const YAML::Exception & error) {
    throw std::invalid_argument(path + ": invalid YAML: " + error.what());
  }
}

template<typename Result, typename Parser>
Result parse_text(const std::string & text, Parser parser)
{
  try {
    return parser(YAML::Load(text));
  } catch (const YAML::Exception & error) {
    throw std::invalid_argument(std::string("invalid YAML: ") + error.what());
  }
}

}  // namespace

std::vector<MapPoint> derive_pallet_keepout_polygon(
  const GeometryConfig & geometry, const Pose2d & dock_pose)
{
  const double front_x = geometry.fork_tip_x_m +
    geometry.nominal_insertion_depth_m;
  const double rear_x = front_x - geometry.insertion_length_m;
  const double half_width = geometry.load_width_m / 2.0;
  const std::array<std::array<double, 2>, 4> local{{
    {rear_x, -half_width}, {rear_x, half_width},
    {front_x, half_width}, {front_x, -half_width}}};
  const double cosine = std::cos(dock_pose.yaw_rad);
  const double sine = std::sin(dock_pose.yaw_rad);

  std::vector<MapPoint> output;
  output.reserve(local.size());
  for (const auto & point : local) {
    output.push_back({
      dock_pose.x_m + cosine * point[0] - sine * point[1],
      dock_pose.y_m + sine * point[0] + cosine * point[1]});
  }
  return output;
}

VehicleConfiguration parse_vehicle_configuration_file(const std::string & path)
{
  return parse_file<VehicleConfiguration>(path, parse_vehicle);
}

VehicleConfiguration parse_vehicle_configuration_text(const std::string & text)
{
  return parse_text<VehicleConfiguration>(text, parse_vehicle);
}

MissionConfiguration parse_mission_configuration_file(const std::string & path)
{
  return parse_file<MissionConfiguration>(path, parse_mission);
}

MissionConfiguration parse_mission_configuration_text(const std::string & text)
{
  return parse_text<MissionConfiguration>(text, parse_mission);
}

RuntimeConfiguration load_runtime_configuration(
  const std::string & vehicle_path, const std::string & mission_path)
{
  RuntimeConfiguration output{
    parse_vehicle_configuration_file(vehicle_path),
    parse_mission_configuration_file(mission_path)};
  const auto & nav = output.mission.navigation;
  const auto & owner = output.vehicle.can.owner_ros;
  const auto & docking = output.mission.docking_runtime;
  if (docking.insertion_evidence.visual_handoff_depth_m >=
    output.vehicle.geometry.nominal_insertion_depth_m)
  {
    fail(
      "mission.docking_runtime.insertion_evidence.visual_handoff_depth_m",
      "must be shorter than the vehicle nominal insertion depth");
  }
  if (nav.runtime.cmd_vel_timeout_s >= output.vehicle.can.intent_timeout_s) {
    fail(
      "mission.navigation.runtime.cmd_vel_timeout_s",
      "must be shorter than vehicle.can.intent_timeout_s");
  }
  if (nav.nav2.analytic_expansion_max_length_m <
    4.0 * output.vehicle.motion.normal_minimum_turning_radius_m)
  {
    fail(
      "mission.navigation.nav2.analytic_expansion_max_length_m",
      "must be at least four vehicle minimum turning radii");
  }
  const std::set<std::string> runtime_topics{
    nav.runtime.controller_cmd_vel_topic, nav.runtime.cmd_vel_topic, nav.runtime.odometry_topic,
    nav.runtime.odometry_status_topic, owner.control_authority_topic,
    owner.vehicle_intent_topic, owner.mission_load_state_topic,
    owner.safety_gate_topic, owner.safety_context_topic,
    owner.hardware_feedback_topic, owner.docking_transfer_status_topic,
    docking.transfer_load_action, docking.station_pivot_action, docking.precision_dock_action,
    docking.set_fork_height_action, docking.retreat_clear_action,
    docking.authority_lease_request_topic, docking.authority_lease_grant_topic,
    nav.map_topic, nav.keepout.state_topic, nav.keepout.mask_topic,
    nav.keepout.filter_info_topic, nav.keepout.status_topic,
    nav.keepout.global_costmap_topic};
  if (runtime_topics.size() != 24U) {
    fail(
      "runtime topics",
      "docking, navigation, keepout and sole-owner endpoints must all be distinct");
  }
  if (nav.keepout.enabled) {
    const auto validate_derived = [](const std::vector<MapPoint> & configured,
        const std::vector<MapPoint> & derived, const char * path)
      {
        constexpr double kToleranceM = 1.0e-6;
        if (configured.size() != derived.size()) {
          fail(path, "must contain exactly the four dock-pose-derived pallet corners");
        }
        for (std::size_t index = 0U; index < derived.size(); ++index) {
          if (std::abs(configured[index].x_m - derived[index].x_m) > kToleranceM ||
            std::abs(configured[index].y_m - derived[index].y_m) > kToleranceM)
          {
            fail(path, "does not match dock_pose plus vehicle load geometry");
          }
        }
      };
    const auto station_1 = derive_pallet_keepout_polygon(
      output.vehicle.geometry, output.mission.station_1.dock_pose);
    const auto station_2 = derive_pallet_keepout_polygon(
      output.vehicle.geometry, output.mission.station_2.dock_pose);
    const auto station_3 = derive_pallet_keepout_polygon(
      output.vehicle.geometry, output.mission.station_3.dock_pose);
    validate_derived(nav.keepout.station_1_polygon, station_1,
      "mission.navigation.keepout.station_1_polygon");
    validate_derived(nav.keepout.station_2_polygon, station_2,
      "mission.navigation.keepout.station_2_polygon");
    validate_derived(nav.keepout.station_3_polygon, station_3,
      "mission.navigation.keepout.station_3_polygon");
    // 下游永远消费本函数生成的值，YAML坐标仅作为人可审核的锁定副本。
    output.mission.navigation.keepout.station_1_polygon = station_1;
    output.mission.navigation.keepout.station_2_polygon = station_2;
    output.mission.navigation.keepout.station_3_polygon = station_3;
  }
  return output;
}

}  // namespace tjy_forklift_config
