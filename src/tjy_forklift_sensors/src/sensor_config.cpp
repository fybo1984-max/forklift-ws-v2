#include "tjy_forklift_sensors/sensor_config.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace tjy_forklift_sensors
{
namespace
{

[[noreturn]] void fail(const std::string & path, const std::string & message)
{
  throw std::invalid_argument(path + ": " + message);
}

void require_map(const YAML::Node & node, const std::string & path)
{
  if (!node || !node.IsMap()) {
    fail(path, "must be a mapping");
  }
}

void require_sequence(const YAML::Node & node, const std::string & path, std::size_t size)
{
  if (!node || !node.IsSequence() || node.size() != size) {
    fail(path, "must be a sequence of " + std::to_string(size) + " values");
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

std::optional<double> optional_finite_scalar(
  const YAML::Node & parent, const char * key, const std::string & path)
{
  const auto node = parent[key];
  if (!node) {
    fail(path + "." + key, "is required; use null while field acceptance is pending");
  }
  if (node.IsNull()) {
    return std::nullopt;
  }
  if (!node.IsScalar()) {
    fail(path + "." + key, "must be a finite scalar or null");
  }
  try {
    const auto value = node.as<double>();
    if (!std::isfinite(value)) {
      fail(path + "." + key, "must be finite");
    }
    return value;
  } catch (const YAML::Exception & error) {
    fail(path + "." + key, std::string("invalid scalar: ") + error.what());
  }
}

std::array<double, 3> vector3(
  const YAML::Node & parent, const char * key, const std::string & path)
{
  const auto node = parent[key];
  require_sequence(node, path + "." + key, 3U);
  std::array<double, 3> result{};
  for (std::size_t index = 0; index < result.size(); ++index) {
    try {
      result[index] = node[index].as<double>();
    } catch (const YAML::Exception & error) {
      fail(path + "." + key + "[" + std::to_string(index) + "]", error.what());
    }
    if (!std::isfinite(result[index])) {
      fail(path + "." + key + "[" + std::to_string(index) + "]", "must be finite");
    }
  }
  return result;
}

std::vector<double> finite_sequence(
  const YAML::Node & parent, const char * key, const std::string & path)
{
  const auto node = parent[key];
  if (!node || !node.IsSequence()) {
    fail(path + "." + key, "is required and must be a sequence");
  }
  std::vector<double> result;
  result.reserve(node.size());
  for (std::size_t index = 0; index < node.size(); ++index) {
    try {
      result.push_back(node[index].as<double>());
    } catch (const YAML::Exception & error) {
      fail(path + "." + key + "[" + std::to_string(index) + "]", error.what());
    }
    if (!std::isfinite(result.back())) {
      fail(path + "." + key + "[" + std::to_string(index) + "]", "must be finite");
    }
  }
  return result;
}

BaseExtrinsic extrinsic(const YAML::Node & node, const std::string & path)
{
  BaseExtrinsic result;
  result.xyz_m = vector3(node, "base_xyz_m", path);
  result.rpy_rad = vector3(node, "base_rpy_rad", path);
  constexpr double kPi = 3.14159265358979323846;
  if (std::any_of(result.rpy_rad.begin(), result.rpy_rad.end(),
      [](double value) {return std::abs(value) > kPi;}))
  {
    fail(path + ".base_rpy_rad", "angles must be normalized to [-pi, pi]");
  }
  return result;
}

std::uint32_t ipv4(const std::string & value, const std::string & path)
{
  std::istringstream stream(value);
  std::uint32_t address = 0U;
  for (int part = 0; part < 4; ++part) {
    std::string token;
    if (!std::getline(stream, token, '.')) {
      fail(path, "must be an IPv4 address");
    }
    if (token.empty() ||
      (token.size() > 1U && token.front() == '0') ||
      !std::all_of(token.begin(), token.end(), [](unsigned char character) {
        return character >= '0' && character <= '9';
      }))
    {
      fail(path, "must use canonical dotted-decimal IPv4 notation");
    }
    unsigned long octet = 0UL;
    try {
      octet = std::stoul(token);
    } catch (const std::exception &) {
      fail(path, "must be an IPv4 address");
    }
    if (octet > 255UL) {
      fail(path, "IPv4 octet exceeds 255");
    }
    address = (address << 8U) | static_cast<std::uint32_t>(octet);
  }
  if (stream.rdbuf()->in_avail() != 0) {
    fail(path, "must contain exactly four IPv4 octets");
  }
  return address;
}

struct Subnet
{
  std::uint32_t network{};
  std::uint32_t mask{};
};

Subnet subnet(const std::string & value, const std::string & path)
{
  const auto slash = value.find('/');
  if (slash == std::string::npos || value.find('/', slash + 1U) != std::string::npos) {
    fail(path, "must use IPv4 CIDR notation");
  }
  const auto address = ipv4(value.substr(0, slash), path);
  const auto prefix_text = value.substr(slash + 1U);
  if (prefix_text.empty() || !std::all_of(
      prefix_text.begin(), prefix_text.end(), [](unsigned char character) {
        return character >= '0' && character <= '9';
      }))
  {
    fail(path, "CIDR prefix must be an integer");
  }
  const auto prefix = std::stoul(prefix_text);
  if (prefix > 32UL) {
    fail(path, "CIDR prefix exceeds 32");
  }
  const std::uint32_t mask = prefix == 0UL ? 0U :
    std::numeric_limits<std::uint32_t>::max() << (32UL - prefix);
  if ((address & mask) != address) {
    fail(path, "network address has host bits set");
  }
  return {address, mask};
}

void require_member(
  const std::string & address_text, const std::string & path, const Subnet & network)
{
  if ((ipv4(address_text, path) & network.mask) != network.network) {
    fail(path, "is outside network.subnet");
  }
}

std::uint16_t port(const YAML::Node & parent, const char * key, const std::string & path)
{
  const int value = scalar<int>(parent, key, path);
  if (value < 1 || value > 65535) {
    fail(path + "." + key, "must be in [1, 65535]");
  }
  return static_cast<std::uint16_t>(value);
}

std::uint32_t positive_integer(
  const YAML::Node & parent, const char * key, const std::string & path)
{
  const auto value = scalar<std::uint64_t>(parent, key, path);
  if (value == 0U || value > std::numeric_limits<std::uint32_t>::max()) {
    fail(path + "." + key, "must be a positive 32-bit integer");
  }
  return static_cast<std::uint32_t>(value);
}

void validate_frame(const std::string & value, const std::string & path)
{
  if (value.empty() || value.front() == '/' ||
    !std::all_of(value.begin(), value.end(), [](unsigned char character) {
      return std::isalnum(character) != 0 || character == '_' || character == '/';
    }))
  {
    fail(path, "must be a non-empty relative ROS frame identifier");
  }
}

void validate_topic(const std::string & value, const std::string & path)
{
  if (value.size() < 2U || value.front() != '/' || value.back() == '/' ||
    !std::all_of(value.begin(), value.end(), [](unsigned char character) {
      return std::isalnum(character) != 0 || character == '_' || character == '/';
    }))
  {
    fail(path, "must be a non-empty absolute ROS topic");
  }
}

template<typename T>
void require_unique(const std::vector<T> & values, const std::string & path)
{
  std::set<T> unique(values.begin(), values.end());
  if (unique.size() != values.size()) {
    fail(path, "values must be unique");
  }
}

std::vector<EchoSector> echo_sectors(const YAML::Node & node, const std::string & path)
{
  if (!node || !node.IsSequence()) {
    fail(path, "must be a sequence");
  }
  std::vector<EchoSector> result;
  for (std::size_t index = 0; index < node.size(); ++index) {
    require_sequence(node[index], path + "[" + std::to_string(index) + "]", 4U);
    EchoSector sector;
    double * fields[] = {&sector.minimum_angle_deg, &sector.maximum_angle_deg,
      &sector.minimum_range_m, &sector.maximum_range_m};
    for (std::size_t field = 0; field < 4U; ++field) {
      try {
        *fields[field] = node[index][field].as<double>();
      } catch (const YAML::Exception & error) {
        fail(path + "[" + std::to_string(index) + "]", error.what());
      }
      if (!std::isfinite(*fields[field])) {
        fail(path + "[" + std::to_string(index) + "]", "must contain finite values");
      }
    }
    if (sector.minimum_angle_deg > sector.maximum_angle_deg ||
      sector.minimum_range_m < 0.0 || sector.minimum_range_m > sector.maximum_range_m)
    {
      fail(path + "[" + std::to_string(index) + "]", "contains an inverted interval");
    }
    result.push_back(sector);
  }
  return result;
}

std::vector<EchoBox> echo_boxes(const YAML::Node & node, const std::string & path)
{
  if (!node) {
    return {};
  }
  if (!node.IsSequence()) {
    fail(path, "must be a sequence");
  }
  std::vector<EchoBox> result;
  for (std::size_t index = 0; index < node.size(); ++index) {
    require_sequence(node[index], path + "[" + std::to_string(index) + "]", 4U);
    EchoBox box;
    double * fields[] = {&box.minimum_x_m, &box.maximum_x_m,
      &box.minimum_y_m, &box.maximum_y_m};
    for (std::size_t field = 0; field < 4U; ++field) {
      try {
        *fields[field] = node[index][field].as<double>();
      } catch (const YAML::Exception & error) {
        fail(path + "[" + std::to_string(index) + "]", error.what());
      }
      if (!std::isfinite(*fields[field])) {
        fail(path + "[" + std::to_string(index) + "]", "must contain finite values");
      }
    }
    if (box.minimum_x_m > box.maximum_x_m || box.minimum_y_m > box.maximum_y_m) {
      fail(path + "[" + std::to_string(index) + "]", "contains an inverted interval");
    }
    result.push_back(box);
  }
  return result;
}

SensorConfiguration parse(const YAML::Node & root)
{
  reject_unknown(root, "root", {"schema_version", "status", "network", "bringup", "c32",
    "h30_imu", "d435i", "olei_near_field"});
  SensorConfiguration result;
  result.schema_version = scalar<int>(root, "schema_version", "root");
  if (result.schema_version != 1) {
    fail("root.schema_version", "unsupported schema version");
  }
  result.status = scalar<std::string>(root, "status", "root");
  if (result.status.empty()) {
    fail("root.status", "must not be empty");
  }

  const auto network_node = root["network"];
  reject_unknown(network_node, "network", {"subnet", "jetson_ip"});
  result.subnet = scalar<std::string>(network_node, "subnet", "network");
  result.jetson_ip = scalar<std::string>(network_node, "jetson_ip", "network");
  const auto declared_subnet = subnet(result.subnet, "network.subnet");
  require_member(result.jetson_ip, "network.jetson_ip", declared_subnet);

  const auto bringup = root["bringup"];
  reject_unknown(bringup, "bringup", {
    "aggregate_runtime_enabled", "field_acceptance_accepted",
    "lifecycle_change_state_service", "diagnostics_topic", "evidence_timeout_s",
    "heartbeat_period_s", "rate_window_s", "maximum_future_skew_s",
    "minimum_rates_hz", "expected_nodes"});
  result.bringup.aggregate_runtime_enabled = scalar<bool>(
    bringup, "aggregate_runtime_enabled", "bringup");
  result.bringup.field_acceptance_accepted = scalar<bool>(
    bringup, "field_acceptance_accepted", "bringup");
  result.bringup.lifecycle_change_state_service = scalar<std::string>(
    bringup, "lifecycle_change_state_service", "bringup");
  result.bringup.diagnostics_topic = scalar<std::string>(
    bringup, "diagnostics_topic", "bringup");
  result.bringup.evidence_timeout_s = finite_scalar(
    bringup, "evidence_timeout_s", "bringup");
  result.bringup.heartbeat_period_s = finite_scalar(
    bringup, "heartbeat_period_s", "bringup");
  result.bringup.rate_window_s = finite_scalar(
    bringup, "rate_window_s", "bringup");
  result.bringup.maximum_future_skew_s = finite_scalar(
    bringup, "maximum_future_skew_s", "bringup");
  validate_topic(
    result.bringup.lifecycle_change_state_service,
    "bringup.lifecycle_change_state_service");
  validate_topic(result.bringup.diagnostics_topic, "bringup.diagnostics_topic");
  constexpr const char * kChangeStateSuffix = "/change_state";
  if (result.bringup.lifecycle_change_state_service.size() <=
    std::char_traits<char>::length(kChangeStateSuffix) ||
    result.bringup.lifecycle_change_state_service.compare(
      result.bringup.lifecycle_change_state_service.size() -
      std::char_traits<char>::length(kChangeStateSuffix),
      std::char_traits<char>::length(kChangeStateSuffix), kChangeStateSuffix) != 0)
  {
    fail(
      "bringup.lifecycle_change_state_service",
      "must name an exact lifecycle /change_state service");
  }
  if (result.bringup.lifecycle_change_state_service !=
    "/forklift_sensors_runtime/change_state")
  {
    fail(
      "bringup.lifecycle_change_state_service",
      "must identify the complete Sensors aggregate endpoint");
  }
  if (result.bringup.evidence_timeout_s <= 0.0 ||
    result.bringup.heartbeat_period_s <= 0.0 ||
    result.bringup.heartbeat_period_s >= result.bringup.evidence_timeout_s ||
    result.bringup.rate_window_s < result.bringup.evidence_timeout_s ||
    result.bringup.maximum_future_skew_s < 0.0 ||
    result.bringup.maximum_future_skew_s >= result.bringup.evidence_timeout_s)
  {
    fail("bringup", "aggregate heartbeat, evidence, rate-window or clock-skew timing is unsafe");
  }

  const auto rates = bringup["minimum_rates_hz"];
  reject_unknown(rates, "bringup.minimum_rates_hz", {
    "c32_raw_cloud", "c32_filtered_cloud", "c32_scan", "h30_raw_imu",
    "h30_conditioned_imu", "h30_health", "olei_scan", "olei_health",
    "d435i_cloud", "d435i_detector", "d435i_precision"});
  auto & output_rates = result.bringup.minimum_rates;
  output_rates.c32_raw_cloud_hz = finite_scalar(
    rates, "c32_raw_cloud", "bringup.minimum_rates_hz");
  output_rates.c32_filtered_cloud_hz = finite_scalar(
    rates, "c32_filtered_cloud", "bringup.minimum_rates_hz");
  output_rates.c32_scan_hz = finite_scalar(
    rates, "c32_scan", "bringup.minimum_rates_hz");
  output_rates.h30_raw_imu_hz = finite_scalar(
    rates, "h30_raw_imu", "bringup.minimum_rates_hz");
  output_rates.h30_conditioned_imu_hz = finite_scalar(
    rates, "h30_conditioned_imu", "bringup.minimum_rates_hz");
  output_rates.h30_health_hz = finite_scalar(
    rates, "h30_health", "bringup.minimum_rates_hz");
  output_rates.olei_scan_hz = finite_scalar(
    rates, "olei_scan", "bringup.minimum_rates_hz");
  output_rates.olei_health_hz = finite_scalar(
    rates, "olei_health", "bringup.minimum_rates_hz");
  output_rates.d435i_cloud_hz = finite_scalar(
    rates, "d435i_cloud", "bringup.minimum_rates_hz");
  output_rates.d435i_detector_hz = finite_scalar(
    rates, "d435i_detector", "bringup.minimum_rates_hz");
  output_rates.d435i_precision_hz = finite_scalar(
    rates, "d435i_precision", "bringup.minimum_rates_hz");
  const std::array<double, 11> all_rates{{
      output_rates.c32_raw_cloud_hz, output_rates.c32_filtered_cloud_hz,
      output_rates.c32_scan_hz, output_rates.h30_raw_imu_hz,
      output_rates.h30_conditioned_imu_hz, output_rates.h30_health_hz,
      output_rates.olei_scan_hz, output_rates.olei_health_hz,
      output_rates.d435i_cloud_hz, output_rates.d435i_detector_hz,
      output_rates.d435i_precision_hz}};
  if (std::any_of(all_rates.begin(), all_rates.end(), [](double value) {
      return value <= 0.0 || value > 1000.0;
    }))
  {
    fail("bringup.minimum_rates_hz", "all rates must be in (0, 1000] Hz");
  }

  const auto nodes = bringup["expected_nodes"];
  reject_unknown(nodes, "bringup.expected_nodes", {
    "static_tf", "c32_driver", "c32_self_filter", "c32_scan_projection",
    "h30_receiver", "h30_conditioner", "olei_receiver", "d435i_driver",
    "d435i_detector", "d435i_precision"});
  auto & output_nodes = result.bringup.expected_nodes;
  output_nodes.static_tf = scalar<std::string>(nodes, "static_tf", "bringup.expected_nodes");
  output_nodes.c32_driver = scalar<std::string>(nodes, "c32_driver", "bringup.expected_nodes");
  output_nodes.c32_self_filter = scalar<std::string>(nodes, "c32_self_filter", "bringup.expected_nodes");
  output_nodes.c32_scan_projection = scalar<std::string>(
    nodes, "c32_scan_projection", "bringup.expected_nodes");
  output_nodes.h30_receiver = scalar<std::string>(nodes, "h30_receiver", "bringup.expected_nodes");
  output_nodes.h30_conditioner = scalar<std::string>(nodes, "h30_conditioner", "bringup.expected_nodes");
  output_nodes.olei_receiver = scalar<std::string>(nodes, "olei_receiver", "bringup.expected_nodes");
  output_nodes.d435i_driver = scalar<std::string>(nodes, "d435i_driver", "bringup.expected_nodes");
  output_nodes.d435i_detector = scalar<std::string>(nodes, "d435i_detector", "bringup.expected_nodes");
  output_nodes.d435i_precision = scalar<std::string>(nodes, "d435i_precision", "bringup.expected_nodes");
  const std::vector<std::string> all_nodes{
    output_nodes.static_tf, output_nodes.c32_driver, output_nodes.c32_self_filter,
    output_nodes.c32_scan_projection, output_nodes.h30_receiver,
    output_nodes.h30_conditioner, output_nodes.olei_receiver,
    output_nodes.d435i_driver, output_nodes.d435i_detector,
    output_nodes.d435i_precision};
  for (const auto & node : all_nodes) {
    validate_topic(node, "bringup.expected_nodes entry");
  }
  require_unique(all_nodes, "bringup.expected_nodes");

  const auto c32 = root["c32"];
  reject_unknown(c32, "c32", {"role", "dds_transport", "device_ip", "destination_ip", "msop_port",
    "difop_port", "frame_id", "raw_pointcloud_topic", "filtered_pointcloud_topic",
    "scan_topic", "scan_frame_id", "driver_runtime", "pointcloud_to_scan", "scan_ground_filter",
    "base_xyz_m", "base_rpy_rad"});
  result.c32.role = scalar<std::string>(c32, "role", "c32");
  result.c32.dds_transport = scalar<std::string>(c32, "dds_transport", "c32");
  if (result.c32.dds_transport != "default" && result.c32.dds_transport != "udp") {
    fail("c32.dds_transport", "expected default or udp");
  }
  if (result.c32.role != "localization_mapping_global_and_local_planning") {
    fail("c32.role", "C32 localization/planning role changed");
  }
  result.c32.network.device_ip = scalar<std::string>(c32, "device_ip", "c32");
  result.c32.network.destination_ip = scalar<std::string>(c32, "destination_ip", "c32");
  result.c32.network.destination_ports = {
    port(c32, "msop_port", "c32"), port(c32, "difop_port", "c32")};
  result.c32.frame_id = scalar<std::string>(c32, "frame_id", "c32");
  validate_frame(result.c32.frame_id, "c32.frame_id");
  result.c32.raw_pointcloud_topic =
    scalar<std::string>(c32, "raw_pointcloud_topic", "c32");
  result.c32.filtered_pointcloud_topic =
    scalar<std::string>(c32, "filtered_pointcloud_topic", "c32");
  result.c32.scan_topic = scalar<std::string>(c32, "scan_topic", "c32");
  result.c32.scan_frame_id = scalar<std::string>(c32, "scan_frame_id", "c32");
  validate_topic(result.c32.raw_pointcloud_topic, "c32.raw_pointcloud_topic");
  validate_topic(result.c32.filtered_pointcloud_topic, "c32.filtered_pointcloud_topic");
  validate_topic(result.c32.scan_topic, "c32.scan_topic");
  validate_frame(result.c32.scan_frame_id, "c32.scan_frame_id");

  const auto ground = c32["scan_ground_filter"];
  reject_unknown(ground, "c32.scan_ground_filter", {
    "enabled", "output_topic", "candidate_min_range_m", "candidate_max_range_m",
    "candidate_height_limit_m", "max_tilt_deg", "max_offset_m", "inlier_distance_m",
    "removal_distance_m", "minimum_inliers", "minimum_inlier_fraction",
    "minimum_span_m", "sample_limit", "ransac_iterations"});
  auto & filter = result.c32.scan_ground_filter;
  filter.enabled = scalar<bool>(ground, "enabled", "c32.scan_ground_filter");
  filter.output_topic = scalar<std::string>(ground, "output_topic", "c32.scan_ground_filter");
  validate_topic(filter.output_topic, "c32.scan_ground_filter.output_topic");
  filter.candidate_min_range_m = finite_scalar(ground, "candidate_min_range_m", "c32.scan_ground_filter");
  filter.candidate_max_range_m = finite_scalar(ground, "candidate_max_range_m", "c32.scan_ground_filter");
  filter.candidate_height_limit_m = finite_scalar(ground, "candidate_height_limit_m", "c32.scan_ground_filter");
  filter.max_tilt_deg = finite_scalar(ground, "max_tilt_deg", "c32.scan_ground_filter");
  filter.max_offset_m = finite_scalar(ground, "max_offset_m", "c32.scan_ground_filter");
  filter.inlier_distance_m = finite_scalar(ground, "inlier_distance_m", "c32.scan_ground_filter");
  filter.removal_distance_m = finite_scalar(ground, "removal_distance_m", "c32.scan_ground_filter");
  filter.minimum_inliers = scalar<std::uint32_t>(ground, "minimum_inliers", "c32.scan_ground_filter");
  filter.minimum_inlier_fraction = finite_scalar(ground, "minimum_inlier_fraction", "c32.scan_ground_filter");
  filter.minimum_span_m = finite_scalar(ground, "minimum_span_m", "c32.scan_ground_filter");
  filter.sample_limit = scalar<std::uint32_t>(ground, "sample_limit", "c32.scan_ground_filter");
  filter.ransac_iterations = scalar<std::uint32_t>(ground, "ransac_iterations", "c32.scan_ground_filter");
  if (filter.candidate_min_range_m < 0.0 ||
    filter.candidate_max_range_m <= filter.candidate_min_range_m ||
    filter.candidate_height_limit_m <= filter.max_offset_m + filter.removal_distance_m ||
    filter.max_tilt_deg <= 0.0 || filter.max_tilt_deg >= 90.0 ||
    filter.max_offset_m <= 0.0 || filter.inlier_distance_m <= 0.0 ||
    filter.removal_distance_m < filter.inlier_distance_m ||
    filter.minimum_inliers < 3U || filter.sample_limit < filter.minimum_inliers ||
    filter.minimum_inlier_fraction <= 0.0 || filter.minimum_inlier_fraction > 1.0 ||
    filter.minimum_span_m <= 0.0 || filter.ransac_iterations == 0U ||
    filter.output_topic == result.c32.raw_pointcloud_topic ||
    filter.output_topic == result.c32.filtered_pointcloud_topic ||
    filter.output_topic == result.c32.scan_topic)
  {
    fail("c32.scan_ground_filter", "invalid bounded plane-estimation configuration");
  }

  const auto driver = c32["driver_runtime"];
  reject_unknown(driver, "c32.driver_runtime", {
    "enabled", "lidar_type", "pcap", "packet_rate", "add_multicast", "group_ip",
    "use_time_service", "use_first_point_time", "use_absolute_time", "min_range",
    "max_range", "is_pretreatment", "x_offset", "y_offset", "z_offset", "roll",
    "pitch", "yaw", "read_once", "read_fast", "repeat_delay", "filter_angle_file",
    "angle_disable_min", "angle_disable_max", "pcl_type", "scan_num",
    "horizontal_angle_resolution", "publish_scan", "is_MatrixTransformation",
    "transform_main", "transform_imu"});
  auto & driver_config = result.c32.driver_runtime;
  driver_config.enabled = scalar<bool>(driver, "enabled", "c32.driver_runtime");
  driver_config.lidar_type = scalar<std::string>(
    driver, "lidar_type", "c32.driver_runtime");
  driver_config.pcap = scalar<std::string>(driver, "pcap", "c32.driver_runtime");
  driver_config.packet_rate = finite_scalar(
    driver, "packet_rate", "c32.driver_runtime");
  driver_config.add_multicast = scalar<bool>(
    driver, "add_multicast", "c32.driver_runtime");
  driver_config.group_ip = scalar<std::string>(driver, "group_ip", "c32.driver_runtime");
  driver_config.use_time_service = scalar<bool>(
    driver, "use_time_service", "c32.driver_runtime");
  driver_config.use_first_point_time = scalar<bool>(
    driver, "use_first_point_time", "c32.driver_runtime");
  driver_config.use_absolute_time = scalar<bool>(
    driver, "use_absolute_time", "c32.driver_runtime");
  driver_config.min_range = finite_scalar(driver, "min_range", "c32.driver_runtime");
  driver_config.max_range = finite_scalar(driver, "max_range", "c32.driver_runtime");
  driver_config.is_pretreatment = scalar<bool>(
    driver, "is_pretreatment", "c32.driver_runtime");
  driver_config.x_offset = finite_scalar(driver, "x_offset", "c32.driver_runtime");
  driver_config.y_offset = finite_scalar(driver, "y_offset", "c32.driver_runtime");
  driver_config.z_offset = finite_scalar(driver, "z_offset", "c32.driver_runtime");
  driver_config.roll = finite_scalar(driver, "roll", "c32.driver_runtime");
  driver_config.pitch = finite_scalar(driver, "pitch", "c32.driver_runtime");
  driver_config.yaw = finite_scalar(driver, "yaw", "c32.driver_runtime");
  driver_config.read_once = scalar<bool>(driver, "read_once", "c32.driver_runtime");
  driver_config.read_fast = scalar<bool>(driver, "read_fast", "c32.driver_runtime");
  driver_config.repeat_delay = finite_scalar(
    driver, "repeat_delay", "c32.driver_runtime");
  driver_config.filter_angle_file = scalar<std::string>(
    driver, "filter_angle_file", "c32.driver_runtime");
  driver_config.angle_disable_min = scalar<int>(
    driver, "angle_disable_min", "c32.driver_runtime");
  driver_config.angle_disable_max = scalar<int>(
    driver, "angle_disable_max", "c32.driver_runtime");
  driver_config.pcl_type = scalar<bool>(driver, "pcl_type", "c32.driver_runtime");
  driver_config.scan_num = scalar<int>(driver, "scan_num", "c32.driver_runtime");
  driver_config.horizontal_angle_resolution = finite_scalar(
    driver, "horizontal_angle_resolution", "c32.driver_runtime");
  driver_config.publish_scan = scalar<bool>(
    driver, "publish_scan", "c32.driver_runtime");
  driver_config.is_matrix_transformation = scalar<bool>(
    driver, "is_MatrixTransformation", "c32.driver_runtime");
  driver_config.transform_main = finite_sequence(
    driver, "transform_main", "c32.driver_runtime");
  driver_config.transform_imu = finite_sequence(
    driver, "transform_imu", "c32.driver_runtime");

  const auto multicast_address = ipv4(
    driver_config.group_ip, "c32.driver_runtime.group_ip");
  constexpr std::uint32_t kMulticastMask = 0xf0000000U;
  constexpr std::uint32_t kMulticastPrefix = 0xe0000000U;
  if (driver_config.add_multicast &&
    (multicast_address & kMulticastMask) != kMulticastPrefix)
  {
    fail(
      "c32.driver_runtime.group_ip",
      "must be an IPv4 multicast address when multicast is enabled");
  }
  if (driver_config.packet_rate <= 0.0 || driver_config.min_range < 0.0 ||
    driver_config.max_range <= driver_config.min_range ||
    driver_config.horizontal_angle_resolution <= 0.0 ||
    driver_config.horizontal_angle_resolution > 360.0)
  {
    fail(
      "c32.driver_runtime",
      "packet rate, range, or angular resolution is invalid");
  }

  // 这些是V2组合方式与驱动协议不变量，不是现场数值镜像。网络身份、
  // UDP端口、点频、量程和角分辨率仍只由sensors.yaml提供。
  if (driver_config.lidar_type != "CX" || !driver_config.pcap.empty() ||
    driver_config.add_multicast || driver_config.use_time_service ||
    !driver_config.use_first_point_time || driver_config.use_absolute_time ||
    driver_config.is_pretreatment || driver_config.x_offset != 0.0 ||
    driver_config.y_offset != 0.0 || driver_config.z_offset != 0.0 ||
    driver_config.roll != 0.0 || driver_config.pitch != 0.0 || driver_config.yaw != 0.0 ||
    driver_config.read_once || driver_config.read_fast || driver_config.repeat_delay != 0.0 ||
    !driver_config.filter_angle_file.empty() || driver_config.angle_disable_min != 0 ||
    driver_config.angle_disable_max != 0 || driver_config.pcl_type ||
    driver_config.scan_num != 0 ||
    driver_config.publish_scan || driver_config.is_matrix_transformation ||
    !driver_config.transform_main.empty() || !driver_config.transform_imu.empty())
  {
    fail(
      "c32.driver_runtime",
      "must preserve the reviewed receive-only CX, source-time, XYZIRT, identity-transform contract");
  }

  const auto projection = c32["pointcloud_to_scan"];
  reject_unknown(projection, "c32.pointcloud_to_scan", {
    "enabled", "transform_tolerance_s", "queue_size", "min_height_m", "max_height_m",
    "angle_min_rad", "angle_max_rad", "angle_increment_rad", "scan_time_s",
    "range_min_m", "range_max_m", "use_inf", "inf_epsilon_m"});
  result.c32.pointcloud_to_scan.enabled =
    scalar<bool>(projection, "enabled", "c32.pointcloud_to_scan");
  result.c32.pointcloud_to_scan.transform_tolerance_s =
    finite_scalar(projection, "transform_tolerance_s", "c32.pointcloud_to_scan");
  result.c32.pointcloud_to_scan.queue_size =
    positive_integer(projection, "queue_size", "c32.pointcloud_to_scan");
  result.c32.pointcloud_to_scan.minimum_height_m =
    finite_scalar(projection, "min_height_m", "c32.pointcloud_to_scan");
  result.c32.pointcloud_to_scan.maximum_height_m =
    finite_scalar(projection, "max_height_m", "c32.pointcloud_to_scan");
  result.c32.pointcloud_to_scan.minimum_angle_rad =
    finite_scalar(projection, "angle_min_rad", "c32.pointcloud_to_scan");
  result.c32.pointcloud_to_scan.maximum_angle_rad =
    finite_scalar(projection, "angle_max_rad", "c32.pointcloud_to_scan");
  result.c32.pointcloud_to_scan.angle_increment_rad =
    finite_scalar(projection, "angle_increment_rad", "c32.pointcloud_to_scan");
  result.c32.pointcloud_to_scan.scan_time_s =
    finite_scalar(projection, "scan_time_s", "c32.pointcloud_to_scan");
  result.c32.pointcloud_to_scan.minimum_range_m =
    finite_scalar(projection, "range_min_m", "c32.pointcloud_to_scan");
  result.c32.pointcloud_to_scan.maximum_range_m =
    finite_scalar(projection, "range_max_m", "c32.pointcloud_to_scan");
  result.c32.pointcloud_to_scan.use_inf =
    scalar<bool>(projection, "use_inf", "c32.pointcloud_to_scan");
  result.c32.pointcloud_to_scan.inf_epsilon_m =
    finite_scalar(projection, "inf_epsilon_m", "c32.pointcloud_to_scan");
  constexpr double kPi = 3.14159265358979323846;
  if (result.c32.pointcloud_to_scan.minimum_height_m < 0.0 ||
    result.c32.pointcloud_to_scan.minimum_height_m >=
    result.c32.pointcloud_to_scan.maximum_height_m ||
    result.c32.pointcloud_to_scan.transform_tolerance_s < 0.0 ||
    result.c32.pointcloud_to_scan.transform_tolerance_s >
    result.c32.pointcloud_to_scan.scan_time_s ||
    result.c32.pointcloud_to_scan.minimum_angle_rad < -kPi ||
    result.c32.pointcloud_to_scan.maximum_angle_rad > kPi ||
    result.c32.pointcloud_to_scan.minimum_angle_rad >=
    result.c32.pointcloud_to_scan.maximum_angle_rad ||
    result.c32.pointcloud_to_scan.angle_increment_rad <= 0.0 ||
    result.c32.pointcloud_to_scan.angle_increment_rad >
    (result.c32.pointcloud_to_scan.maximum_angle_rad -
    result.c32.pointcloud_to_scan.minimum_angle_rad) ||
    result.c32.pointcloud_to_scan.scan_time_s <= 0.0 ||
    result.c32.pointcloud_to_scan.minimum_range_m <= 0.0 ||
    result.c32.pointcloud_to_scan.minimum_range_m >=
    result.c32.pointcloud_to_scan.maximum_range_m ||
    result.c32.pointcloud_to_scan.inf_epsilon_m < 0.0)
  {
    fail(
      "c32.pointcloud_to_scan",
      "projection timing, angle, height, range, or infinity bounds are inconsistent");
  }
  result.c32.extrinsic = extrinsic(c32, "c32");

  const auto h30 = root["h30_imu"];
  reject_unknown(h30, "h30_imu", {"role", "frame_id", "raw_topic",
    "conditioned_topic", "serial_port", "baud_rate", "serial_runtime",
    "base_xyz_m", "base_rpy_rad",
    "position_status", "insertion_gyro_bias_radps"});
  result.h30_imu.role = scalar<std::string>(h30, "role", "h30_imu");
  if (result.h30_imu.role != "localization_and_motion_feedback") {
    fail("h30_imu.role", "H30 localization role changed");
  }
  result.h30_imu.frame_id = scalar<std::string>(h30, "frame_id", "h30_imu");
  result.h30_imu.raw_topic = scalar<std::string>(h30, "raw_topic", "h30_imu");
  result.h30_imu.conditioned_topic =
    scalar<std::string>(h30, "conditioned_topic", "h30_imu");
  result.h30_imu.serial_port = scalar<std::string>(h30, "serial_port", "h30_imu");
  result.h30_imu.baud_rate = positive_integer(h30, "baud_rate", "h30_imu");
  validate_frame(result.h30_imu.frame_id, "h30_imu.frame_id");
  validate_topic(result.h30_imu.raw_topic, "h30_imu.raw_topic");
  validate_topic(result.h30_imu.conditioned_topic, "h30_imu.conditioned_topic");
  constexpr char kStableSerialPrefix[] = "/dev/serial/by-id/";
  if (result.h30_imu.serial_port.rfind(kStableSerialPrefix, 0U) != 0U ||
    result.h30_imu.serial_port.size() == sizeof(kStableSerialPrefix) - 1U)
  {
    fail("h30_imu.serial_port", "must use a stable /dev/serial/by-id/ path");
  }
  if (result.h30_imu.baud_rate != 460800U) {
    fail("h30_imu.baud_rate", "must remain the verified 460800 baud contract");
  }
  const auto h30_runtime = h30["serial_runtime"];
  reject_unknown(h30_runtime, "h30_imu.serial_runtime", {"enabled", "health_topic",
    "data_bits", "stop_bits", "parity", "flow_control", "poll_period_ms",
    "max_read_bytes_per_cycle", "expected_rate_hz", "source_timeout_s"});
  auto & runtime = result.h30_imu.serial_runtime;
  runtime.enabled = scalar<bool>(h30_runtime, "enabled", "h30_imu.serial_runtime");
  runtime.health_topic =
    scalar<std::string>(h30_runtime, "health_topic", "h30_imu.serial_runtime");
  const auto data_bits =
    positive_integer(h30_runtime, "data_bits", "h30_imu.serial_runtime");
  const auto stop_bits =
    positive_integer(h30_runtime, "stop_bits", "h30_imu.serial_runtime");
  if (data_bits > std::numeric_limits<std::uint8_t>::max() ||
    stop_bits > std::numeric_limits<std::uint8_t>::max())
  {
    fail("h30_imu.serial_runtime", "serial word geometry exceeds uint8 range");
  }
  runtime.data_bits = static_cast<std::uint8_t>(data_bits);
  runtime.stop_bits = static_cast<std::uint8_t>(stop_bits);
  runtime.parity = scalar<std::string>(h30_runtime, "parity", "h30_imu.serial_runtime");
  runtime.flow_control =
    scalar<std::string>(h30_runtime, "flow_control", "h30_imu.serial_runtime");
  const auto poll_period_ms =
    positive_integer(h30_runtime, "poll_period_ms", "h30_imu.serial_runtime");
  runtime.max_read_bytes_per_cycle =
    positive_integer(h30_runtime, "max_read_bytes_per_cycle", "h30_imu.serial_runtime");
  runtime.expected_rate_hz =
    finite_scalar(h30_runtime, "expected_rate_hz", "h30_imu.serial_runtime");
  runtime.source_timeout_s =
    finite_scalar(h30_runtime, "source_timeout_s", "h30_imu.serial_runtime");
  validate_topic(runtime.health_topic, "h30_imu.serial_runtime.health_topic");
  if (runtime.data_bits != 8U || runtime.stop_bits != 1U || runtime.parity != "none" ||
    runtime.flow_control != "none")
  {
    fail("h30_imu.serial_runtime", "must remain the verified 8N1 no-flow-control contract");
  }
  if (poll_period_ms > 1000U || runtime.max_read_bytes_per_cycle > 65536U ||
    runtime.expected_rate_hz < 1.0 || runtime.expected_rate_hz > 1000.0 ||
    runtime.source_timeout_s <= 0.0 || runtime.source_timeout_s > 30.0)
  {
    fail("h30_imu.serial_runtime", "runtime bounds are outside the admitted receive envelope");
  }
  runtime.poll_period_ms = static_cast<std::uint16_t>(poll_period_ms);
  result.h30_imu.extrinsic = extrinsic(h30, "h30_imu");
  result.h30_imu.position_status = scalar<std::string>(h30, "position_status", "h30_imu");
  if (result.h30_imu.position_status.empty()) {
    fail("h30_imu.position_status", "must not be empty");
  }
  result.h30_imu.insertion_gyro_bias_radps =
    vector3(h30, "insertion_gyro_bias_radps", "h30_imu");

  const auto d435i = root["d435i"];
  reject_unknown(d435i, "d435i", {"role", "enabled_during_transport",
    "precision_docking_enabled", "production_pipeline", "frame_id", "color_optical_frame_id",
    "depth_optical_frame_id", "color_image_topic", "color_camera_info_topic",
    "depth_image_topic", "depth_camera_info_topic", "pointcloud_topic", "imu_topic",
    "driver_runtime", "precision_observation", "pallet_detector", "base_xyz_m",
    "base_rpy_rad", "extrinsic_status"});
  result.d435i.role = scalar<std::string>(d435i, "role", "d435i");
  if (result.d435i.role != "pallet_observation_and_optional_near_field_depth") {
    fail("d435i.role", "D435i observation role changed");
  }
  result.d435i.enabled_during_transport =
    scalar<bool>(d435i, "enabled_during_transport", "d435i");
  result.d435i.precision_docking_enabled =
    scalar<bool>(d435i, "precision_docking_enabled", "d435i");
  const auto production_pipeline = d435i["production_pipeline"];
  reject_unknown(production_pipeline, "d435i.production_pipeline", {"enabled"});
  result.d435i.production_pipeline.enabled = scalar<bool>(
    production_pipeline, "enabled", "d435i.production_pipeline");
  result.d435i.frame_id = scalar<std::string>(d435i, "frame_id", "d435i");
  result.d435i.color_optical_frame_id =
    scalar<std::string>(d435i, "color_optical_frame_id", "d435i");
  result.d435i.depth_optical_frame_id =
    scalar<std::string>(d435i, "depth_optical_frame_id", "d435i");
  result.d435i.color_image_topic =
    scalar<std::string>(d435i, "color_image_topic", "d435i");
  result.d435i.color_camera_info_topic =
    scalar<std::string>(d435i, "color_camera_info_topic", "d435i");
  result.d435i.depth_image_topic =
    scalar<std::string>(d435i, "depth_image_topic", "d435i");
  result.d435i.depth_camera_info_topic =
    scalar<std::string>(d435i, "depth_camera_info_topic", "d435i");
  result.d435i.pointcloud_topic = scalar<std::string>(d435i, "pointcloud_topic", "d435i");
  result.d435i.imu_topic = scalar<std::string>(d435i, "imu_topic", "d435i");
  validate_frame(result.d435i.frame_id, "d435i.frame_id");
  validate_frame(result.d435i.color_optical_frame_id, "d435i.color_optical_frame_id");
  validate_frame(result.d435i.depth_optical_frame_id, "d435i.depth_optical_frame_id");
  validate_topic(result.d435i.color_image_topic, "d435i.color_image_topic");
  validate_topic(result.d435i.color_camera_info_topic, "d435i.color_camera_info_topic");
  validate_topic(result.d435i.depth_image_topic, "d435i.depth_image_topic");
  validate_topic(result.d435i.depth_camera_info_topic, "d435i.depth_camera_info_topic");
  validate_topic(result.d435i.pointcloud_topic, "d435i.pointcloud_topic");
  validate_topic(result.d435i.imu_topic, "d435i.imu_topic");

  const auto d435i_runtime = d435i["driver_runtime"];
  reject_unknown(d435i_runtime, "d435i.driver_runtime", {
    "enabled", "camera_namespace", "camera_name", "serial_no", "usb_port_id",
    "device_type", "base_frame_id", "initial_reset", "enable_color", "color_profile",
    "color_format", "enable_depth", "depth_profile", "depth_format", "enable_infra",
    "enable_infra1", "enable_infra2", "enable_gyro", "enable_accel", "unite_imu_method",
    "enable_sync", "publish_tf", "tf_publish_rate_hz", "pointcloud_enabled",
    "pointcloud_stream_filter", "pointcloud_stream_index_filter", "pointcloud_ordered",
    "pointcloud_allow_no_texture_points", "align_depth", "diagnostics_period_s",
    "wait_for_device_timeout_s", "reconnect_timeout_s"});
  auto & d435i_driver = result.d435i.driver_runtime;
  d435i_driver.enabled = scalar<bool>(
    d435i_runtime, "enabled", "d435i.driver_runtime");
  d435i_driver.camera_namespace = scalar<std::string>(
    d435i_runtime, "camera_namespace", "d435i.driver_runtime");
  d435i_driver.camera_name = scalar<std::string>(
    d435i_runtime, "camera_name", "d435i.driver_runtime");
  d435i_driver.serial_no = scalar<std::string>(
    d435i_runtime, "serial_no", "d435i.driver_runtime");
  d435i_driver.usb_port_id = scalar<std::string>(
    d435i_runtime, "usb_port_id", "d435i.driver_runtime");
  d435i_driver.device_type = scalar<std::string>(
    d435i_runtime, "device_type", "d435i.driver_runtime");
  d435i_driver.base_frame_id = scalar<std::string>(
    d435i_runtime, "base_frame_id", "d435i.driver_runtime");
  d435i_driver.initial_reset = scalar<bool>(
    d435i_runtime, "initial_reset", "d435i.driver_runtime");
  d435i_driver.enable_color = scalar<bool>(
    d435i_runtime, "enable_color", "d435i.driver_runtime");
  d435i_driver.color_profile = scalar<std::string>(
    d435i_runtime, "color_profile", "d435i.driver_runtime");
  d435i_driver.color_format = scalar<std::string>(
    d435i_runtime, "color_format", "d435i.driver_runtime");
  d435i_driver.enable_depth = scalar<bool>(
    d435i_runtime, "enable_depth", "d435i.driver_runtime");
  d435i_driver.depth_profile = scalar<std::string>(
    d435i_runtime, "depth_profile", "d435i.driver_runtime");
  d435i_driver.depth_format = scalar<std::string>(
    d435i_runtime, "depth_format", "d435i.driver_runtime");
  d435i_driver.enable_infra = scalar<bool>(
    d435i_runtime, "enable_infra", "d435i.driver_runtime");
  d435i_driver.enable_infra1 = scalar<bool>(
    d435i_runtime, "enable_infra1", "d435i.driver_runtime");
  d435i_driver.enable_infra2 = scalar<bool>(
    d435i_runtime, "enable_infra2", "d435i.driver_runtime");
  d435i_driver.enable_gyro = scalar<bool>(
    d435i_runtime, "enable_gyro", "d435i.driver_runtime");
  d435i_driver.enable_accel = scalar<bool>(
    d435i_runtime, "enable_accel", "d435i.driver_runtime");
  d435i_driver.unite_imu_method = scalar<int>(
    d435i_runtime, "unite_imu_method", "d435i.driver_runtime");
  d435i_driver.enable_sync = scalar<bool>(
    d435i_runtime, "enable_sync", "d435i.driver_runtime");
  d435i_driver.publish_tf = scalar<bool>(
    d435i_runtime, "publish_tf", "d435i.driver_runtime");
  d435i_driver.tf_publish_rate_hz = finite_scalar(
    d435i_runtime, "tf_publish_rate_hz", "d435i.driver_runtime");
  d435i_driver.pointcloud_enabled = scalar<bool>(
    d435i_runtime, "pointcloud_enabled", "d435i.driver_runtime");
  d435i_driver.pointcloud_stream_filter = scalar<int>(
    d435i_runtime, "pointcloud_stream_filter", "d435i.driver_runtime");
  d435i_driver.pointcloud_stream_index_filter = scalar<int>(
    d435i_runtime, "pointcloud_stream_index_filter", "d435i.driver_runtime");
  d435i_driver.pointcloud_ordered = scalar<bool>(
    d435i_runtime, "pointcloud_ordered", "d435i.driver_runtime");
  d435i_driver.pointcloud_allow_no_texture_points = scalar<bool>(
    d435i_runtime, "pointcloud_allow_no_texture_points", "d435i.driver_runtime");
  d435i_driver.align_depth = scalar<bool>(
    d435i_runtime, "align_depth", "d435i.driver_runtime");
  d435i_driver.diagnostics_period_s = finite_scalar(
    d435i_runtime, "diagnostics_period_s", "d435i.driver_runtime");
  d435i_driver.wait_for_device_timeout_s = finite_scalar(
    d435i_runtime, "wait_for_device_timeout_s", "d435i.driver_runtime");
  d435i_driver.reconnect_timeout_s = finite_scalar(
    d435i_runtime, "reconnect_timeout_s", "d435i.driver_runtime");

  validate_frame(d435i_driver.camera_namespace, "d435i.driver_runtime.camera_namespace");
  validate_frame(d435i_driver.camera_name, "d435i.driver_runtime.camera_name");
  validate_frame(d435i_driver.base_frame_id, "d435i.driver_runtime.base_frame_id");
  if (d435i_driver.enabled && d435i_driver.serial_no.empty()) {
    fail(
      "d435i.driver_runtime.serial_no",
      "must identify the installed camera before USB acquisition is enabled");
  }
  if (d435i_driver.camera_namespace != "forklift" ||
    d435i_driver.camera_name != "d435i" || d435i_driver.device_type != "d435i" ||
    d435i_driver.base_frame_id != "link" || d435i_driver.initial_reset ||
    !d435i_driver.enable_color || d435i_driver.color_profile != "0,0,0" ||
    d435i_driver.color_format != "RGB8" || !d435i_driver.enable_depth ||
    d435i_driver.depth_profile != "0,0,0" || d435i_driver.depth_format != "Z16" ||
    d435i_driver.enable_infra || d435i_driver.enable_infra1 ||
    d435i_driver.enable_infra2 || d435i_driver.enable_gyro ||
    d435i_driver.enable_accel || d435i_driver.unite_imu_method != 0 ||
    d435i_driver.enable_sync || !d435i_driver.publish_tf ||
    d435i_driver.tf_publish_rate_hz != 0.0 ||
    d435i_driver.pointcloud_stream_filter != 2 ||
    d435i_driver.pointcloud_stream_index_filter != 0 || d435i_driver.pointcloud_ordered ||
    d435i_driver.pointcloud_allow_no_texture_points || d435i_driver.align_depth ||
    d435i_driver.diagnostics_period_s < 0.0 || d435i_driver.reconnect_timeout_s <= 0.0 ||
    (d435i_driver.wait_for_device_timeout_s != -1.0 &&
    d435i_driver.wait_for_device_timeout_s <= 0.0))
  {
    fail(
      "d435i.driver_runtime",
      "must preserve the reviewed color/depth-only and V2-TF acquisition contract");
  }
  const std::string d435i_prefix = "/" + d435i_driver.camera_namespace + "/" +
    d435i_driver.camera_name;
  if (result.d435i.frame_id != d435i_driver.camera_name + "_" +
    d435i_driver.base_frame_id ||
    result.d435i.color_image_topic != d435i_prefix + "/color/image_raw" ||
    result.d435i.color_camera_info_topic != d435i_prefix + "/color/camera_info" ||
    result.d435i.depth_image_topic != d435i_prefix + "/depth/image_rect_raw" ||
    result.d435i.depth_camera_info_topic != d435i_prefix + "/depth/camera_info" ||
    result.d435i.pointcloud_topic != d435i_prefix + "/depth/color/points" ||
    result.d435i.imu_topic != d435i_prefix + "/imu")
  {
    fail("d435i", "topics and base frame do not match the RealSense namespace contract");
  }
  const auto precision = d435i["precision_observation"];
  reject_unknown(
    precision, "d435i.precision_observation",
    {"input_topic", "output_topic", "expected_frame_id", "source_timeout_s",
      "target_admitted", "desired_face_longitudinal_m", "desired_face_lateral_m",
      "desired_face_yaw_rad", "evidence_status"});
  auto & precision_config = result.d435i.precision_observation;
  precision_config.input_topic = scalar<std::string>(
    precision, "input_topic", "d435i.precision_observation");
  precision_config.output_topic = scalar<std::string>(
    precision, "output_topic", "d435i.precision_observation");
  precision_config.expected_frame_id = scalar<std::string>(
    precision, "expected_frame_id", "d435i.precision_observation");
  precision_config.source_timeout_s = finite_scalar(
    precision, "source_timeout_s", "d435i.precision_observation");
  precision_config.target_admitted = scalar<bool>(
    precision, "target_admitted", "d435i.precision_observation");
  precision_config.desired_face_longitudinal_m = optional_finite_scalar(
    precision, "desired_face_longitudinal_m", "d435i.precision_observation");
  precision_config.desired_face_lateral_m = optional_finite_scalar(
    precision, "desired_face_lateral_m", "d435i.precision_observation");
  precision_config.desired_face_yaw_rad = optional_finite_scalar(
    precision, "desired_face_yaw_rad", "d435i.precision_observation");
  precision_config.evidence_status = scalar<std::string>(
    precision, "evidence_status", "d435i.precision_observation");
  validate_topic(precision_config.input_topic, "d435i.precision_observation.input_topic");
  validate_topic(precision_config.output_topic, "d435i.precision_observation.output_topic");
  validate_frame(
    precision_config.expected_frame_id, "d435i.precision_observation.expected_frame_id");
  if (precision_config.input_topic == precision_config.output_topic) {
    fail("d435i.precision_observation", "input and output topics must be distinct");
  }
  if (precision_config.expected_frame_id != "base_footprint") {
    fail(
      "d435i.precision_observation.expected_frame_id",
      "the reviewed dock-error contract is expressed in base_footprint");
  }
  if (precision_config.source_timeout_s <= 0.0) {
    fail("d435i.precision_observation.source_timeout_s", "must be positive");
  }
  const auto target_value_count =
    static_cast<unsigned>(precision_config.desired_face_longitudinal_m.has_value()) +
    static_cast<unsigned>(precision_config.desired_face_lateral_m.has_value()) +
    static_cast<unsigned>(precision_config.desired_face_yaw_rad.has_value());
  if (target_value_count != 0U && target_value_count != 3U) {
    fail(
      "d435i.precision_observation",
      "desired-face values must be all null or all finite scalars");
  }
  const bool complete_target = target_value_count == 3U;
  if (precision_config.target_admitted != complete_target) {
    fail(
      "d435i.precision_observation",
      "an admitted target requires all three desired-face values; pending values must be null");
  }
  constexpr double kD435iPi = 3.14159265358979323846;
  if (complete_target &&
    (std::abs(*precision_config.desired_face_longitudinal_m) > 10.0 ||
    std::abs(*precision_config.desired_face_lateral_m) > 10.0 ||
    std::abs(*precision_config.desired_face_yaw_rad) > kD435iPi))
  {
    fail("d435i.precision_observation", "desired-face target is outside bounded SI geometry");
  }
  if (precision_config.evidence_status !=
    "detector_chain_ready_extrinsic_and_target_revalidation_required" &&
    precision_config.evidence_status !=
    "target_admitted_extrinsic_revalidation_required" &&
    precision_config.evidence_status != "field_accepted")
  {
    fail(
      "d435i.precision_observation.evidence_status",
      "must be the field-pending or field-accepted precision-observation status");
  }
  const auto detector = d435i["pallet_detector"];
  reject_unknown(
    detector, "d435i.pallet_detector",
    {"input_frame_id", "output_frame_id", "output_topic", "minimum_depth_m", "maximum_depth_m",
      "maximum_abs_lateral_m", "minimum_vertical_m", "maximum_vertical_m",
      "minimum_blue", "blue_to_red_ratio", "blue_to_green_ratio", "lateral_bin_m",
      "nearest_surface_quantile", "minimum_points_per_bin",
      "minimum_expected_fraction_per_bin", "minimum_lateral_bins",
      "minimum_pair_baseline_m", "plane_inlier_band_m", "edge_lower_quantile",
      "edge_upper_quantile", "minimum_points", "maximum_input_points",
      "minimum_visible_width_m", "maximum_residual_std_m"});
  auto & detector_config = result.d435i.pallet_detector;
  detector_config.input_frame_id = scalar<std::string>(
    detector, "input_frame_id", "d435i.pallet_detector");
  detector_config.output_frame_id = scalar<std::string>(
    detector, "output_frame_id", "d435i.pallet_detector");
  detector_config.output_topic = scalar<std::string>(
    detector, "output_topic", "d435i.pallet_detector");
  detector_config.minimum_depth_m = finite_scalar(
    detector, "minimum_depth_m", "d435i.pallet_detector");
  detector_config.maximum_depth_m = finite_scalar(
    detector, "maximum_depth_m", "d435i.pallet_detector");
  detector_config.maximum_abs_lateral_m = finite_scalar(
    detector, "maximum_abs_lateral_m", "d435i.pallet_detector");
  detector_config.minimum_vertical_m = finite_scalar(
    detector, "minimum_vertical_m", "d435i.pallet_detector");
  detector_config.maximum_vertical_m = finite_scalar(
    detector, "maximum_vertical_m", "d435i.pallet_detector");
  const auto minimum_blue = positive_integer(
    detector, "minimum_blue", "d435i.pallet_detector");
  detector_config.blue_to_red_ratio = finite_scalar(
    detector, "blue_to_red_ratio", "d435i.pallet_detector");
  detector_config.blue_to_green_ratio = finite_scalar(
    detector, "blue_to_green_ratio", "d435i.pallet_detector");
  detector_config.lateral_bin_m = finite_scalar(
    detector, "lateral_bin_m", "d435i.pallet_detector");
  detector_config.nearest_surface_quantile = finite_scalar(
    detector, "nearest_surface_quantile", "d435i.pallet_detector");
  detector_config.minimum_points_per_bin = positive_integer(
    detector, "minimum_points_per_bin", "d435i.pallet_detector");
  detector_config.minimum_expected_fraction_per_bin = finite_scalar(
    detector, "minimum_expected_fraction_per_bin", "d435i.pallet_detector");
  detector_config.minimum_lateral_bins = positive_integer(
    detector, "minimum_lateral_bins", "d435i.pallet_detector");
  detector_config.minimum_pair_baseline_m = finite_scalar(
    detector, "minimum_pair_baseline_m", "d435i.pallet_detector");
  detector_config.plane_inlier_band_m = finite_scalar(
    detector, "plane_inlier_band_m", "d435i.pallet_detector");
  detector_config.edge_lower_quantile = finite_scalar(
    detector, "edge_lower_quantile", "d435i.pallet_detector");
  detector_config.edge_upper_quantile = finite_scalar(
    detector, "edge_upper_quantile", "d435i.pallet_detector");
  detector_config.minimum_points = positive_integer(
    detector, "minimum_points", "d435i.pallet_detector");
  detector_config.maximum_input_points = positive_integer(
    detector, "maximum_input_points", "d435i.pallet_detector");
  detector_config.minimum_visible_width_m = finite_scalar(
    detector, "minimum_visible_width_m", "d435i.pallet_detector");
  detector_config.maximum_residual_std_m = finite_scalar(
    detector, "maximum_residual_std_m", "d435i.pallet_detector");
  validate_frame(detector_config.input_frame_id, "d435i.pallet_detector.input_frame_id");
  validate_frame(detector_config.output_frame_id, "d435i.pallet_detector.output_frame_id");
  validate_topic(detector_config.output_topic, "d435i.pallet_detector.output_topic");
  if (detector_config.input_frame_id != result.d435i.depth_optical_frame_id ||
    detector_config.output_frame_id != "base_footprint")
  {
    fail(
      "d435i.pallet_detector",
      "input/output frames must remain the D435i depth optical frame and base_footprint");
  }
  if (minimum_blue > 255U ||
    detector_config.minimum_depth_m <= 0.0 ||
    detector_config.minimum_depth_m >= detector_config.maximum_depth_m ||
    detector_config.maximum_depth_m > 10.0 ||
    detector_config.maximum_abs_lateral_m <= 0.0 ||
    detector_config.minimum_vertical_m >= detector_config.maximum_vertical_m ||
    detector_config.blue_to_red_ratio < 1.0 ||
    detector_config.blue_to_green_ratio < 1.0 ||
    detector_config.lateral_bin_m <= 0.0 ||
    detector_config.lateral_bin_m > detector_config.maximum_abs_lateral_m ||
    detector_config.nearest_surface_quantile <= 0.0 ||
    detector_config.nearest_surface_quantile >= 0.5 ||
    detector_config.minimum_expected_fraction_per_bin <= 0.0 ||
    detector_config.minimum_expected_fraction_per_bin > 1.0 ||
    detector_config.minimum_lateral_bins < 3U ||
    detector_config.minimum_pair_baseline_m <= 0.0 ||
    detector_config.plane_inlier_band_m <= 0.0 ||
    detector_config.edge_lower_quantile < 0.0 ||
    detector_config.edge_lower_quantile >= detector_config.edge_upper_quantile ||
    detector_config.edge_upper_quantile > 1.0 ||
    detector_config.minimum_points < 3U ||
    detector_config.maximum_input_points < detector_config.minimum_points ||
    detector_config.minimum_visible_width_m <= 0.0 ||
    detector_config.minimum_pair_baseline_m >= detector_config.minimum_visible_width_m ||
    detector_config.maximum_residual_std_m <= 0.0 ||
    detector_config.maximum_residual_std_m > detector_config.plane_inlier_band_m)
  {
    fail(
      "d435i.pallet_detector",
      "ROI, colour, plane-fit and quality values are contradictory or outside safe bounds");
  }
  detector_config.minimum_blue = static_cast<std::uint8_t>(minimum_blue);
  result.d435i.extrinsic = extrinsic(d435i, "d435i");
  result.d435i.extrinsic_status = scalar<std::string>(d435i, "extrinsic_status", "d435i");
  if (result.d435i.extrinsic_status != "revalidation_required_before_precision_use" &&
    result.d435i.extrinsic_status != "field_revalidated_for_precision_use")
  {
    fail("d435i.extrinsic_status", "must be field-pending or field-revalidated");
  }

  const bool extrinsic_admitted =
    result.d435i.extrinsic_status == "field_revalidated_for_precision_use";
  const bool evidence_admitted = precision_config.evidence_status == "field_accepted";
  if (evidence_admitted &&
    (!extrinsic_admitted || !precision_config.target_admitted))
  {
    fail(
      "d435i.precision_observation.evidence_status",
      "field acceptance requires the installed extrinsic and desired-face target");
  }
  if (precision_config.input_topic != detector_config.output_topic) {
    fail(
      "d435i.precision_observation.input_topic",
      "must consume the typed pallet-detector output topic");
  }
  if (result.d435i.precision_docking_enabled &&
    (!extrinsic_admitted || !precision_config.target_admitted || !evidence_admitted))
  {
    fail(
      "d435i.precision_docking_enabled",
      "requires accepted extrinsic, desired-face target and observation evidence");
  }
  if (result.d435i.production_pipeline.enabled &&
    (!result.d435i.driver_runtime.enabled ||
    !result.d435i.driver_runtime.pointcloud_enabled ||
    !result.d435i.precision_docking_enabled))
  {
    fail(
      "d435i.production_pipeline.enabled",
      "requires admitted acquisition, point cloud and precision-docking gates");
  }
  if (result.d435i.driver_runtime.pointcloud_enabled &&
    !result.d435i.production_pipeline.enabled)
  {
    fail(
      "d435i.driver_runtime.pointcloud_enabled",
      "may be enabled only by the admitted D435i production pipeline");
  }

  const auto near = root["olei_near_field"];
  reject_unknown(near, "olei_near_field", {"role", "localization_source",
    "global_planning_source", "collision_enabled", "field_acceptance_accepted",
    "udp_runtime", "protocol",
    "source_timeout_s", "stop_distance_m",
    "resume_distance_m", "lateral_stop_distance_m", "lateral_resume_distance_m",
    "resume_clear_duration_s", "vehicle_self_filter_margin_m",
    "target_pallet_exclusion_margin_m", "sensors"});
  auto & output_near = result.olei_near_field;
  output_near.role = scalar<std::string>(near, "role", "olei_near_field");
  if (output_near.role != "near_field_safety_only") {
    fail("olei_near_field.role", "OLEI must remain near-field safety only");
  }
  output_near.localization_source = scalar<bool>(near, "localization_source", "olei_near_field");
  output_near.global_planning_source =
    scalar<bool>(near, "global_planning_source", "olei_near_field");
  output_near.collision_enabled =
    scalar<bool>(near, "collision_enabled", "olei_near_field");
  output_near.field_acceptance_accepted =
    scalar<bool>(near, "field_acceptance_accepted", "olei_near_field");
  if (output_near.localization_source || output_near.global_planning_source) {
    fail("olei_near_field", "OLEI cannot be a localization or global-planning source");
  }
  const auto udp_runtime = near["udp_runtime"];
  reject_unknown(
    udp_runtime, "olei_near_field.udp_runtime",
    {"enabled", "poll_period_ms", "max_datagrams_per_sensor_cycle"});
  output_near.udp_runtime.enabled = scalar<bool>(
    udp_runtime, "enabled", "olei_near_field.udp_runtime");
  output_near.udp_runtime.poll_period_ms = scalar<std::uint16_t>(
    udp_runtime, "poll_period_ms", "olei_near_field.udp_runtime");
  output_near.udp_runtime.max_datagrams_per_sensor_cycle = scalar<std::uint16_t>(
    udp_runtime, "max_datagrams_per_sensor_cycle", "olei_near_field.udp_runtime");
  if (output_near.udp_runtime.poll_period_ms == 0U ||
    output_near.udp_runtime.max_datagrams_per_sensor_cycle == 0U ||
    output_near.udp_runtime.max_datagrams_per_sensor_cycle > 64U)
  {
    fail(
      "olei_near_field.udp_runtime",
      "poll period and bounded per-channel receive budget must be positive; budget must not exceed 64");
  }
  const auto protocol = near["protocol"];
  reject_unknown(
    protocol, "olei_near_field.protocol",
    {"model", "version", "scan_frequency_rpm", "scan_frequency_tolerance_rpm",
      "points_per_scan", "distance_ratio", "range_min_m", "range_max_m", "timestamp_mode"});
  auto & output_protocol = output_near.protocol;
  output_protocol.model = scalar<std::string>(
    protocol, "model", "olei_near_field.protocol");
  output_protocol.version = scalar<std::uint16_t>(
    protocol, "version", "olei_near_field.protocol");
  output_protocol.scan_frequency_rpm = scalar<std::uint16_t>(
    protocol, "scan_frequency_rpm", "olei_near_field.protocol");
  output_protocol.scan_frequency_tolerance_rpm = scalar<std::uint16_t>(
    protocol, "scan_frequency_tolerance_rpm", "olei_near_field.protocol");
  output_protocol.points_per_scan = scalar<std::uint16_t>(
    protocol, "points_per_scan", "olei_near_field.protocol");
  output_protocol.distance_ratio = scalar<std::uint8_t>(
    protocol, "distance_ratio", "olei_near_field.protocol");
  output_protocol.range_min_m = finite_scalar(
    protocol, "range_min_m", "olei_near_field.protocol");
  output_protocol.range_max_m = finite_scalar(
    protocol, "range_max_m", "olei_near_field.protocol");
  output_protocol.timestamp_mode = scalar<std::string>(
    protocol, "timestamp_mode", "olei_near_field.protocol");
  if (output_protocol.model != "VBD1-10" || output_protocol.version != 2U ||
    output_protocol.scan_frequency_rpm != 900U ||
    output_protocol.scan_frequency_tolerance_rpm != 15U ||
    output_protocol.points_per_scan != 1800U ||
    output_protocol.distance_ratio != 1U ||
    output_protocol.range_min_m != 0.20 || output_protocol.range_max_m != 10.0 ||
    output_protocol.timestamp_mode != "uptime_ms")
  {
    fail(
      "olei_near_field.protocol",
      "must match the reviewed VBD1-10 protocol-v2 900 +/- 15 RPM LaserScan contract");
  }
  output_near.source_timeout_s = finite_scalar(near, "source_timeout_s", "olei_near_field");
  output_near.stop_distance_m = finite_scalar(near, "stop_distance_m", "olei_near_field");
  output_near.resume_distance_m = finite_scalar(near, "resume_distance_m", "olei_near_field");
  output_near.lateral_stop_distance_m =
    finite_scalar(near, "lateral_stop_distance_m", "olei_near_field");
  output_near.lateral_resume_distance_m =
    finite_scalar(near, "lateral_resume_distance_m", "olei_near_field");
  output_near.resume_clear_duration_s =
    finite_scalar(near, "resume_clear_duration_s", "olei_near_field");
  output_near.vehicle_self_filter_margin_m =
    finite_scalar(near, "vehicle_self_filter_margin_m", "olei_near_field");
  output_near.target_pallet_exclusion_margin_m =
    finite_scalar(near, "target_pallet_exclusion_margin_m", "olei_near_field");
  if (output_near.source_timeout_s <= 0.0 || output_near.stop_distance_m <= 0.0 ||
    output_near.stop_distance_m >= output_near.resume_distance_m ||
    output_near.lateral_stop_distance_m <= 0.0 ||
    output_near.lateral_stop_distance_m >= output_near.lateral_resume_distance_m ||
    output_near.resume_clear_duration_s <= 0.0 ||
    output_near.vehicle_self_filter_margin_m < 0.0 ||
    output_near.target_pallet_exclusion_margin_m < 0.0 ||
    output_near.target_pallet_exclusion_margin_m > 0.25)
  {
    fail("olei_near_field", "timeouts/distances must be positive and resume thresholds exceed stop thresholds");
  }
  if (static_cast<double>(output_near.udp_runtime.poll_period_ms) / 1000.0 >=
    output_near.source_timeout_s)
  {
    fail(
      "olei_near_field.udp_runtime.poll_period_ms",
      "must be shorter than the OLEI source timeout");
  }

  const auto sensors = near["sensors"];
  require_sequence(sensors, "olei_near_field.sensors", 3U);
  for (std::size_t index = 0; index < sensors.size(); ++index) {
    const std::string path = "olei_near_field.sensors[" + std::to_string(index) + "]";
    const auto node = sensors[index];
    reject_unknown(node, path, {"name", "device_ip", "destination_ip", "destination_port",
      "frame_id", "topic", "health_topic", "base_xyz_m", "base_rpy_rad", "inverted",
      "fixed_echo_sectors_deg_m", "fixed_echo_boxes_base_m"});
    OleiSensorConfig sensor;
    sensor.name = scalar<std::string>(node, "name", path);
    sensor.network.device_ip = scalar<std::string>(node, "device_ip", path);
    sensor.network.destination_ip = scalar<std::string>(node, "destination_ip", path);
    sensor.network.destination_ports = {port(node, "destination_port", path)};
    sensor.frame_id = scalar<std::string>(node, "frame_id", path);
    sensor.topic = scalar<std::string>(node, "topic", path);
    sensor.health_topic = scalar<std::string>(node, "health_topic", path);
    validate_frame(sensor.frame_id, path + ".frame_id");
    validate_topic(sensor.topic, path + ".topic");
    validate_topic(sensor.health_topic, path + ".health_topic");
    sensor.extrinsic = extrinsic(node, path);
    sensor.inverted = scalar<bool>(node, "inverted", path);
    sensor.fixed_echo_sectors =
      echo_sectors(node["fixed_echo_sectors_deg_m"], path + ".fixed_echo_sectors_deg_m");
    sensor.fixed_echo_boxes_base =
      echo_boxes(node["fixed_echo_boxes_base_m"], path + ".fixed_echo_boxes_base_m");
    output_near.sensors.push_back(std::move(sensor));
  }

  std::vector<std::string> names;
  std::vector<std::string> devices{result.c32.network.device_ip};
  std::vector<std::string> frames{
    result.c32.frame_id, result.c32.scan_frame_id, result.h30_imu.frame_id,
    result.d435i.frame_id, result.d435i.color_optical_frame_id,
    result.d435i.depth_optical_frame_id};
  std::vector<std::string> topics{
    result.c32.raw_pointcloud_topic, result.c32.filtered_pointcloud_topic,
    result.c32.scan_ground_filter.output_topic,
    result.c32.scan_topic, result.h30_imu.raw_topic, result.h30_imu.conditioned_topic,
    result.h30_imu.serial_runtime.health_topic,
    result.d435i.color_image_topic, result.d435i.color_camera_info_topic,
    result.d435i.depth_image_topic, result.d435i.depth_camera_info_topic,
    result.d435i.pointcloud_topic, result.d435i.imu_topic,
    result.d435i.precision_observation.input_topic,
    result.d435i.precision_observation.output_topic};
  std::vector<std::uint16_t> ports = result.c32.network.destination_ports;
  require_member(result.c32.network.device_ip, "c32.device_ip", declared_subnet);
  require_member(result.c32.network.destination_ip, "c32.destination_ip", declared_subnet);
  if (result.c32.network.device_ip == result.c32.network.destination_ip ||
    result.c32.network.destination_ip != result.jetson_ip)
  {
    fail("c32", "device and destination must differ; destination must equal network.jetson_ip");
  }
  for (const auto & sensor : output_near.sensors) {
    const auto path = "olei_near_field.sensors." + sensor.name;
    names.push_back(sensor.name);
    devices.push_back(sensor.network.device_ip);
    frames.push_back(sensor.frame_id);
    topics.push_back(sensor.topic);
    topics.push_back(sensor.health_topic);
    ports.push_back(sensor.network.destination_ports.front());
    require_member(sensor.network.device_ip, path + ".device_ip", declared_subnet);
    require_member(sensor.network.destination_ip, path + ".destination_ip", declared_subnet);
    if (sensor.network.device_ip == sensor.network.destination_ip ||
      sensor.network.destination_ip != result.jetson_ip)
    {
      fail(path, "device and destination must differ; destination must equal network.jetson_ip");
    }
  }
  require_unique(names, "olei_near_field.sensors.name");
  const std::set<std::string> required_names{"front_left", "front_right", "fork"};
  if (std::set<std::string>(names.begin(), names.end()) != required_names) {
    fail("olei_near_field.sensors.name", "must be exactly front_left, front_right, and fork");
  }
  require_unique(devices, "sensor device_ip");
  require_unique(frames, "sensor frame_id");
  require_unique(topics, "sensor topic");
  require_unique(ports, "sensor destination UDP port");

  if (result.bringup.field_acceptance_accepted &&
    (!result.bringup.aggregate_runtime_enabled ||
    !result.c32.driver_runtime.enabled ||
    !result.c32.pointcloud_to_scan.enabled ||
    !result.h30_imu.serial_runtime.enabled ||
    !result.olei_near_field.udp_runtime.enabled))
  {
    fail(
      "bringup.field_acceptance_accepted",
      "requires admitted aggregate, C32 driver/filter/scan, H30 and all-three-OLEI runtimes");
  }

  result.static_transforms.push_back({result.c32.frame_id, result.c32.extrinsic});
  // The projected LaserScan frame is ground-aligned at the C32 XY origin so
  // height filtering uses vehicle-ground metres without tilting the scan.
  BaseExtrinsic scan_extrinsic = result.c32.extrinsic;
  scan_extrinsic.xyz_m[2] = 0.0;
  scan_extrinsic.rpy_rad[0] = 0.0;
  scan_extrinsic.rpy_rad[1] = 0.0;
  result.static_transforms.push_back({result.c32.scan_frame_id, scan_extrinsic});
  result.static_transforms.push_back({result.h30_imu.frame_id, result.h30_imu.extrinsic});
  // RealSense owns its optical-frame subtree; publishing only the reviewed
  // base mount avoids duplicate TF authorities for the optical frames.
  result.static_transforms.push_back({result.d435i.frame_id, result.d435i.extrinsic});
  for (const auto & sensor : output_near.sensors) {
    result.static_transforms.push_back({sensor.frame_id, sensor.extrinsic});
  }
  return result;
}

}  // namespace

SensorConfiguration parse_sensor_configuration_file(const std::string & path)
{
  try {
    return parse(YAML::LoadFile(path));
  } catch (const std::invalid_argument &) {
    throw;
  } catch (const YAML::Exception & error) {
    throw std::invalid_argument(path + ": YAML parse failed: " + error.what());
  }
}

SensorConfiguration parse_sensor_configuration_text(const std::string & text)
{
  try {
    return parse(YAML::Load(text));
  } catch (const std::invalid_argument &) {
    throw;
  } catch (const YAML::Exception & error) {
    throw std::invalid_argument(std::string("sensor YAML parse failed: ") + error.what());
  }
}

}  // namespace tjy_forklift_sensors
