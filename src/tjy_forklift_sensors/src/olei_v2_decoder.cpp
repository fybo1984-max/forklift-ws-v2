#include "tjy_forklift_sensors/olei_v2_decoder.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace tjy_forklift_sensors
{
namespace
{

constexpr std::size_t kHeaderSize = 40U;
constexpr std::size_t kPointSize = 8U;
constexpr std::uint32_t kMagic = 0xFEF0010FU;
constexpr std::uint32_t kRawAngleCircle = 36000U;
constexpr double kMillimetresToMetres = 0.001;
constexpr double kPi = 3.14159265358979323846;
constexpr std::int64_t kNanosecondsPerSecond = 1000000000LL;

std::uint16_t little_u16(
  const std::vector<std::uint8_t> & bytes, std::size_t offset) noexcept
{
  return static_cast<std::uint16_t>(bytes[offset]) |
         static_cast<std::uint16_t>(
    static_cast<std::uint16_t>(bytes[offset + 1U]) << 8U);
}

std::uint32_t little_u32(
  const std::vector<std::uint8_t> & bytes, std::size_t offset) noexcept
{
  return static_cast<std::uint32_t>(bytes[offset]) |
         (static_cast<std::uint32_t>(bytes[offset + 1U]) << 8U) |
         (static_cast<std::uint32_t>(bytes[offset + 2U]) << 16U) |
         (static_cast<std::uint32_t>(bytes[offset + 3U]) << 24U);
}

std::optional<std::string> fixed_string(
  const std::vector<std::uint8_t> & bytes, std::size_t offset,
  std::size_t size)
{
  std::size_t length = 0U;
  while (length < size && bytes[offset + length] != 0U) {
    ++length;
  }
  for (std::size_t index = length; index < size; ++index) {
    if (bytes[offset + index] != 0U) {
      return std::nullopt;
    }
  }
  return std::string(
    reinterpret_cast<const char *>(bytes.data() + offset), length);
}

OleiV2PacketDecodeResult rejected(
  OleiV2RejectReason reason, const char * detail)
{
  return {std::nullopt, reason, detail};
}

std::int64_t stamp_nanoseconds(
  const builtin_interfaces::msg::Time & stamp) noexcept
{
  if (stamp.sec < 0 || stamp.nanosec >= static_cast<std::uint32_t>(kNanosecondsPerSecond)) {
    return -1;
  }
  return static_cast<std::int64_t>(stamp.sec) * kNanosecondsPerSecond +
         static_cast<std::int64_t>(stamp.nanosec);
}

std::uint16_t raw_angle_step(const OleiV2ProtocolConfig & config) noexcept
{
  if (config.points_per_scan == 0U ||
    kRawAngleCircle % config.points_per_scan != 0U)
  {
    return 0U;
  }
  return static_cast<std::uint16_t>(kRawAngleCircle / config.points_per_scan);
}

bool valid_protocol_config(const OleiV2ProtocolConfig & config) noexcept
{
  return config.model == "VBD1-10" && config.version == 2U &&
         config.scan_frequency_rpm == 900U &&
         config.scan_frequency_tolerance_rpm == 15U &&
         config.points_per_scan == 1800U &&
         config.distance_ratio == 1U && std::isfinite(config.range_min_m) &&
         std::isfinite(config.range_max_m) && config.range_min_m == 0.20 &&
         config.range_max_m == 10.0 && config.timestamp_mode == "uptime_ms" &&
         raw_angle_step(config) != 0U;
}

}  // namespace

OleiV2PacketDecodeResult decode_olei_v2_datagram(
  const std::vector<std::uint8_t> & datagram,
  const OleiV2ProtocolConfig & config)
{
  if (!valid_protocol_config(config)) {
    return rejected(
      OleiV2RejectReason::kVersion,
      "decoder configuration is outside the reviewed VBD1-10 v2 contract");
  }
  if (datagram.size() < kHeaderSize + kPointSize) {
    return rejected(OleiV2RejectReason::kPacketTooShort, "datagram has no complete point");
  }
  const std::size_t payload_size = datagram.size() - kHeaderSize;
  if (payload_size % kPointSize != 0U) {
    return rejected(
      OleiV2RejectReason::kPacketLength,
      "payload is not an exact sequence of 8-byte v2 points");
  }
  const std::size_t point_count = payload_size / kPointSize;
  if (point_count == 0U || point_count > config.points_per_scan) {
    return rejected(
      OleiV2RejectReason::kPointCount,
      "datagram point count is empty or exceeds one configured scan");
  }

  OleiV2Packet packet;
  auto & header = packet.header;
  header.magic = little_u32(datagram, 0U);
  header.wire_version = little_u16(datagram, 4U);
  header.distance_ratio = datagram[6U];
  std::copy_n(datagram.begin() + 7, header.brand.size(), header.brand.begin());
  const auto model = fixed_string(datagram, 10U, 12U);
  if (!model.has_value()) {
    return rejected(OleiV2RejectReason::kModel, "model field has nonzero bytes after NUL");
  }
  header.model = *model;
  header.internal_version = little_u16(datagram, 22U);
  header.hardware_version = little_u16(datagram, 24U);
  header.software_version = little_u16(datagram, 26U);
  header.device_uptime_ms = little_u32(datagram, 28U);
  const std::uint16_t frequency = little_u16(datagram, 32U);
  header.scan_frequency_rpm = frequency & 0x7FFFU;
  header.reverse_rotation = (frequency & 0x8000U) != 0U;
  header.safe_status = datagram[34U];
  header.error_status = datagram[35U];
  header.status_flags = little_u32(datagram, 36U);

  if (header.magic != kMagic) {
    return rejected(OleiV2RejectReason::kMagic, "v2 magic does not match 0xFEF0010F");
  }
  const auto expected_wire_version = static_cast<std::uint16_t>(config.version << 8U);
  if (header.wire_version != expected_wire_version) {
    return rejected(OleiV2RejectReason::kVersion, "wire version does not match protocol v2");
  }
  if (header.model != config.model) {
    return rejected(OleiV2RejectReason::kModel, "commercial model is not VBD1-10");
  }
  if (header.distance_ratio != config.distance_ratio) {
    return rejected(
      OleiV2RejectReason::kDistanceRatio,
      "distance ratio differs from the field-verified millimetre scale");
  }
  const auto frequency_error = header.scan_frequency_rpm > config.scan_frequency_rpm ?
    header.scan_frequency_rpm - config.scan_frequency_rpm :
    config.scan_frequency_rpm - header.scan_frequency_rpm;
  if (frequency_error > config.scan_frequency_tolerance_rpm) {
    return rejected(
      OleiV2RejectReason::kScanFrequency,
      "packet scan frequency is outside the sensors.yaml tolerance");
  }
  if (header.error_status != 0U) {
    return rejected(OleiV2RejectReason::kDeviceError, "device error status is nonzero");
  }

  const std::uint16_t step = raw_angle_step(config);
  const std::uint16_t maximum_angle = static_cast<std::uint16_t>(
    kRawAngleCircle - step);
  packet.points.reserve(point_count);
  std::uint16_t previous_angle = 0U;
  for (std::size_t index = 0U; index < point_count; ++index) {
    const std::size_t offset = kHeaderSize + index * kPointSize;
    OleiV2Point point{
      little_u16(datagram, offset),
      little_u16(datagram, offset + 2U),
      little_u16(datagram, offset + 4U)};
    if (point.angle_raw > maximum_angle || point.angle_raw % step != 0U) {
      return rejected(
        OleiV2RejectReason::kAngleBounds,
        "point angle is outside or off-grid for the configured scan");
    }
    if (index > 0U && static_cast<std::uint32_t>(previous_angle) + step != point.angle_raw) {
      return rejected(
        OleiV2RejectReason::kAngleStep,
        "point angles are duplicated, missing or out of order inside the datagram");
    }
    previous_angle = point.angle_raw;
    packet.points.push_back(point);
  }
  return {std::move(packet), OleiV2RejectReason::kNone, "accepted"};
}

OleiV2ScanAssembler::OleiV2ScanAssembler(
  OleiV2ProtocolConfig protocol, OleiSensorConfig sensor,
  std::chrono::steady_clock::duration source_timeout)
: protocol_(std::move(protocol)),
  sensor_(std::move(sensor)),
  source_timeout_(source_timeout)
{
  if (!valid_protocol_config(protocol_) || sensor_.frame_id.empty() ||
    sensor_.topic.empty() || source_timeout_ <= Clock::duration::zero())
  {
    throw std::invalid_argument("OLEI v2 scan assembler configuration is invalid");
  }
  points_.reserve(protocol_.points_per_scan);
}

OleiV2ScanResult OleiV2ScanAssembler::consume(
  const std::vector<std::uint8_t> & datagram,
  const builtin_interfaces::msg::Time & source_received_stamp,
  TimePoint received_at)
{
  if (fault_latched()) {
    return make_status(OleiV2AssemblyState::kFault, fault_detail_.c_str());
  }
  const auto decoded = decode_olei_v2_datagram(datagram, protocol_);
  if (!decoded.packet.has_value()) {
    return fault(decoded.reason, decoded.detail.c_str());
  }
  const auto & packet = *decoded.packet;
  if (!observe_times(packet, source_received_stamp, received_at)) {
    return make_status(OleiV2AssemblyState::kFault, fault_detail_.c_str());
  }

  const std::uint16_t step = raw_angle_step(protocol_);
  const std::uint16_t first_angle = packet.points.front().angle_raw;
  if (!collecting_) {
    if (first_angle != 0U) {
      return make_status(
        OleiV2AssemblyState::kSynchronizing,
        "waiting for the first complete scan boundary");
    }
    if (boundary_acquired_ && packet.header.device_uptime_ms <= first_device_uptime_ms_) {
      return fault(
        OleiV2RejectReason::kDeviceTimeRegression,
        "new scan did not advance the device uptime");
    }
    boundary_acquired_ = true;
    collecting_ = true;
    points_.clear();
    first_source_stamp_ = source_received_stamp;
    first_received_at_ = received_at;
    first_device_uptime_ms_ = packet.header.device_uptime_ms;
    next_angle_raw_ = 0U;
  }

  if (first_angle != next_angle_raw_) {
    if (first_angle == 0U || first_angle > next_angle_raw_) {
      // UDP loss invalidates this revolution, not the sensor lifetime. Never
      // publish partial rays or join across a missing zero-angle boundary;
      // recovery requires a later complete scan with the existing time checks.
      collecting_ = false;
      points_.clear();
      next_angle_raw_ = 0U;
      return make_status(
        OleiV2AssemblyState::kSynchronizing,
        "packet gap; waiting for the next complete zero-angle scan");
    }
    return fault(
      OleiV2RejectReason::kPacketSequence,
      "datagram did not continue at the next expected point index");
  }
  const auto source_elapsed = std::chrono::nanoseconds(
    stamp_nanoseconds(source_received_stamp) - stamp_nanoseconds(first_source_stamp_));
  const auto device_elapsed = std::chrono::milliseconds(
    packet.header.device_uptime_ms - first_device_uptime_ms_);
  if (received_at - first_received_at_ >= source_timeout_ ||
    source_elapsed >= source_timeout_ || device_elapsed >= source_timeout_)
  {
    // 调度延迟或短暂丢包只会使当前一圈不完整，不能永久停掉这台近场雷达。
    // 丢弃半圈并重新等待0°边界；来源、协议、时钟回退等矛盾仍走fault路径。
    boundary_acquired_ = false;
    collecting_ = false;
    points_.clear();
    next_angle_raw_ = 0U;
    return make_status(
      OleiV2AssemblyState::kSynchronizing,
      "partial scan expired; waiting for the next zero-angle boundary");
  }

  points_.insert(points_.end(), packet.points.begin(), packet.points.end());
  const std::uint32_t next = static_cast<std::uint32_t>(packet.points.back().angle_raw) + step;
  next_angle_raw_ = next >= kRawAngleCircle ? 0U : static_cast<std::uint16_t>(next);
  if (points_.size() < protocol_.points_per_scan) {
    return make_status(OleiV2AssemblyState::kCollecting, "collecting ordered scan packets");
  }
  if (points_.size() != protocol_.points_per_scan || next_angle_raw_ != 0U) {
    return fault(
      OleiV2RejectReason::kPointCount,
      "completed angle cycle does not contain exactly one configured scan");
  }
  if (scan_revision_ == std::numeric_limits<std::uint64_t>::max()) {
    return fault(OleiV2RejectReason::kRevisionExhausted, "scan revision exhausted");
  }

  OleiV2ScanResult result;
  result.state = OleiV2AssemblyState::kScanReady;
  result.detail = "complete canonical LaserScan";
  result.scan_revision = ++scan_revision_;
  result.scan = finish_scan();
  collecting_ = false;
  points_.clear();
  return result;
}

bool OleiV2ScanAssembler::fault_latched() const noexcept
{
  return fault_reason_ != OleiV2RejectReason::kNone;
}

OleiV2ScanResult OleiV2ScanAssembler::status() const
{
  if (fault_latched()) {
    return make_status(OleiV2AssemblyState::kFault, fault_detail_.c_str());
  }
  return make_status(
    collecting_ ? OleiV2AssemblyState::kCollecting : OleiV2AssemblyState::kSynchronizing,
    collecting_ ? "collecting ordered scan packets" : "waiting for scan boundary");
}

const OleiSensorConfig & OleiV2ScanAssembler::sensor_config() const noexcept
{
  return sensor_;
}

OleiV2ScanResult OleiV2ScanAssembler::fault(
  OleiV2RejectReason reason, const char * detail)
{
  fault_reason_ = reason;
  fault_detail_ = detail;
  collecting_ = false;
  points_.clear();
  return make_status(OleiV2AssemblyState::kFault, fault_detail_.c_str());
}

OleiV2ScanResult OleiV2ScanAssembler::make_status(
  OleiV2AssemblyState state, const char * detail) const
{
  OleiV2ScanResult result;
  result.state = state;
  result.reason = fault_latched() ? fault_reason_ : OleiV2RejectReason::kNone;
  result.detail = detail;
  result.scan_revision = scan_revision_;
  return result;
}

bool OleiV2ScanAssembler::observe_times(
  const OleiV2Packet & packet,
  const builtin_interfaces::msg::Time & source_received_stamp,
  TimePoint received_at)
{
  if (clock_observed_ && received_at < last_received_at_) {
    static_cast<void>(fault(
        OleiV2RejectReason::kSteadyClockRegression, "steady receive clock regressed"));
    return false;
  }
  const auto source_ns = stamp_nanoseconds(source_received_stamp);
  if (source_ns <= 0) {
    static_cast<void>(fault(
        OleiV2RejectReason::kSourceStamp, "source receive stamp is invalid or zero"));
    return false;
  }
  if (source_stamp_observed_ && source_ns <= last_source_stamp_ns_) {
    static_cast<void>(fault(
        OleiV2RejectReason::kSourceStampRegression,
        "source receive stamp did not advance for a new datagram"));
    return false;
  }
  if (device_time_observed_ && packet.header.device_uptime_ms < last_device_uptime_ms_) {
    static_cast<void>(fault(
        OleiV2RejectReason::kDeviceTimeRegression, "device uptime regressed"));
    return false;
  }
  last_received_at_ = received_at;
  last_source_stamp_ns_ = source_ns;
  last_device_uptime_ms_ = packet.header.device_uptime_ms;
  clock_observed_ = true;
  source_stamp_observed_ = true;
  device_time_observed_ = true;
  return true;
}

sensor_msgs::msg::LaserScan OleiV2ScanAssembler::finish_scan() const
{
  sensor_msgs::msg::LaserScan output;
  output.header.stamp = first_source_stamp_;
  output.header.frame_id = sensor_.frame_id;
  output.angle_min = static_cast<float>(-kPi);
  output.angle_increment = static_cast<float>(2.0 * kPi / protocol_.points_per_scan);
  output.angle_max = output.angle_min +
    static_cast<float>(protocol_.points_per_scan - 1U) * output.angle_increment;
  output.scan_time = static_cast<float>(60.0 / protocol_.scan_frequency_rpm);
  output.time_increment = output.scan_time / static_cast<float>(protocol_.points_per_scan);
  output.range_min = static_cast<float>(protocol_.range_min_m);
  output.range_max = static_cast<float>(protocol_.range_max_m);
  output.ranges.reserve(points_.size());
  output.intensities.reserve(points_.size());
  for (const auto & point : points_) {
    const double range_m = static_cast<double>(point.distance_raw) *
      static_cast<double>(protocol_.distance_ratio) * kMillimetresToMetres;
    if (point.distance_raw == 0U || range_m < protocol_.range_min_m ||
      range_m > protocol_.range_max_m)
    {
      output.ranges.push_back(std::numeric_limits<float>::infinity());
    } else {
      output.ranges.push_back(static_cast<float>(range_m));
    }
    output.intensities.push_back(static_cast<float>(point.intensity_raw));
  }
  if (sensor_.inverted) {
    // The installed upside-down sensors reverse sample order while retaining
    // REP-103 increasing LaserScan angles. This matches the field-validated
    // masks and must not be repeated by the downstream safety adapter.
    std::reverse(output.ranges.begin(), output.ranges.end());
    std::reverse(output.intensities.begin(), output.intensities.end());
  }
  return output;
}

const char * olei_v2_reject_reason_name(OleiV2RejectReason reason) noexcept
{
  switch (reason) {
    case OleiV2RejectReason::kNone: return "none";
    case OleiV2RejectReason::kPacketTooShort: return "packet_too_short";
    case OleiV2RejectReason::kPacketLength: return "packet_length";
    case OleiV2RejectReason::kMagic: return "magic";
    case OleiV2RejectReason::kVersion: return "version";
    case OleiV2RejectReason::kModel: return "model";
    case OleiV2RejectReason::kDistanceRatio: return "distance_ratio";
    case OleiV2RejectReason::kScanFrequency: return "scan_frequency";
    case OleiV2RejectReason::kDeviceError: return "device_error";
    case OleiV2RejectReason::kPointCount: return "point_count";
    case OleiV2RejectReason::kAngleBounds: return "angle_bounds";
    case OleiV2RejectReason::kAngleStep: return "angle_step";
    case OleiV2RejectReason::kPacketSequence: return "packet_sequence";
    case OleiV2RejectReason::kSourceStamp: return "source_stamp";
    case OleiV2RejectReason::kSourceStampRegression: return "source_stamp_regression";
    case OleiV2RejectReason::kDeviceTimeRegression: return "device_time_regression";
    case OleiV2RejectReason::kSteadyClockRegression: return "steady_clock_regression";
    case OleiV2RejectReason::kScanTimeout: return "scan_timeout";
    case OleiV2RejectReason::kRevisionExhausted: return "revision_exhausted";
  }
  return "unknown";
}

}  // namespace tjy_forklift_sensors
