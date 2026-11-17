#ifndef TJY_FORKLIFT_SENSORS__OLEI_V2_DECODER_HPP_
#define TJY_FORKLIFT_SENSORS__OLEI_V2_DECODER_HPP_

#include <array>
#include <chrono>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include <builtin_interfaces/msg/time.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

#include "tjy_forklift_sensors/sensor_config.hpp"

namespace tjy_forklift_sensors
{

// VBD1-10 protocol v2 is little-endian. The wire header is exactly 40 bytes;
// every following point is angle/distance/intensity/reserved as four uint16s.
// These are protocol facts rather than field-tunable values.
struct OleiV2PacketHeader
{
  std::uint32_t magic{};
  std::uint16_t wire_version{};
  std::uint8_t distance_ratio{};
  std::array<std::uint8_t, 3> brand{};
  std::string model;
  std::uint16_t internal_version{};
  std::uint16_t hardware_version{};
  std::uint16_t software_version{};
  std::uint32_t device_uptime_ms{};
  std::uint16_t scan_frequency_rpm{};
  bool reverse_rotation{};
  std::uint8_t safe_status{};
  std::uint8_t error_status{};
  std::uint32_t status_flags{};
};

struct OleiV2Point
{
  // angle_raw is hundredths of a degree plus the protocol's -180 degree
  // LaserScan offset. distance_raw is scaled by the header ratio in mm.
  std::uint16_t angle_raw{};
  std::uint16_t distance_raw{};
  std::uint16_t intensity_raw{};
};

struct OleiV2Packet
{
  OleiV2PacketHeader header;
  std::vector<OleiV2Point> points;
};

enum class OleiV2RejectReason
{
  kNone,
  kPacketTooShort,
  kPacketLength,
  kMagic,
  kVersion,
  kModel,
  kDistanceRatio,
  kScanFrequency,
  kDeviceError,
  kPointCount,
  kAngleBounds,
  kAngleStep,
  kPacketSequence,
  kSourceStamp,
  kSourceStampRegression,
  kDeviceTimeRegression,
  kSteadyClockRegression,
  kScanTimeout,
  kRevisionExhausted,
};

struct OleiV2PacketDecodeResult
{
  std::optional<OleiV2Packet> packet;
  OleiV2RejectReason reason{OleiV2RejectReason::kNone};
  std::string detail;
};

// Stateless, offline-safe datagram parsing. It performs no socket, ROS graph,
// sensor or vehicle I/O and never reads the legacy workspace at runtime.
OleiV2PacketDecodeResult decode_olei_v2_datagram(
  const std::vector<std::uint8_t> & datagram,
  const OleiV2ProtocolConfig & config);

enum class OleiV2AssemblyState
{
  kSynchronizing,
  kCollecting,
  kScanReady,
  kFault,
};

struct OleiV2ScanResult
{
  OleiV2AssemblyState state{OleiV2AssemblyState::kSynchronizing};
  OleiV2RejectReason reason{OleiV2RejectReason::kNone};
  std::string detail;
  std::uint64_t scan_revision{};
  std::optional<sensor_msgs::msg::LaserScan> scan;
};

// The v2 header has no packet counter. Sequence integrity is therefore proven
// by the explicit 0.01-degree point indices: a scan is published only after all
// configured indices arrive exactly once, in order, from 0 through 35980.
// A forward gap discards the revolution and waits for a new complete scan;
// it cannot renew scan freshness. Malformed packets, overlapping nonzero
// indices and clock contradictions still fault the instance.
class OleiV2ScanAssembler final
{
public:
  using Clock = std::chrono::steady_clock;
  using TimePoint = Clock::time_point;

  OleiV2ScanAssembler(
    OleiV2ProtocolConfig protocol, OleiSensorConfig sensor,
    std::chrono::steady_clock::duration source_timeout);

  OleiV2ScanResult consume(
    const std::vector<std::uint8_t> & datagram,
    const builtin_interfaces::msg::Time & source_received_stamp,
    TimePoint received_at);

  bool fault_latched() const noexcept;
  OleiV2ScanResult status() const;
  const OleiSensorConfig & sensor_config() const noexcept;

private:
  OleiV2ScanResult fault(OleiV2RejectReason reason, const char * detail);
  OleiV2ScanResult make_status(OleiV2AssemblyState state, const char * detail) const;
  bool observe_times(
    const OleiV2Packet & packet,
    const builtin_interfaces::msg::Time & source_received_stamp,
    TimePoint received_at);
  sensor_msgs::msg::LaserScan finish_scan() const;

  const OleiV2ProtocolConfig protocol_;
  const OleiSensorConfig sensor_;
  const std::chrono::steady_clock::duration source_timeout_;
  std::vector<OleiV2Point> points_;
  builtin_interfaces::msg::Time first_source_stamp_;
  TimePoint first_received_at_{};
  TimePoint last_received_at_{};
  std::int64_t last_source_stamp_ns_{};
  std::uint32_t last_device_uptime_ms_{};
  std::uint32_t first_device_uptime_ms_{};
  std::uint16_t next_angle_raw_{};
  std::uint64_t scan_revision_{};
  OleiV2RejectReason fault_reason_{OleiV2RejectReason::kNone};
  std::string fault_detail_;
  bool clock_observed_{false};
  bool source_stamp_observed_{false};
  bool device_time_observed_{false};
  bool boundary_acquired_{false};
  bool collecting_{false};
};

const char * olei_v2_reject_reason_name(OleiV2RejectReason reason) noexcept;

}  // namespace tjy_forklift_sensors

#endif  // TJY_FORKLIFT_SENSORS__OLEI_V2_DECODER_HPP_
