#ifndef TJY_FORKLIFT_SENSORS__OLEI_UDP_RUNTIME_HPP_
#define TJY_FORKLIFT_SENSORS__OLEI_UDP_RUNTIME_HPP_

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <builtin_interfaces/msg/time.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

#include "tjy_forklift_sensors/olei_v2_decoder.hpp"
#include "tjy_forklift_sensors/sensor_config.hpp"

namespace tjy_forklift_sensors
{

// A datagram keeps both endpoints so the runtime can reject traffic delivered
// to the correct socket from the wrong physical lidar. Ports and addresses are
// host-order strings/integers; received_at is a local monotonic time point.
struct OleiUdpDatagram
{
  std::vector<std::uint8_t> bytes;
  std::string source_ip;
  std::uint16_t source_port{};
  std::string destination_ip;
  std::uint16_t destination_port{};
  builtin_interfaces::msg::Time source_stamp;
  std::chrono::steady_clock::time_point received_at{};
};

enum class OleiDatagramReadState
{
  kDatagram,
  kWouldBlock,
  kError,
};

struct OleiDatagramReadResult
{
  OleiDatagramReadState state{OleiDatagramReadState::kWouldBlock};
  std::optional<OleiUdpDatagram> datagram;
  std::string detail;
};

class OleiDatagramSource
{
public:
  virtual ~OleiDatagramSource() = default;
  virtual bool open(std::string & detail) = 0;
  virtual void close() noexcept = 0;
  virtual bool is_open() const noexcept = 0;
  virtual OleiDatagramReadResult receive() = 0;
};

// Linux production receive path. Construction is inert; only open() creates a
// nonblocking UDP socket. The source never sends data and has no CAN access.
class LinuxOleiUdpDatagramSource final : public OleiDatagramSource
{
public:
  explicit LinuxOleiUdpDatagramSource(OleiSensorConfig sensor);
  ~LinuxOleiUdpDatagramSource() override;

  LinuxOleiUdpDatagramSource(const LinuxOleiUdpDatagramSource &) = delete;
  LinuxOleiUdpDatagramSource & operator=(const LinuxOleiUdpDatagramSource &) = delete;
  LinuxOleiUdpDatagramSource(LinuxOleiUdpDatagramSource &&) = delete;
  LinuxOleiUdpDatagramSource & operator=(LinuxOleiUdpDatagramSource &&) = delete;

  bool open(std::string & detail) override;
  void close() noexcept override;
  bool is_open() const noexcept override;
  OleiDatagramReadResult receive() override;

private:
  const OleiSensorConfig sensor_;
  int socket_fd_{-1};
};

enum class OleiChannelState : std::uint8_t
{
  kDisabled = 0U,
  kInactive = 1U,
  kSynchronizing = 2U,
  kCollecting = 3U,
  kReady = 4U,
  kStale = 5U,
  kFault = 6U,
};

enum class OleiChannelReason : std::uint16_t
{
  kNone = 0U,
  kDisabled = 1U,
  kLifecycleInactive = 2U,
  kSocketOpenFailed = 3U,
  kSocketIo = 4U,
  kSourceIdentity = 5U,
  kSourceStale = 6U,
  kStartupAborted = 7U,
  kReceiveClock = 8U,
  kRuntimeException = 9U,
  kPacketTooShort = 32U,
  kPacketLength = 33U,
  kMagic = 34U,
  kVersion = 35U,
  kModel = 36U,
  kDistanceRatio = 37U,
  kScanFrequency = 38U,
  kDeviceError = 39U,
  kPointCount = 40U,
  kAngleBounds = 41U,
  kAngleStep = 42U,
  kPacketSequence = 43U,
  kSourceStamp = 44U,
  kSourceStampRegression = 45U,
  kDeviceTimeRegression = 46U,
  kSteadyClockRegression = 47U,
  kScanTimeout = 48U,
  kRevisionExhausted = 49U,
};

struct OleiChannelHealth
{
  std::string sensor_name;
  std::string frame_id;
  std::string expected_source_ip;
  std::string bound_destination_ip;
  std::uint16_t bound_destination_port{};
  OleiChannelState state{OleiChannelState::kDisabled};
  OleiChannelReason reason{OleiChannelReason::kDisabled};
  bool socket_open{};
  bool source_identity_valid{};
  bool scan_valid{};
  bool fault_latched{};
  std::uint64_t datagrams_received{};
  std::uint64_t datagrams_rejected{};
  std::uint64_t scans_published{};
  std::uint64_t scan_revision{};
  std::uint64_t health_revision{};
  builtin_interfaces::msg::Time source_stamp;
  std::string detail;
};

struct OleiProducedScan
{
  std::size_t sensor_index{};
  sensor_msgs::msg::LaserScan scan;
};

struct OleiUdpPollResult
{
  std::vector<OleiProducedScan> scans;
  std::vector<OleiChannelHealth> health;
};

// Owns exactly three independently opened receive-only sources. activate() is
// all-or-none: a single bind failure closes every socket. poll() is bounded per
// channel so a noisy lidar cannot starve the other safety sources.
class OleiUdpRuntime final
{
public:
  using Clock = std::chrono::steady_clock;
  using TimePoint = Clock::time_point;

  OleiUdpRuntime(
    SensorConfiguration config,
    std::vector<std::unique_ptr<OleiDatagramSource>> sources);
  ~OleiUdpRuntime();

  OleiUdpRuntime(const OleiUdpRuntime &) = delete;
  OleiUdpRuntime & operator=(const OleiUdpRuntime &) = delete;
  OleiUdpRuntime(OleiUdpRuntime &&) = delete;
  OleiUdpRuntime & operator=(OleiUdpRuntime &&) = delete;

  bool activate(TimePoint now, std::string & detail);
  void deactivate() noexcept;
  OleiUdpPollResult poll(TimePoint now);
  bool active() const noexcept;
  const std::vector<OleiChannelHealth> & health() const noexcept;
  const SensorConfiguration & configuration() const noexcept;

private:
  struct Channel;
  void set_health(
    Channel & channel, OleiChannelState state, OleiChannelReason reason,
    const std::string & detail, bool latch_fault = false);
  void reject_and_latch(
    Channel & channel, OleiChannelReason reason, const std::string & detail);
  void refresh_freshness(Channel & channel, TimePoint now);
  static OleiChannelReason map_reason(OleiV2RejectReason reason) noexcept;

  const SensorConfiguration config_;
  std::vector<std::unique_ptr<OleiDatagramSource>> sources_;
  std::vector<std::unique_ptr<Channel>> channels_;
  std::vector<OleiChannelHealth> health_view_;
  const std::chrono::steady_clock::duration source_timeout_;
  // Linux recvmsg在poll开始后才返回，接收时间允许在本轮入口时间之后小幅推进。
  const std::chrono::steady_clock::duration maximum_receive_skew_;
  TimePoint activated_at_{};
  bool active_{false};
};

std::vector<std::unique_ptr<OleiDatagramSource>> make_linux_olei_udp_sources(
  const SensorConfiguration & config);

const char * olei_channel_state_name(OleiChannelState state) noexcept;
const char * olei_channel_reason_name(OleiChannelReason reason) noexcept;

}  // namespace tjy_forklift_sensors

#endif  // TJY_FORKLIFT_SENSORS__OLEI_UDP_RUNTIME_HPP_
