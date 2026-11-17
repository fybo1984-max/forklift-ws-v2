#include "tjy_forklift_sensors/olei_udp_runtime.hpp"

#include <arpa/inet.h>
#include <cerrno>
#include <climits>
#include <cstring>
#include <limits>
#include <netinet/in.h>
#include <stdexcept>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#include <array>
#include <utility>

namespace tjy_forklift_sensors
{
namespace
{

constexpr std::size_t kMaximumUdpPayloadBytes = 65507U;

std::string system_error(const char * operation)
{
  return std::string(operation) + ": " + std::strerror(errno);
}

bool advance_revision(OleiChannelHealth & health)
{
  if (health.health_revision == std::numeric_limits<std::uint64_t>::max()) {
    health.state = OleiChannelState::kFault;
    health.reason = OleiChannelReason::kRevisionExhausted;
    health.fault_latched = true;
    health.scan_valid = false;
    health.detail = "OLEI health revision exhausted";
    return false;
  }
  ++health.health_revision;
  return true;
}

bool increment_counter(std::uint64_t & counter, OleiChannelHealth & health)
{
  if (counter == std::numeric_limits<std::uint64_t>::max()) {
    health.state = OleiChannelState::kFault;
    health.reason = OleiChannelReason::kRevisionExhausted;
    health.fault_latched = true;
    health.scan_valid = false;
    health.detail = "OLEI diagnostic counter exhausted";
    static_cast<void>(advance_revision(health));
    return false;
  }
  ++counter;
  return advance_revision(health);
}

class SourceOpenRollback final
{
public:
  explicit SourceOpenRollback(
    std::vector<std::unique_ptr<OleiDatagramSource>> & sources) noexcept
  : sources_(sources) {}

  ~SourceOpenRollback()
  {
    if (armed_) {
      for (auto & source : sources_) {
        source->close();
      }
    }
  }

  void release() noexcept {armed_ = false;}

private:
  std::vector<std::unique_ptr<OleiDatagramSource>> & sources_;
  bool armed_{true};
};

}  // namespace

LinuxOleiUdpDatagramSource::LinuxOleiUdpDatagramSource(OleiSensorConfig sensor)
: sensor_(std::move(sensor))
{
  if (sensor_.network.destination_ports.size() != 1U) {
    throw std::invalid_argument("OLEI UDP source requires exactly one destination port");
  }
}

LinuxOleiUdpDatagramSource::~LinuxOleiUdpDatagramSource()
{
  close();
}

bool LinuxOleiUdpDatagramSource::open(std::string & detail)
{
  if (is_open()) {
    detail = "already open";
    return true;
  }

  const int descriptor = ::socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, IPPROTO_UDP);
  if (descriptor < 0) {
    detail = system_error("socket");
    return false;
  }

  const int enabled = 1;
  if (::setsockopt(descriptor, SOL_SOCKET, SO_TIMESTAMPNS, &enabled, sizeof(enabled)) != 0) {
    detail = system_error("setsockopt(SO_TIMESTAMPNS)");
    ::close(descriptor);
    return false;
  }

  sockaddr_in local{};
  local.sin_family = AF_INET;
  local.sin_port = htons(sensor_.network.destination_ports.front());
  if (::inet_pton(AF_INET, sensor_.network.destination_ip.c_str(), &local.sin_addr) != 1) {
    detail = "configured OLEI destination is not an IPv4 address";
    ::close(descriptor);
    return false;
  }
  if (::bind(descriptor, reinterpret_cast<const sockaddr *>(&local), sizeof(local)) != 0) {
    detail = system_error("bind");
    ::close(descriptor);
    return false;
  }

  socket_fd_ = descriptor;
  detail = "receive-only UDP socket bound";
  return true;
}

void LinuxOleiUdpDatagramSource::close() noexcept
{
  if (socket_fd_ >= 0) {
    static_cast<void>(::close(socket_fd_));
    socket_fd_ = -1;
  }
}

bool LinuxOleiUdpDatagramSource::is_open() const noexcept
{
  return socket_fd_ >= 0;
}

OleiDatagramReadResult LinuxOleiUdpDatagramSource::receive()
{
  if (!is_open()) {
    return {OleiDatagramReadState::kError, std::nullopt, "UDP source is not open"};
  }

  std::array<std::uint8_t, kMaximumUdpPayloadBytes> payload{};
  alignas(cmsghdr) std::array<unsigned char, CMSG_SPACE(sizeof(timespec))> control{};
  sockaddr_in source{};
  iovec vector{};
  vector.iov_base = payload.data();
  vector.iov_len = payload.size();
  msghdr message{};
  message.msg_name = &source;
  message.msg_namelen = sizeof(source);
  message.msg_iov = &vector;
  message.msg_iovlen = 1U;
  message.msg_control = control.data();
  message.msg_controllen = control.size();

  const auto received = ::recvmsg(socket_fd_, &message, MSG_DONTWAIT | MSG_TRUNC);
  if (received < 0) {
    if (errno == EAGAIN || errno == EWOULDBLOCK) {
      return {OleiDatagramReadState::kWouldBlock, std::nullopt, "no datagram available"};
    }
    return {OleiDatagramReadState::kError, std::nullopt, system_error("recvmsg")};
  }
  if ((message.msg_flags & MSG_TRUNC) != 0 ||
    static_cast<std::size_t>(received) > payload.size())
  {
    return {
      OleiDatagramReadState::kError, std::nullopt,
      "UDP datagram exceeds the maximum IPv4 payload"};
  }
  if ((message.msg_flags & MSG_CTRUNC) != 0) {
    return {
      OleiDatagramReadState::kError, std::nullopt,
      "UDP kernel timestamp control data was truncated"};
  }
  if (message.msg_namelen < sizeof(sockaddr_in) || source.sin_family != AF_INET) {
    return {OleiDatagramReadState::kError, std::nullopt, "UDP peer is not IPv4"};
  }

  const timespec * kernel_stamp = nullptr;
  for (auto * header = CMSG_FIRSTHDR(&message); header != nullptr;
    header = CMSG_NXTHDR(&message, header))
  {
    if (header->cmsg_level == SOL_SOCKET && header->cmsg_type == SCM_TIMESTAMPNS &&
      header->cmsg_len >= CMSG_LEN(sizeof(timespec)))
    {
      kernel_stamp = reinterpret_cast<const timespec *>(CMSG_DATA(header));
      break;
    }
  }
  if (kernel_stamp == nullptr || kernel_stamp->tv_sec <= 0 || kernel_stamp->tv_nsec < 0 ||
    kernel_stamp->tv_nsec >= 1000000000L || kernel_stamp->tv_sec > INT32_MAX)
  {
    return {
      OleiDatagramReadState::kError, std::nullopt,
      "missing or invalid kernel receive timestamp"};
  }

  std::array<char, INET_ADDRSTRLEN> source_text{};
  if (::inet_ntop(AF_INET, &source.sin_addr, source_text.data(), source_text.size()) == nullptr) {
    return {OleiDatagramReadState::kError, std::nullopt, system_error("inet_ntop")};
  }

  OleiUdpDatagram datagram;
  datagram.bytes.assign(payload.begin(), payload.begin() + received);
  datagram.source_ip = source_text.data();
  datagram.source_port = ntohs(source.sin_port);
  datagram.destination_ip = sensor_.network.destination_ip;
  datagram.destination_port = sensor_.network.destination_ports.front();
  datagram.source_stamp.sec = static_cast<std::int32_t>(kernel_stamp->tv_sec);
  datagram.source_stamp.nanosec = static_cast<std::uint32_t>(kernel_stamp->tv_nsec);
  datagram.received_at = std::chrono::steady_clock::now();
  return {OleiDatagramReadState::kDatagram, std::move(datagram), "datagram received"};
}

struct OleiUdpRuntime::Channel
{
  explicit Channel(std::size_t source_index)
  : index(source_index) {}

  std::size_t index{};
  std::unique_ptr<OleiV2ScanAssembler> assembler;
  std::optional<TimePoint> last_complete_scan_at;
};

OleiUdpRuntime::OleiUdpRuntime(
  SensorConfiguration config,
  std::vector<std::unique_ptr<OleiDatagramSource>> sources)
: config_(std::move(config)),
  sources_(std::move(sources)),
  source_timeout_(std::chrono::duration_cast<Clock::duration>(
      std::chrono::duration<double>(config_.olei_near_field.source_timeout_s))),
  maximum_receive_skew_(std::chrono::duration_cast<Clock::duration>(
      std::chrono::duration<double>(config_.bringup.maximum_future_skew_s)))
{
  const auto sensor_count = config_.olei_near_field.sensors.size();
  if (sensor_count != 3U || sources_.size() != sensor_count ||
    source_timeout_ <= Clock::duration::zero())
  {
    throw std::invalid_argument("OLEI UDP runtime requires three sources and a positive lease");
  }
  for (const auto & source : sources_) {
    if (!source) {
      throw std::invalid_argument("OLEI UDP runtime received a null datagram source");
    }
  }

  health_view_.reserve(sensor_count);
  channels_.reserve(sensor_count);
  for (std::size_t index = 0U; index < sensor_count; ++index) {
    const auto & sensor = config_.olei_near_field.sensors[index];
    OleiChannelHealth health;
    health.sensor_name = sensor.name;
    health.frame_id = sensor.frame_id;
    health.expected_source_ip = sensor.network.device_ip;
    health.bound_destination_ip = sensor.network.destination_ip;
    health.bound_destination_port = sensor.network.destination_ports.front();
    health.state = config_.olei_near_field.udp_runtime.enabled ?
      OleiChannelState::kInactive : OleiChannelState::kDisabled;
    health.reason = config_.olei_near_field.udp_runtime.enabled ?
      OleiChannelReason::kLifecycleInactive : OleiChannelReason::kDisabled;
    health.detail = config_.olei_near_field.udp_runtime.enabled ?
      "runtime is inactive" : "OLEI UDP runtime is disabled in sensors.yaml";
    health.health_revision = 1U;
    health_view_.push_back(std::move(health));
    channels_.push_back(std::make_unique<Channel>(index));
  }
}

OleiUdpRuntime::~OleiUdpRuntime()
{
  deactivate();
}

bool OleiUdpRuntime::activate(TimePoint now, std::string & detail)
{
  if (!config_.olei_near_field.udp_runtime.enabled) {
    detail = "OLEI UDP runtime is disabled in sensors.yaml";
    return false;
  }
  if (active_) {
    detail = "already active";
    return true;
  }

  SourceOpenRollback rollback(sources_);
  for (std::size_t index = 0U; index < sources_.size(); ++index) {
    auto & health = health_view_[index];
    health.fault_latched = false;
    health.scan_valid = false;
    health.source_identity_valid = false;
    health.source_stamp = builtin_interfaces::msg::Time();
    health.datagrams_received = 0U;
    health.datagrams_rejected = 0U;
    health.scans_published = 0U;
    health.scan_revision = 0U;
    channels_[index]->assembler = std::make_unique<OleiV2ScanAssembler>(
      config_.olei_near_field.protocol, config_.olei_near_field.sensors[index], source_timeout_);
    channels_[index]->last_complete_scan_at.reset();

    std::string source_detail;
    bool opened = false;
    try {
      opened = sources_[index]->open(source_detail);
    } catch (const std::exception & error) {
      source_detail = std::string("source open exception: ") + error.what();
    } catch (...) {
      source_detail = "source open raised a non-standard exception";
    }
    if (!opened || !sources_[index]->is_open()) {
      if (source_detail.empty()) {
        source_detail = "source reported success without an open descriptor";
      }
      for (auto & source : sources_) {
        source->close();
      }
      for (std::size_t affected = 0U; affected < sources_.size(); ++affected) {
        health_view_[affected].socket_open = false;
        set_health(
          *channels_[affected], OleiChannelState::kFault,
          affected == index ? OleiChannelReason::kSocketOpenFailed :
          OleiChannelReason::kStartupAborted,
          affected == index ? source_detail :
          "all-or-none startup aborted because another OLEI socket failed",
          true);
      }
      detail = "failed to open " + config_.olei_near_field.sensors[index].name +
        ": " + source_detail;
      return false;
    }
    health.socket_open = true;
  }

  activated_at_ = now;
  for (auto & channel : channels_) {
    set_health(
      *channel, OleiChannelState::kSynchronizing, OleiChannelReason::kNone,
      "waiting for a complete v2 scan boundary");
  }
  rollback.release();
  active_ = true;
  detail = "three receive-only OLEI sockets active";
  return true;
}

void OleiUdpRuntime::deactivate() noexcept
{
  for (auto & source : sources_) {
    source->close();
  }
  active_ = false;
  try {
    for (auto & channel : channels_) {
      auto & health = health_view_[channel->index];
      health.socket_open = false;
      health.scan_valid = false;
      health.source_identity_valid = false;
      set_health(
        *channel,
        config_.olei_near_field.udp_runtime.enabled ? OleiChannelState::kInactive :
        OleiChannelState::kDisabled,
        config_.olei_near_field.udp_runtime.enabled ?
        OleiChannelReason::kLifecycleInactive : OleiChannelReason::kDisabled,
        config_.olei_near_field.udp_runtime.enabled ?
        "runtime is inactive" : "OLEI UDP runtime is disabled in sensors.yaml");
      channel->assembler.reset();
      channel->last_complete_scan_at.reset();
    }
  } catch (...) {
    // Destruction and lifecycle cleanup must still close every file descriptor.
  }
}

OleiUdpPollResult OleiUdpRuntime::poll(TimePoint now)
{
  OleiUdpPollResult output;
  if (!active_) {
    output.health = health_view_;
    return output;
  }

  const std::size_t budget =
    config_.olei_near_field.udp_runtime.max_datagrams_per_sensor_cycle;
  for (auto & channel_pointer : channels_) {
    auto & channel = *channel_pointer;
    auto & health = health_view_[channel.index];
    auto effective_now = now;
    if (health.fault_latched) {
      continue;
    }

    for (std::size_t count = 0U; count < budget; ++count) {
      OleiDatagramReadResult read;
      try {
        read = sources_[channel.index]->receive();
      } catch (const std::exception & error) {
        reject_and_latch(
          channel, OleiChannelReason::kRuntimeException,
          std::string("datagram source exception: ") + error.what());
        break;
      } catch (...) {
        reject_and_latch(
          channel, OleiChannelReason::kRuntimeException,
          "datagram source raised a non-standard exception");
        break;
      }
      if (read.state == OleiDatagramReadState::kWouldBlock) {
        break;
      }
      if (read.state == OleiDatagramReadState::kError || !read.datagram.has_value()) {
        reject_and_latch(
          channel, OleiChannelReason::kSocketIo,
          read.detail.empty() ? "datagram source returned no payload" : read.detail);
        break;
      }

      auto & datagram = *read.datagram;
      if (!increment_counter(health.datagrams_received, health)) {
        break;
      }
      const auto & sensor = config_.olei_near_field.sensors[channel.index];
      if (datagram.source_ip != sensor.network.device_ip || datagram.source_port == 0U ||
        datagram.destination_ip != sensor.network.destination_ip ||
        datagram.destination_port != sensor.network.destination_ports.front())
      {
        reject_and_latch(
          channel, OleiChannelReason::kSourceIdentity,
          "UDP source/destination identity does not match sensors.yaml");
        break;
      }
      // Linux接收时间与poll入口使用同一个steady_clock；recvmsg发生在入口之后，
      // CPU繁忙时超过一个回调周期是正常调度延迟，不能锁成传感器时钟故障。
      // 激活前数据仍拒绝，报文时间回退继续由scan assembler严格检查。
      if (datagram.received_at < activated_at_) {
        reject_and_latch(
          channel, OleiChannelReason::kReceiveClock,
          "datagram monotonic receive time predates runtime activation");
        break;
      }
      // 真实recvmsg必然在poll入口之后完成；后续新鲜度判断使用本轮已观测到的时间上界。
      effective_now = std::max(effective_now, datagram.received_at);
      health.source_identity_valid = true;
      health.source_stamp = datagram.source_stamp;

      if (!channel.assembler) {
        reject_and_latch(
          channel, OleiChannelReason::kSocketIo,
          "active channel has no scan assembler");
        break;
      }
      OleiV2ScanResult assembled;
      try {
        assembled = channel.assembler->consume(
          datagram.bytes, datagram.source_stamp, datagram.received_at);
      } catch (const std::exception & error) {
        reject_and_latch(
          channel, OleiChannelReason::kRuntimeException,
          std::string("scan assembly exception: ") + error.what());
        break;
      } catch (...) {
        reject_and_latch(
          channel, OleiChannelReason::kRuntimeException,
          "scan assembler raised a non-standard exception");
        break;
      }
      health.scan_revision = assembled.scan_revision;
      if (assembled.state == OleiV2AssemblyState::kFault) {
        reject_and_latch(channel, map_reason(assembled.reason), assembled.detail);
        break;
      }
      if (assembled.state == OleiV2AssemblyState::kSynchronizing) {
        if (!health.scan_valid) {
          set_health(
            channel, OleiChannelState::kSynchronizing, OleiChannelReason::kNone,
            assembled.detail);
        }
      } else if (assembled.state == OleiV2AssemblyState::kCollecting) {
        if (!health.scan_valid) {
          set_health(
            channel, OleiChannelState::kCollecting, OleiChannelReason::kNone,
            assembled.detail);
        }
      } else if (assembled.state == OleiV2AssemblyState::kScanReady &&
        assembled.scan.has_value())
      {
        if (!increment_counter(health.scans_published, health)) {
          break;
        }
        health.scan_valid = true;
        channel.last_complete_scan_at = datagram.received_at;
        output.scans.push_back({channel.index, *assembled.scan});
        set_health(
          channel, OleiChannelState::kReady, OleiChannelReason::kNone,
          "complete source-identified scan ready");
      }
    }
    refresh_freshness(channel, effective_now);
  }

  output.health = health_view_;
  return output;
}

bool OleiUdpRuntime::active() const noexcept
{
  return active_;
}

const std::vector<OleiChannelHealth> & OleiUdpRuntime::health() const noexcept
{
  return health_view_;
}

const SensorConfiguration & OleiUdpRuntime::configuration() const noexcept
{
  return config_;
}

void OleiUdpRuntime::set_health(
  Channel & channel, OleiChannelState state, OleiChannelReason reason,
  const std::string & detail, bool latch_fault)
{
  auto & health = health_view_[channel.index];
  const bool changed = health.state != state || health.reason != reason ||
    health.detail != detail || (latch_fault && !health.fault_latched);
  health.state = state;
  health.reason = reason;
  health.detail = detail;
  if (latch_fault) {
    health.fault_latched = true;
    health.scan_valid = false;
  }
  if (changed) {
    static_cast<void>(advance_revision(health));
  }
}

void OleiUdpRuntime::reject_and_latch(
  Channel & channel, OleiChannelReason reason, const std::string & detail)
{
  auto & health = health_view_[channel.index];
  static_cast<void>(increment_counter(health.datagrams_rejected, health));
  set_health(channel, OleiChannelState::kFault, reason, detail, true);
}

void OleiUdpRuntime::refresh_freshness(Channel & channel, TimePoint now)
{
  auto & health = health_view_[channel.index];
  if (health.fault_latched) {
    return;
  }
  const auto reference = channel.last_complete_scan_at.value_or(activated_at_);
  if (now < reference) {
    reject_and_latch(
      channel, OleiChannelReason::kReceiveClock,
      "OLEI poll clock regressed before the freshness reference");
    return;
  }
  if (now - reference >= source_timeout_) {
    health.scan_valid = false;
    set_health(
      channel, OleiChannelState::kStale, OleiChannelReason::kSourceStale,
      "no complete OLEI scan inside the sensors.yaml source lease");
  }
}

OleiChannelReason OleiUdpRuntime::map_reason(OleiV2RejectReason reason) noexcept
{
  switch (reason) {
    case OleiV2RejectReason::kNone: return OleiChannelReason::kNone;
    case OleiV2RejectReason::kPacketTooShort: return OleiChannelReason::kPacketTooShort;
    case OleiV2RejectReason::kPacketLength: return OleiChannelReason::kPacketLength;
    case OleiV2RejectReason::kMagic: return OleiChannelReason::kMagic;
    case OleiV2RejectReason::kVersion: return OleiChannelReason::kVersion;
    case OleiV2RejectReason::kModel: return OleiChannelReason::kModel;
    case OleiV2RejectReason::kDistanceRatio: return OleiChannelReason::kDistanceRatio;
    case OleiV2RejectReason::kScanFrequency: return OleiChannelReason::kScanFrequency;
    case OleiV2RejectReason::kDeviceError: return OleiChannelReason::kDeviceError;
    case OleiV2RejectReason::kPointCount: return OleiChannelReason::kPointCount;
    case OleiV2RejectReason::kAngleBounds: return OleiChannelReason::kAngleBounds;
    case OleiV2RejectReason::kAngleStep: return OleiChannelReason::kAngleStep;
    case OleiV2RejectReason::kPacketSequence: return OleiChannelReason::kPacketSequence;
    case OleiV2RejectReason::kSourceStamp: return OleiChannelReason::kSourceStamp;
    case OleiV2RejectReason::kSourceStampRegression:
      return OleiChannelReason::kSourceStampRegression;
    case OleiV2RejectReason::kDeviceTimeRegression:
      return OleiChannelReason::kDeviceTimeRegression;
    case OleiV2RejectReason::kSteadyClockRegression:
      return OleiChannelReason::kSteadyClockRegression;
    case OleiV2RejectReason::kScanTimeout: return OleiChannelReason::kScanTimeout;
    case OleiV2RejectReason::kRevisionExhausted:
      return OleiChannelReason::kRevisionExhausted;
  }
  return OleiChannelReason::kRevisionExhausted;
}

std::vector<std::unique_ptr<OleiDatagramSource>> make_linux_olei_udp_sources(
  const SensorConfiguration & config)
{
  std::vector<std::unique_ptr<OleiDatagramSource>> output;
  output.reserve(config.olei_near_field.sensors.size());
  for (const auto & sensor : config.olei_near_field.sensors) {
    output.push_back(std::make_unique<LinuxOleiUdpDatagramSource>(sensor));
  }
  return output;
}

const char * olei_channel_state_name(OleiChannelState state) noexcept
{
  switch (state) {
    case OleiChannelState::kDisabled: return "disabled";
    case OleiChannelState::kInactive: return "inactive";
    case OleiChannelState::kSynchronizing: return "synchronizing";
    case OleiChannelState::kCollecting: return "collecting";
    case OleiChannelState::kReady: return "ready";
    case OleiChannelState::kStale: return "stale";
    case OleiChannelState::kFault: return "fault";
  }
  return "unknown";
}

const char * olei_channel_reason_name(OleiChannelReason reason) noexcept
{
  switch (reason) {
    case OleiChannelReason::kNone: return "none";
    case OleiChannelReason::kDisabled: return "disabled";
    case OleiChannelReason::kLifecycleInactive: return "lifecycle_inactive";
    case OleiChannelReason::kSocketOpenFailed: return "socket_open_failed";
    case OleiChannelReason::kSocketIo: return "socket_io";
    case OleiChannelReason::kSourceIdentity: return "source_identity";
    case OleiChannelReason::kSourceStale: return "source_stale";
    case OleiChannelReason::kStartupAborted: return "startup_aborted";
    case OleiChannelReason::kReceiveClock: return "receive_clock";
    case OleiChannelReason::kRuntimeException: return "runtime_exception";
    case OleiChannelReason::kPacketTooShort: return "packet_too_short";
    case OleiChannelReason::kPacketLength: return "packet_length";
    case OleiChannelReason::kMagic: return "magic";
    case OleiChannelReason::kVersion: return "version";
    case OleiChannelReason::kModel: return "model";
    case OleiChannelReason::kDistanceRatio: return "distance_ratio";
    case OleiChannelReason::kScanFrequency: return "scan_frequency";
    case OleiChannelReason::kDeviceError: return "device_error";
    case OleiChannelReason::kPointCount: return "point_count";
    case OleiChannelReason::kAngleBounds: return "angle_bounds";
    case OleiChannelReason::kAngleStep: return "angle_step";
    case OleiChannelReason::kPacketSequence: return "packet_sequence";
    case OleiChannelReason::kSourceStamp: return "source_stamp";
    case OleiChannelReason::kSourceStampRegression: return "source_stamp_regression";
    case OleiChannelReason::kDeviceTimeRegression: return "device_time_regression";
    case OleiChannelReason::kSteadyClockRegression: return "steady_clock_regression";
    case OleiChannelReason::kScanTimeout: return "scan_timeout";
    case OleiChannelReason::kRevisionExhausted: return "revision_exhausted";
  }
  return "unknown";
}

}  // namespace tjy_forklift_sensors
