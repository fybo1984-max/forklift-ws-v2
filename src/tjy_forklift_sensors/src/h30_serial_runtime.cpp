#include "tjy_forklift_sensors/h30_serial_runtime.hpp"

#include <cerrno>
#include <climits>
#include <cmath>
#include <cstring>
#include <fcntl.h>
#include <limits>
#include <stdexcept>
#include <sys/ioctl.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#include <utility>

namespace tjy_forklift_sensors
{
namespace
{

std::string system_error(const char * operation)
{
  return std::string(operation) + ": " + std::strerror(errno);
}

H30RuntimeReason map_reason(H30DecodeRejectReason reason) noexcept
{
  return static_cast<H30RuntimeReason>(static_cast<std::uint16_t>(reason));
}

bool valid_stamp(const builtin_interfaces::msg::Time & stamp) noexcept
{
  return stamp.sec > 0 && stamp.nanosec < 1000000000U;
}

std::int64_t stamp_nanoseconds(const builtin_interfaces::msg::Time & stamp) noexcept
{
  return static_cast<std::int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
}

builtin_interfaces::msg::Time stamp_from_nanoseconds(std::int64_t value)
{
  if (value <= 0 || value > static_cast<std::int64_t>(INT32_MAX) * 1000000000LL + 999999999LL) {
    throw std::out_of_range("H30 reconstructed source stamp is outside ROS Time range");
  }
  builtin_interfaces::msg::Time stamp;
  stamp.sec = static_cast<std::int32_t>(value / 1000000000LL);
  stamp.nanosec = static_cast<std::uint32_t>(value % 1000000000LL);
  return stamp;
}

}  // namespace

LinuxH30ByteSource::LinuxH30ByteSource(H30ImuConfig config)
: config_(std::move(config)) {}

LinuxH30ByteSource::~LinuxH30ByteSource()
{
  close();
}

bool LinuxH30ByteSource::open(std::string & detail)
{
  if (is_open()) {
    detail = "already open";
    return true;
  }
#ifndef B460800
  detail = "platform termios does not provide B460800";
  return false;
#else
  const int descriptor = ::open(
    config_.serial_port.c_str(), O_RDONLY | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (descriptor < 0) {
    detail = system_error("open");
    return false;
  }
  if (::ioctl(descriptor, TIOCEXCL) != 0) {
    detail = system_error("ioctl(TIOCEXCL)");
    ::close(descriptor);
    return false;
  }
  termios attributes{};
  if (::tcgetattr(descriptor, &attributes) != 0) {
    detail = system_error("tcgetattr");
    ::close(descriptor);
    return false;
  }
  ::cfmakeraw(&attributes);
  attributes.c_cflag &= ~(CSIZE | PARENB | CSTOPB);
#ifdef CRTSCTS
  attributes.c_cflag &= ~CRTSCTS;
#endif
  attributes.c_cflag |= CS8 | CLOCAL | CREAD;
  attributes.c_iflag &= ~(IXON | IXOFF | IXANY);
  attributes.c_cc[VMIN] = 0;
  attributes.c_cc[VTIME] = 0;
  if (::cfsetispeed(&attributes, B460800) != 0 ||
    ::cfsetospeed(&attributes, B460800) != 0)
  {
    detail = system_error("cfsetspeed(B460800)");
    ::close(descriptor);
    return false;
  }
  if (::tcsetattr(descriptor, TCSAFLUSH, &attributes) != 0) {
    detail = system_error("tcsetattr");
    ::close(descriptor);
    return false;
  }
  serial_fd_ = descriptor;
  detail = "exclusive receive-only H30 serial descriptor opened";
  return true;
#endif
}

void LinuxH30ByteSource::close() noexcept
{
  if (serial_fd_ >= 0) {
    static_cast<void>(::close(serial_fd_));
    serial_fd_ = -1;
  }
}

bool LinuxH30ByteSource::is_open() const noexcept
{
  return serial_fd_ >= 0;
}

H30SerialReadResult LinuxH30ByteSource::read(std::size_t maximum_bytes)
{
  if (!is_open()) {
    return {H30SerialReadState::kError, {}, "serial source is not open"};
  }
  if (maximum_bytes == 0U || maximum_bytes > 65536U) {
    return {H30SerialReadState::kError, {}, "serial read budget is outside [1, 65536]"};
  }
  std::vector<std::uint8_t> bytes(maximum_bytes);
  const auto count = ::read(serial_fd_, bytes.data(), bytes.size());
  if (count < 0) {
    if (errno == EAGAIN || errno == EWOULDBLOCK) {
      return {H30SerialReadState::kWouldBlock, {}, "no serial bytes available"};
    }
    return {H30SerialReadState::kError, {}, system_error("read")};
  }
  if (count == 0) {
    return {H30SerialReadState::kWouldBlock, {}, "no serial bytes available"};
  }
  bytes.resize(static_cast<std::size_t>(count));

  timespec realtime{};
  if (::clock_gettime(CLOCK_REALTIME, &realtime) != 0 || realtime.tv_sec <= 0 ||
    realtime.tv_sec > INT32_MAX || realtime.tv_nsec < 0 || realtime.tv_nsec >= 1000000000L)
  {
    return {H30SerialReadState::kClockError, {}, "invalid host receive clock"};
  }
  H30SerialChunk chunk;
  chunk.bytes = std::move(bytes);
  chunk.source_stamp.sec = static_cast<std::int32_t>(realtime.tv_sec);
  chunk.source_stamp.nanosec = static_cast<std::uint32_t>(realtime.tv_nsec);
  chunk.received_at = std::chrono::steady_clock::now();
  return {H30SerialReadState::kData, std::move(chunk), "serial bytes received"};
}

H30SerialRuntime::H30SerialRuntime(
  SensorConfiguration config, std::unique_ptr<H30ByteSource> source)
: config_(std::move(config)),
  source_(std::move(source)),
  source_timeout_(std::chrono::duration_cast<Clock::duration>(
      std::chrono::duration<double>(config_.h30_imu.serial_runtime.source_timeout_s))),
  maximum_receive_skew_(std::chrono::duration_cast<Clock::duration>(
      std::chrono::duration<double>(config_.bringup.maximum_future_skew_s)))
{
  if (!source_ || source_timeout_ <= Clock::duration::zero()) {
    throw std::invalid_argument("H30 runtime requires a source and positive lease");
  }
  health_.frame_id = config_.h30_imu.frame_id;
  health_.serial_port = config_.h30_imu.serial_port;
  health_.baud_rate = config_.h30_imu.baud_rate;
  health_.expected_rate_hz = config_.h30_imu.serial_runtime.expected_rate_hz;
  health_.state = config_.h30_imu.serial_runtime.enabled ?
    H30RuntimeState::kInactive : H30RuntimeState::kDisabled;
  health_.reason = config_.h30_imu.serial_runtime.enabled ?
    H30RuntimeReason::kLifecycleInactive : H30RuntimeReason::kDisabled;
  health_.detail = config_.h30_imu.serial_runtime.enabled ?
    "runtime is inactive" : "H30 serial runtime is disabled in sensors.yaml";
  health_.health_revision = 1U;
}

H30SerialRuntime::~H30SerialRuntime()
{
  deactivate();
}

bool H30SerialRuntime::activate(TimePoint now, std::string & detail)
{
  if (!config_.h30_imu.serial_runtime.enabled) {
    detail = "H30 serial runtime is disabled in sensors.yaml";
    return false;
  }
  if (active_) {
    detail = "already active";
    return true;
  }
  decoder_.reset();
  last_sample_at_.reset();
  last_source_stamp_ns_.reset();
  health_.sample_valid = false;
  health_.fault_latched = false;
  if (!source_->open(detail)) {
    health_.serial_open = false;
    set_health(H30RuntimeState::kFault, H30RuntimeReason::kSerialOpenFailed, detail, true);
    return false;
  }
  active_ = true;
  activated_at_ = now;
  health_.serial_open = true;
  set_health(
    H30RuntimeState::kSynchronizing, H30RuntimeReason::kNone,
    "serial open; waiting for the first complete H30 frame");
  detail = "receive-only H30 serial source activated";
  return true;
}

void H30SerialRuntime::deactivate() noexcept
{
  source_->close();
  active_ = false;
  decoder_.reset();
  last_sample_at_.reset();
  last_source_stamp_ns_.reset();
  health_.serial_open = false;
  health_.sample_valid = false;
  if (config_.h30_imu.serial_runtime.enabled) {
    try {
      set_health(
        H30RuntimeState::kInactive, H30RuntimeReason::kLifecycleInactive,
        "runtime is inactive");
    } catch (...) {
      health_.state = H30RuntimeState::kInactive;
      health_.reason = H30RuntimeReason::kLifecycleInactive;
    }
  }
}

H30SerialPollResult H30SerialRuntime::poll(TimePoint now)
{
  H30SerialPollResult result;
  if (!active_) {
    result.health = health_;
    return result;
  }
  auto effective_now = now;
  const auto read_result = source_->read(
    config_.h30_imu.serial_runtime.max_read_bytes_per_cycle);
  if (read_result.state == H30SerialReadState::kClockError) {
    set_health(
      H30RuntimeState::kFault, H30RuntimeReason::kReceiveClock,
      read_result.detail, true);
  } else if (read_result.state == H30SerialReadState::kError) {
    set_health(
      H30RuntimeState::kFault, H30RuntimeReason::kSerialIo,
      read_result.detail, true);
  } else if (read_result.state == H30SerialReadState::kData) {
    if (!read_result.chunk || read_result.chunk->bytes.empty() ||
      read_result.chunk->bytes.size() > config_.h30_imu.serial_runtime.max_read_bytes_per_cycle)
    {
      set_health(
        H30RuntimeState::kFault, H30RuntimeReason::kSerialIo,
        "serial source violated its bounded read contract", true);
    } else if (!valid_stamp(read_result.chunk->source_stamp) ||
      read_result.chunk->received_at < activated_at_)
    {
      // 只把"主机实时钟非法"和"激活前的陈旧块"判为致命故障。
      //
      // 2026-10-27 19:01 实车假阳性：nav2 八节点启动瞬间，线程在 poll 入口的 now 与
      // read() 内部采样 received_at 之间被抢占 > maximum_future_skew_s(0.05s)，
      // 于是 received_at - now 超阈值，IMU 被永久锁进 FAULT（frames_received 冻结）。
      // steady_clock 单调且不可跳变，真实接收时刻必然 >= poll 入口时刻，因此正偏
      // 只能是调度伪影，不能作为时钟故障依据；下面改用 effective_now=max(now, received_at)
      // 继续参与新鲜度判定，让陈旧块依旧会被 refresh_freshness 的正常租约兜底拦下。
      set_health(
        H30RuntimeState::kFault, H30RuntimeReason::kReceiveClock,
        "serial source returned an invalid or non-monotonic receive time", true);
    } else {
      // 真实read必然在poll入口之后完成；后续新鲜度判断使用本轮已观测到的时间上界。
      effective_now = std::max(effective_now, read_result.chunk->received_at);
      health_.serial_open = source_->is_open();
      if (std::numeric_limits<std::uint64_t>::max() - health_.bytes_received <
        read_result.chunk->bytes.size())
      {
        set_health(
          H30RuntimeState::kFault, H30RuntimeReason::kRevisionExhausted,
          "byte counter exhausted", true);
      } else {
        health_.bytes_received += read_result.chunk->bytes.size();
        auto batch = decoder_.consume(read_result.chunk->bytes);
        for (const auto & failure : batch.failures) {
          reject(map_reason(failure.reason), failure.detail);
        }
        // A decoded sample must not silently restore localization input after
        // an I/O, framing, checksum or clock-integrity fault. Keep draining the
        // receive-only descriptor so the process stays observable, but require
        // an explicit lifecycle restart before publishing IMU data again.
        if (health_.fault_latched) {
          batch.samples.clear();
        }
        const auto receive_stamp_ns = stamp_nanoseconds(read_result.chunk->source_stamp);
        const auto period_ns = static_cast<std::int64_t>(std::llround(
            1000000000.0 / config_.h30_imu.serial_runtime.expected_rate_hz));
        const auto backlog_intervals = batch.samples.empty() ? 0U : batch.samples.size() - 1U;
        const bool stamp_range_valid = period_ns > 0 &&
          (backlog_intervals == 0U ||
          static_cast<std::uint64_t>(period_ns) <=
          static_cast<std::uint64_t>(receive_stamp_ns) / backlog_intervals);
        if (!stamp_range_valid) {
          set_health(
            H30RuntimeState::kFault, H30RuntimeReason::kReceiveClock,
            "cannot assign bounded monotonic timestamps to buffered H30 frames", true);
          batch.samples.clear();
        }
        const auto first_stamp_ns = receive_stamp_ns -
          static_cast<std::int64_t>(backlog_intervals) * period_ns;
        for (std::size_t index = 0U; index < batch.samples.size(); ++index) {
          const auto & sample = batch.samples[index];
          const auto sample_stamp_ns = first_stamp_ns +
            static_cast<std::int64_t>(index) * period_ns;
          if (last_source_stamp_ns_ && sample_stamp_ns <= *last_source_stamp_ns_) {
            // 串口线程被抢占后，一次read可能取回多帧积压数据。每批都以本次
            // 主机接收时刻向前倒推，批首旧样本可能与上一批时间重叠；这是
            // 主机读取批次的重建重叠，不是传感器TID倒退或主机时钟倒退。
            // 丢弃重叠旧样本，只有时间已前进的后续样本才可进入定位。
            record_recoverable_reject(
              "discarded an H30 backlog sample whose reconstructed timestamp overlapped the prior batch");
            continue;
          }
          const auto sample_stamp = stamp_from_nanoseconds(sample_stamp_ns);
          if (!add_counter(health_.frames_received) ||
            !add_counter(health_.samples_published) ||
            !add_counter(health_.sample_revision))
          {
            break;
          }
          health_.last_tid = sample.tid;
          health_.source_stamp = sample_stamp;
          health_.sample_valid = true;
          last_sample_at_ = read_result.chunk->received_at;
          last_source_stamp_ns_ = sample_stamp_ns;
          set_health(
            H30RuntimeState::kReady, H30RuntimeReason::kNone,
            health_.fault_latched ? "sample valid; an earlier receive fault remains latched" :
            "sample valid");
          result.samples.push_back(h30_sample_to_imu(
              sample, sample_stamp, config_.h30_imu.frame_id));
        }
      }
    }
  }
  refresh_freshness(effective_now);
  result.health = health_;
  return result;
}

void H30SerialRuntime::record_runtime_exception(const std::string & detail) noexcept
{
  try {
    health_.sample_valid = false;
    set_health(
      H30RuntimeState::kFault, H30RuntimeReason::kRuntimeException,
      detail.empty() ? "unidentified runtime exception" : detail, true);
  } catch (...) {
    health_.state = H30RuntimeState::kFault;
    health_.reason = H30RuntimeReason::kRuntimeException;
    health_.sample_valid = false;
    health_.fault_latched = true;
  }
}

bool H30SerialRuntime::active() const noexcept
{
  return active_;
}

const H30RuntimeHealth & H30SerialRuntime::health() const noexcept
{
  return health_;
}

const SensorConfiguration & H30SerialRuntime::configuration() const noexcept
{
  return config_;
}

void H30SerialRuntime::set_health(
  H30RuntimeState state, H30RuntimeReason reason, const std::string & detail,
  bool latch_fault)
{
  health_.state = state;
  health_.reason = reason;
  health_.detail = detail;
  health_.fault_latched = health_.fault_latched || latch_fault;
  if (health_.health_revision == std::numeric_limits<std::uint64_t>::max()) {
    health_.state = H30RuntimeState::kFault;
    health_.reason = H30RuntimeReason::kRevisionExhausted;
    health_.fault_latched = true;
    health_.sample_valid = false;
    health_.detail = "health revision exhausted";
    return;
  }
  ++health_.health_revision;
}

void H30SerialRuntime::record_recoverable_reject(const std::string & detail)
{
  if (!add_counter(health_.frames_rejected)) {
    return;
  }
  health_.detail = detail;
  if (health_.health_revision == std::numeric_limits<std::uint64_t>::max()) {
    health_.sample_valid = false;
    set_health(
      H30RuntimeState::kFault, H30RuntimeReason::kRevisionExhausted,
      "health revision exhausted", true);
    return;
  }
  ++health_.health_revision;
}

void H30SerialRuntime::reject(H30RuntimeReason reason, const std::string & detail)
{
  if (reason == H30RuntimeReason::kChecksum) {
    // 现场只证明稀疏checksum误码可恢复：130398帧中8次，下一帧继续正常。
    // 只丢弃该帧；若后续没有完整样本，source lease仍会锁存STALE。
    record_recoverable_reject(detail);
    return;
  }
  if (!add_counter(health_.frames_rejected)) {
    return;
  }
  // 载荷结构、必需测量、TID、缓冲容量或时间单调性异常没有可恢复现场依据，
  // 继续fail-closed，防止向定位发布身份或时间语义不可信的IMU样本。
  health_.sample_valid = false;
  set_health(H30RuntimeState::kFault, reason, detail, true);
}

void H30SerialRuntime::refresh_freshness(TimePoint now)
{
  if (health_.fault_latched) {
    // Preserve the first latched failure as the actionable diagnosis. A later
    // silence interval is not allowed to downgrade FAULT to STALE or make a
    // newly decoded sample appear usable.
    health_.sample_valid = false;
    return;
  }
  const auto reference = last_sample_at_.value_or(activated_at_);
  if (now < reference) {
    health_.sample_valid = false;
    set_health(
      H30RuntimeState::kFault, H30RuntimeReason::kReceiveClock,
      "steady clock regressed", true);
    return;
  }
  if (now - reference > source_timeout_) {
    health_.sample_valid = false;
    set_health(
      H30RuntimeState::kStale, H30RuntimeReason::kSourceStale,
      "no complete H30 sample within the configured source lease",
      true);
  }
}

bool H30SerialRuntime::add_counter(std::uint64_t & counter)
{
  if (counter == std::numeric_limits<std::uint64_t>::max()) {
    health_.sample_valid = false;
    set_health(
      H30RuntimeState::kFault, H30RuntimeReason::kRevisionExhausted,
      "diagnostic counter exhausted", true);
    return false;
  }
  ++counter;
  return true;
}

std::unique_ptr<H30ByteSource> make_linux_h30_source(const SensorConfiguration & config)
{
  return std::make_unique<LinuxH30ByteSource>(config.h30_imu);
}

const char * h30_runtime_state_name(H30RuntimeState state) noexcept
{
  switch (state) {
    case H30RuntimeState::kDisabled: return "disabled";
    case H30RuntimeState::kInactive: return "inactive";
    case H30RuntimeState::kSynchronizing: return "synchronizing";
    case H30RuntimeState::kReady: return "ready";
    case H30RuntimeState::kStale: return "stale";
    case H30RuntimeState::kFault: return "fault";
  }
  return "unknown";
}

const char * h30_runtime_reason_name(H30RuntimeReason reason) noexcept
{
  switch (reason) {
    case H30RuntimeReason::kNone: return "none";
    case H30RuntimeReason::kDisabled: return "disabled";
    case H30RuntimeReason::kLifecycleInactive: return "lifecycle_inactive";
    case H30RuntimeReason::kSerialOpenFailed: return "serial_open_failed";
    case H30RuntimeReason::kSerialIo: return "serial_io";
    case H30RuntimeReason::kSourceStale: return "source_stale";
    case H30RuntimeReason::kReceiveClock: return "receive_clock";
    case H30RuntimeReason::kRuntimeException: return "runtime_exception";
    case H30RuntimeReason::kBufferOverflow: return "buffer_overflow";
    case H30RuntimeReason::kChecksum: return "checksum";
    case H30RuntimeReason::kPayload: return "payload";
    case H30RuntimeReason::kRequiredMeasurement: return "required_measurement";
    case H30RuntimeReason::kTid: return "tid";
    case H30RuntimeReason::kRevisionExhausted: return "revision_exhausted";
  }
  return "unknown";
}

}  // namespace tjy_forklift_sensors
