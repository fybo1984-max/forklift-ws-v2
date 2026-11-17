#ifndef TJY_FORKLIFT_SENSORS__H30_SERIAL_RUNTIME_HPP_
#define TJY_FORKLIFT_SENSORS__H30_SERIAL_RUNTIME_HPP_

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <builtin_interfaces/msg/time.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "tjy_forklift_sensors/h30_yesense_decoder.hpp"
#include "tjy_forklift_sensors/sensor_config.hpp"

namespace tjy_forklift_sensors
{

struct H30SerialChunk
{
  std::vector<std::uint8_t> bytes;
  // Host CLOCK_REALTIME taken immediately after the bounded read. The Yesense
  // device timestamp unit is not admitted as a ROS clock without field proof.
  builtin_interfaces::msg::Time source_stamp;
  std::chrono::steady_clock::time_point received_at{};
};

enum class H30SerialReadState
{
  kData,
  kWouldBlock,
  kClockError,
  kError,
};

struct H30SerialReadResult
{
  H30SerialReadState state{H30SerialReadState::kWouldBlock};
  std::optional<H30SerialChunk> chunk;
  std::string detail;
};

class H30ByteSource
{
public:
  virtual ~H30ByteSource() = default;
  virtual bool open(std::string & detail) = 0;
  virtual void close() noexcept = 0;
  virtual bool is_open() const noexcept = 0;
  virtual H30SerialReadResult read(std::size_t maximum_bytes) = 0;
};

// Production source. Construction is inert; open() creates one exclusive,
// nonblocking, read-only serial descriptor and never transmits device bytes.
class LinuxH30ByteSource final : public H30ByteSource
{
public:
  explicit LinuxH30ByteSource(H30ImuConfig config);
  ~LinuxH30ByteSource() override;

  LinuxH30ByteSource(const LinuxH30ByteSource &) = delete;
  LinuxH30ByteSource & operator=(const LinuxH30ByteSource &) = delete;

  bool open(std::string & detail) override;
  void close() noexcept override;
  bool is_open() const noexcept override;
  H30SerialReadResult read(std::size_t maximum_bytes) override;

private:
  H30ImuConfig config_;
  int serial_fd_{-1};
};

enum class H30RuntimeState : std::uint8_t
{
  kDisabled = 0U,
  kInactive = 1U,
  kSynchronizing = 2U,
  kReady = 3U,
  kStale = 4U,
  kFault = 5U,
};

enum class H30RuntimeReason : std::uint16_t
{
  kNone = 0U,
  kDisabled = 1U,
  kLifecycleInactive = 2U,
  kSerialOpenFailed = 3U,
  kSerialIo = 4U,
  kSourceStale = 5U,
  kReceiveClock = 6U,
  kRuntimeException = 7U,
  kBufferOverflow = 32U,
  kChecksum = 33U,
  kPayload = 34U,
  kRequiredMeasurement = 35U,
  kTid = 36U,
  kRevisionExhausted = 37U,
};

struct H30RuntimeHealth
{
  std::string frame_id;
  std::string serial_port;
  std::uint32_t baud_rate{};
  double expected_rate_hz{};
  H30RuntimeState state{H30RuntimeState::kDisabled};
  H30RuntimeReason reason{H30RuntimeReason::kDisabled};
  bool serial_open{};
  bool sample_valid{};
  bool fault_latched{};
  std::uint64_t bytes_received{};
  std::uint64_t frames_received{};
  std::uint64_t frames_rejected{};
  std::uint64_t samples_published{};
  std::uint64_t sample_revision{};
  std::uint64_t health_revision{};
  std::uint16_t last_tid{};
  builtin_interfaces::msg::Time source_stamp;
  std::string detail;
};

struct H30SerialPollResult
{
  std::vector<sensor_msgs::msg::Imu> samples;
  H30RuntimeHealth health;
};

class H30SerialRuntime final
{
public:
  using Clock = std::chrono::steady_clock;
  using TimePoint = Clock::time_point;

  H30SerialRuntime(SensorConfiguration config, std::unique_ptr<H30ByteSource> source);
  ~H30SerialRuntime();

  H30SerialRuntime(const H30SerialRuntime &) = delete;
  H30SerialRuntime & operator=(const H30SerialRuntime &) = delete;

  bool activate(TimePoint now, std::string & detail);
  void deactivate() noexcept;
  H30SerialPollResult poll(TimePoint now);
  void record_runtime_exception(const std::string & detail) noexcept;
  bool active() const noexcept;
  const H30RuntimeHealth & health() const noexcept;
  const SensorConfiguration & configuration() const noexcept;

private:
  void set_health(
    H30RuntimeState state, H30RuntimeReason reason, const std::string & detail,
    bool latch_fault = false);
  void record_recoverable_reject(const std::string & detail);
  void reject(H30RuntimeReason reason, const std::string & detail);
  void refresh_freshness(TimePoint now);
  bool add_counter(std::uint64_t & counter);

  SensorConfiguration config_;
  std::unique_ptr<H30ByteSource> source_;
  H30YesenseDecoder decoder_;
  H30RuntimeHealth health_;
  std::chrono::steady_clock::duration source_timeout_{};
  // Linux read在poll开始后完成，接收时间允许在本轮入口时间之后小幅推进。
  std::chrono::steady_clock::duration maximum_receive_skew_{};
  std::optional<TimePoint> last_sample_at_;
  std::optional<std::int64_t> last_source_stamp_ns_;
  TimePoint activated_at_{};
  bool active_{};
};

std::unique_ptr<H30ByteSource> make_linux_h30_source(const SensorConfiguration & config);
const char * h30_runtime_state_name(H30RuntimeState state) noexcept;
const char * h30_runtime_reason_name(H30RuntimeReason reason) noexcept;

}  // namespace tjy_forklift_sensors

#endif  // TJY_FORKLIFT_SENSORS__H30_SERIAL_RUNTIME_HPP_
