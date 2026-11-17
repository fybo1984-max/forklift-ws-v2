#ifndef TJY_FORKLIFT_SENSORS__H30_YESENSE_DECODER_HPP_
#define TJY_FORKLIFT_SENSORS__H30_YESENSE_DECODER_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include <builtin_interfaces/msg/time.hpp>
#include <sensor_msgs/msg/imu.hpp>

namespace tjy_forklift_sensors
{

enum class H30DecodeRejectReason : std::uint16_t
{
  kBufferOverflow = 32U,
  kChecksum = 33U,
  kPayload = 34U,
  kRequiredMeasurement = 35U,
  kTid = 36U,
};

struct H30DecodedSample
{
  std::uint16_t tid{};
  // H30 acceleration is decoded directly to m/s^2 in sensor axes.
  std::array<double, 3> linear_acceleration_mps2{};
  // H30 wire gyro values are degree/s and are converted here to rad/s.
  std::array<double, 3> angular_velocity_radps{};
  // ROS order is x/y/z/w. The wire order is q0(w), q1(x), q2(y), q3(z).
  std::array<double, 4> orientation_xyzw{};
  bool has_orientation{};
  std::optional<std::uint32_t> device_sample_timestamp;
};

struct H30DecodeFailure
{
  H30DecodeRejectReason reason{H30DecodeRejectReason::kPayload};
  std::string detail;
};

struct H30DecodeBatch
{
  std::vector<H30DecodedSample> samples;
  std::vector<H30DecodeFailure> failures;
};

// Streaming decoder for the evidence-backed Yesense standard-output binary
// protocol. It owns only bounded memory and has no serial, ROS graph, CAN, or
// vehicle-output access.
class H30YesenseDecoder final
{
public:
  H30DecodeBatch consume(const std::uint8_t * data, std::size_t size);
  H30DecodeBatch consume(const std::vector<std::uint8_t> & bytes);
  void reset() noexcept;
  std::size_t buffered_bytes() const noexcept;

private:
  std::vector<std::uint8_t> buffer_;
  // 串口可从任意字节开始；首个完整合法帧建立同步，之后任何坏帧才属于链路故障。
  bool synchronized_{};
};

sensor_msgs::msg::Imu h30_sample_to_imu(
  const H30DecodedSample & sample,
  const builtin_interfaces::msg::Time & source_stamp,
  const std::string & frame_id);

const char * h30_decode_reject_reason_name(H30DecodeRejectReason reason) noexcept;

}  // namespace tjy_forklift_sensors

#endif  // TJY_FORKLIFT_SENSORS__H30_YESENSE_DECODER_HPP_
