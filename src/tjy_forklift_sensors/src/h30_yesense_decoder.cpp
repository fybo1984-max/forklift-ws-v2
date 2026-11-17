#include "tjy_forklift_sensors/h30_yesense_decoder.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace tjy_forklift_sensors
{
namespace
{

constexpr std::uint8_t kHeader0 = 0x59U;
constexpr std::uint8_t kHeader1 = 0x53U;
constexpr std::size_t kHeaderBytes = 5U;
constexpr std::size_t kChecksumBytes = 2U;
constexpr std::size_t kMinimumFrameBytes = kHeaderBytes + kChecksumBytes;
constexpr std::size_t kMaximumBufferedBytes = 4096U;
constexpr double kPi = 3.141592653589793238462643383279502884;

std::uint16_t read_u16(const std::uint8_t * data) noexcept
{
  return static_cast<std::uint16_t>(data[0]) |
         static_cast<std::uint16_t>(static_cast<std::uint16_t>(data[1]) << 8U);
}

std::uint32_t read_u32(const std::uint8_t * data) noexcept
{
  return static_cast<std::uint32_t>(data[0]) |
         (static_cast<std::uint32_t>(data[1]) << 8U) |
         (static_cast<std::uint32_t>(data[2]) << 16U) |
         (static_cast<std::uint32_t>(data[3]) << 24U);
}

std::int32_t read_s32(const std::uint8_t * data) noexcept
{
  const auto bits = read_u32(data);
  if (bits <= static_cast<std::uint32_t>(std::numeric_limits<std::int32_t>::max())) {
    return static_cast<std::int32_t>(bits);
  }
  const auto magnitude = static_cast<std::int64_t>((~bits) + 1U);
  return static_cast<std::int32_t>(-magnitude);
}

std::array<double, 3> vector3(const std::uint8_t * data, double scale)
{
  return {
    static_cast<double>(read_s32(data)) * scale,
    static_cast<double>(read_s32(data + 4U)) * scale,
    static_cast<double>(read_s32(data + 8U)) * scale};
}

struct FrameParseResult
{
  std::optional<H30DecodedSample> sample;
  std::optional<H30DecodeFailure> failure;
};

FrameParseResult parse_frame(const std::uint8_t * frame, std::size_t frame_size)
{
  if (frame_size < kMinimumFrameBytes || frame[0] != kHeader0 || frame[1] != kHeader1) {
    return {{}, H30DecodeFailure{H30DecodeRejectReason::kPayload, "invalid frame envelope"}};
  }
  H30DecodedSample sample;
  sample.tid = read_u16(frame + 2U);
  if (sample.tid == 0U || sample.tid > 60000U) {
    return {{}, H30DecodeFailure{H30DecodeRejectReason::kTid, "TID is outside [1, 60000]"}};
  }

  const std::size_t payload_end = kHeaderBytes + frame[4U];
  bool has_acceleration = false;
  bool has_gyro = false;
  bool has_quaternion = false;
  bool has_sample_timestamp = false;
  for (std::size_t offset = kHeaderBytes; offset < payload_end;) {
    if (payload_end - offset < 2U) {
      return {{}, H30DecodeFailure{
          H30DecodeRejectReason::kPayload, "truncated TLV header"}};
    }
    const auto id = frame[offset];
    const auto length = static_cast<std::size_t>(frame[offset + 1U]);
    offset += 2U;
    if (length > payload_end - offset) {
      return {{}, H30DecodeFailure{
          H30DecodeRejectReason::kPayload, "TLV length exceeds payload"}};
    }
    const auto * value = frame + offset;
    switch (id) {
      case 0x10U:
        if (length != 12U || has_acceleration) {
          return {{}, H30DecodeFailure{
              H30DecodeRejectReason::kPayload, "invalid or duplicate acceleration TLV"}};
        }
        sample.linear_acceleration_mps2 = vector3(value, 1e-6);
        has_acceleration = true;
        break;
      case 0x20U:
        if (length != 12U || has_gyro) {
          return {{}, H30DecodeFailure{
              H30DecodeRejectReason::kPayload, "invalid or duplicate gyro TLV"}};
        }
        sample.angular_velocity_radps = vector3(value, 1e-6 * kPi / 180.0);
        has_gyro = true;
        break;
      case 0x41U:
        if (length != 16U || has_quaternion) {
          return {{}, H30DecodeFailure{
              H30DecodeRejectReason::kPayload, "invalid or duplicate quaternion TLV"}};
        }
        sample.orientation_xyzw = {
          static_cast<double>(read_s32(value + 4U)) * 1e-6,
          static_cast<double>(read_s32(value + 8U)) * 1e-6,
          static_cast<double>(read_s32(value + 12U)) * 1e-6,
          static_cast<double>(read_s32(value)) * 1e-6};
        sample.has_orientation = true;
        has_quaternion = true;
        break;
      case 0x51U:
        if (length != 4U || has_sample_timestamp) {
          return {{}, H30DecodeFailure{
              H30DecodeRejectReason::kPayload, "invalid or duplicate sample timestamp TLV"}};
        }
        sample.device_sample_timestamp = read_u32(value);
        has_sample_timestamp = true;
        break;
      default:
        // Other documented Yesense fields are structurally skipped. They are
        // not used for localization and cannot change the admitted IMU values.
        break;
    }
    offset += length;
  }
  if (!has_acceleration || !has_gyro) {
    return {{}, H30DecodeFailure{
        H30DecodeRejectReason::kRequiredMeasurement,
        "frame does not contain both acceleration and gyro measurements"}};
  }
  return {std::move(sample), {}};
}

}  // namespace

H30DecodeBatch H30YesenseDecoder::consume(const std::uint8_t * data, std::size_t size)
{
  H30DecodeBatch output;
  if (data == nullptr && size != 0U) {
    output.failures.push_back({H30DecodeRejectReason::kPayload, "null input with nonzero size"});
    return output;
  }
  if (size > kMaximumBufferedBytes) {
    data += size - kMaximumBufferedBytes;
    size = kMaximumBufferedBytes;
    buffer_.clear();
    output.failures.push_back({
        H30DecodeRejectReason::kBufferOverflow, "input exceeded bounded decoder capacity"});
  } else if (buffer_.size() + size > kMaximumBufferedBytes) {
    const auto discard = buffer_.size() + size - kMaximumBufferedBytes;
    buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(discard));
    output.failures.push_back({
        H30DecodeRejectReason::kBufferOverflow, "stream backlog exceeded bounded decoder capacity"});
  }
  if (size != 0U) {
    buffer_.insert(buffer_.end(), data, data + size);
  }

  while (true) {
    std::size_t header_offset = buffer_.size();
    for (std::size_t index = 0U; index + 1U < buffer_.size(); ++index) {
      if (buffer_[index] == kHeader0 && buffer_[index + 1U] == kHeader1) {
        header_offset = index;
        break;
      }
    }
    if (header_offset == buffer_.size()) {
      const bool retain_prefix = !buffer_.empty() && buffer_.back() == kHeader0;
      buffer_.clear();
      if (retain_prefix) {
        buffer_.push_back(kHeader0);
      }
      break;
    }
    if (header_offset != 0U) {
      buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(header_offset));
    }
    if (buffer_.size() < kHeaderBytes) {
      break;
    }
    const std::size_t frame_size = kMinimumFrameBytes + buffer_[4U];
    if (buffer_.size() < frame_size) {
      break;
    }
    std::uint8_t ck1 = 0U;
    std::uint8_t ck2 = 0U;
    for (std::size_t index = 2U; index < frame_size - kChecksumBytes; ++index) {
      ck1 = static_cast<std::uint8_t>(ck1 + buffer_[index]);
      ck2 = static_cast<std::uint8_t>(ck2 + ck1);
    }
    if (buffer_[frame_size - 2U] != ck1 || buffer_[frame_size - 1U] != ck2) {
      if (synchronized_) {
        output.failures.push_back({
            H30DecodeRejectReason::kChecksum, "Yesense CK1/CK2 checksum mismatch"});
      }
      buffer_.erase(buffer_.begin());
      continue;
    }
    auto parsed = parse_frame(buffer_.data(), frame_size);
    if (parsed.sample) {
      synchronized_ = true;
      output.samples.push_back(std::move(*parsed.sample));
    } else if (parsed.failure && synchronized_) {
      output.failures.push_back(std::move(*parsed.failure));
    }
    buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(frame_size));
  }
  return output;
}

H30DecodeBatch H30YesenseDecoder::consume(const std::vector<std::uint8_t> & bytes)
{
  return consume(bytes.data(), bytes.size());
}

void H30YesenseDecoder::reset() noexcept
{
  buffer_.clear();
  synchronized_ = false;
}

std::size_t H30YesenseDecoder::buffered_bytes() const noexcept
{
  return buffer_.size();
}

sensor_msgs::msg::Imu h30_sample_to_imu(
  const H30DecodedSample & sample,
  const builtin_interfaces::msg::Time & source_stamp,
  const std::string & frame_id)
{
  if (frame_id.empty()) {
    throw std::invalid_argument("H30 frame_id must not be empty");
  }
  sensor_msgs::msg::Imu message;
  message.header.stamp = source_stamp;
  message.header.frame_id = frame_id;
  message.angular_velocity.x = sample.angular_velocity_radps[0];
  message.angular_velocity.y = sample.angular_velocity_radps[1];
  message.angular_velocity.z = sample.angular_velocity_radps[2];
  message.linear_acceleration.x = sample.linear_acceleration_mps2[0];
  message.linear_acceleration.y = sample.linear_acceleration_mps2[1];
  message.linear_acceleration.z = sample.linear_acceleration_mps2[2];
  if (sample.has_orientation) {
    message.orientation.x = sample.orientation_xyzw[0];
    message.orientation.y = sample.orientation_xyzw[1];
    message.orientation.z = sample.orientation_xyzw[2];
    message.orientation.w = sample.orientation_xyzw[3];
  } else {
    message.orientation.w = 1.0;
    message.orientation_covariance[0] = -1.0;
  }
  return message;
}

const char * h30_decode_reject_reason_name(H30DecodeRejectReason reason) noexcept
{
  switch (reason) {
    case H30DecodeRejectReason::kBufferOverflow: return "buffer_overflow";
    case H30DecodeRejectReason::kChecksum: return "checksum";
    case H30DecodeRejectReason::kPayload: return "payload";
    case H30DecodeRejectReason::kRequiredMeasurement: return "required_measurement";
    case H30DecodeRejectReason::kTid: return "tid";
  }
  return "unknown";
}

}  // namespace tjy_forklift_sensors
