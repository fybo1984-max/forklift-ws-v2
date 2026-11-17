#include "tjy_forklift_hardware/protocol.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>

namespace tjy_forklift_hardware
{
namespace
{

void validate_calibration(const ProtocolCalibration & calibration)
{
  if (!std::isfinite(calibration.traction_speed_per_rpm_mps) ||
    calibration.traction_speed_per_rpm_mps <= 0.0 ||
    (calibration.traction_feedback_direction_sign != 1 &&
    calibration.traction_feedback_direction_sign != -1))
  {
    throw std::invalid_argument("traction speed scale must be finite and positive");
  }
  if (!std::isfinite(calibration.steering_raw_per_degree) ||
    calibration.steering_raw_per_degree <= 0.0)
  {
    throw std::invalid_argument("steering scale must be finite and positive");
  }
  if (!std::isfinite(calibration.lift_reference_height_m) ||
    !std::isfinite(calibration.lift_meters_per_count) ||
    calibration.lift_meters_per_count <= 0.0)
  {
    throw std::invalid_argument("lift calibration must be finite with a positive scale");
  }
}

void require_dlc(const CanFrame & frame, std::uint8_t expected)
{
  if (frame.dlc != expected) {
    throw std::invalid_argument(
            "CAN 0x" + std::to_string(frame.id) + " DLC does not match its contract");
  }
}

std::uint16_t read_u16_le(const std::uint8_t * bytes)
{
  return static_cast<std::uint16_t>(bytes[0]) |
         static_cast<std::uint16_t>(static_cast<std::uint16_t>(bytes[1]) << 8U);
}

std::int16_t read_i16_le(const std::uint8_t * bytes)
{
  const auto value = read_u16_le(bytes);
  std::int16_t result{};
  static_assert(sizeof(result) == sizeof(value));
  std::memcpy(&result, &value, sizeof(result));
  return result;
}

std::int32_t read_i32_le(const std::uint8_t * bytes)
{
  const auto value = static_cast<std::uint32_t>(bytes[0]) |
    (static_cast<std::uint32_t>(bytes[1]) << 8U) |
    (static_cast<std::uint32_t>(bytes[2]) << 16U) |
    (static_cast<std::uint32_t>(bytes[3]) << 24U);
  std::int32_t result{};
  static_assert(sizeof(result) == sizeof(value));
  std::memcpy(&result, &value, sizeof(result));
  return result;
}

void write_u16_le(std::array<std::uint8_t, 8> & bytes, std::uint16_t value)
{
  bytes[0] = static_cast<std::uint8_t>(value & 0xFFU);
  bytes[1] = static_cast<std::uint8_t>((value >> 8U) & 0xFFU);
}

}  // namespace

bool CanFrame::operator==(const CanFrame & other) const
{
  return id == other.id && dlc == other.dlc && data == other.data;
}

CanFrame make_frame(std::uint16_t id, std::initializer_list<std::uint8_t> bytes)
{
  if (id > 0x7FFU) {
    throw std::invalid_argument("only standard 11-bit CAN identifiers are admitted");
  }
  if (bytes.size() > 8U) {
    throw std::invalid_argument("Classic CAN payload exceeds eight bytes");
  }
  CanFrame frame;
  frame.id = id;
  frame.dlc = static_cast<std::uint8_t>(bytes.size());
  std::copy(bytes.begin(), bytes.end(), frame.data.begin());
  return frame;
}

double traction_rpm_to_speed_mps(
  std::int16_t rpm, const ProtocolCalibration & calibration)
{
  validate_calibration(calibration);
  return static_cast<double>(rpm) * calibration.traction_speed_per_rpm_mps *
         static_cast<double>(calibration.traction_feedback_direction_sign);
}

double steering_raw_to_angle_deg(
  std::int32_t raw, const ProtocolCalibration & calibration, bool * in_documented_gap)
{
  validate_calibration(calibration);
  const bool in_gap = raw >= 55443 && raw <= 55445;
  if (in_documented_gap != nullptr) {
    *in_documented_gap = in_gap;
  }
  if (raw >= 0 && raw <= calibration.steering_center_raw) {
    return 0.0;
  }
  return (static_cast<double>(raw) - calibration.steering_center_raw) /
         calibration.steering_raw_per_degree;
}

std::int32_t steering_angle_deg_to_raw(
  double angle_deg, const ProtocolCalibration & calibration)
{
  validate_calibration(calibration);
  if (!std::isfinite(angle_deg)) {
    throw std::invalid_argument("steering angle must be finite");
  }
  if (angle_deg == 0.0) {
    return calibration.steering_center_raw;
  }
  const double unrounded = calibration.steering_center_raw +
    angle_deg * calibration.steering_raw_per_degree;
  if (unrounded < static_cast<double>(std::numeric_limits<std::int32_t>::min()) ||
    unrounded > static_cast<double>(std::numeric_limits<std::int32_t>::max()))
  {
    throw std::out_of_range("steering target does not fit signed 32-bit wire field");
  }
  auto raw = static_cast<std::int32_t>(std::llround(unrounded));
  if (angle_deg > 0.0 && raw < 55446) {
    raw = 55446;
  } else if (angle_deg < 0.0 && raw >= 0) {
    const double first_right_angle =
      (-1.0 - calibration.steering_center_raw) / calibration.steering_raw_per_degree;
    raw = std::abs(angle_deg) < std::abs(first_right_angle) / 2.0 ?
      calibration.steering_center_raw : -1;
  }
  return raw;
}

double lift_encoder_to_height_m(
  std::uint16_t raw, const ProtocolCalibration & calibration)
{
  validate_calibration(calibration);
  return calibration.lift_reference_height_m +
         (static_cast<double>(raw) - calibration.lift_reference_raw) *
         calibration.lift_meters_per_count;
}

std::optional<Feedback> decode_feedback(
  const CanFrame & frame, const ProtocolCalibration & calibration)
{
  validate_calibration(calibration);
  if (frame.id > 0x7FFU || frame.dlc > frame.data.size()) {
    throw std::invalid_argument("feedback is not a valid standard Classic CAN frame");
  }
  switch (frame.id) {
    case kTractionFeedbackId: {
      require_dlc(frame, 8);
      const auto rpm = read_i16_le(frame.data.data());
      return TractionFeedback{rpm, traction_rpm_to_speed_mps(rpm, calibration)};
    }
    case kFaultFeedbackId: {
      require_dlc(frame, 8);
      const auto code = read_u16_le(frame.data.data());
      return ControllerFaultFeedback{code, code != 0U};
    }
    case kSteeringFeedbackId: {
      require_dlc(frame, 7);
      const auto raw = read_i32_le(frame.data.data() + 2);
      bool in_gap = false;
      const auto angle = steering_raw_to_angle_deg(raw, calibration, &in_gap);
      return SteeringFeedback{raw, angle, in_gap};
    }
    case kForkHeightPdoId: {
      require_dlc(frame, 6);
      const auto raw = read_u16_le(frame.data.data());
      return ForkHeightFeedback{
        raw, lift_encoder_to_height_m(raw, calibration), true, true};
    }
    case kHeightResponseId: {
      require_dlc(frame, 8);
      const auto raw = read_u16_le(frame.data.data() + 4);
      const bool header_valid = frame.data[0] == 0x43 && frame.data[1] == 0x04 &&
        frame.data[2] == 0x60 && frame.data[3] == 0x00;
      return ForkHeightFeedback{
        raw, lift_encoder_to_height_m(raw, calibration), header_valid, false};
    }
    case kBatteryFeedbackId:
      require_dlc(frame, 8);
      return BatteryFeedback{
        static_cast<double>(frame.data[4]) * 0.4,
        static_cast<std::int16_t>(static_cast<int>(frame.data[5]) - 40)};
    case kControlPrefixId:
      require_dlc(frame, 0);
      return SteeringHeartbeat{frame.dlc};
    default:
      return std::nullopt;
  }
}

std::array<CanFrame, 3> build_drive_lift_group(
  DriveLiftAction action, std::uint16_t demand)
{
  CanFrame prefix = make_frame(kControlPrefixId, {});
  CanFrame lift = make_frame(kLiftCommandId, {0, 0, 0, 0, 0, 0, 0, 0});
  CanFrame drive = make_frame(kDriveCommandId, {0, 0, 0, 0, 0, 0, 0, 0});

  switch (action) {
    case DriveLiftAction::kStop:
      drive.data[2] = 0x13;
      break;
    case DriveLiftAction::kForward:
      write_u16_le(drive.data, demand);
      drive.data[2] = 0x47;
      break;
    case DriveLiftAction::kReverse:
      write_u16_le(drive.data, demand);
      drive.data[2] = 0x87;
      break;
    case DriveLiftAction::kLiftUp:
      if (demand > 0xFFU) {
        throw std::invalid_argument("lift-up demand exceeds its one-byte wire field");
      }
      lift.data[0] = static_cast<std::uint8_t>(demand);
      drive.data[2] = 0x13;
      break;
    case DriveLiftAction::kLiftDown:
      if (demand > 0xFFU) {
        throw std::invalid_argument("lift-down demand exceeds its one-byte wire field");
      }
      drive.data[2] = 0x13;
      drive.data[5] = static_cast<std::uint8_t>(demand);
      break;
    default:
      throw std::invalid_argument("unknown drive/lift action");
  }
  return {prefix, lift, drive};
}

CanFrame build_steering_target(std::int32_t raw)
{
  const auto value = static_cast<std::uint32_t>(raw);
  return make_frame(kSteeringTargetId, {
    static_cast<std::uint8_t>(value & 0xFFU),
    static_cast<std::uint8_t>((value >> 8U) & 0xFFU),
    static_cast<std::uint8_t>((value >> 16U) & 0xFFU),
    static_cast<std::uint8_t>((value >> 24U) & 0xFFU),
    0x01, 0x3F, 0x10});
}

CanFrame build_fault_clear()
{
  return make_frame(0x000, {0x81, 0x00});
}

CanFrame build_contactor_close()
{
  return make_frame(0x000, {0x01, 0x00});
}

CanFrame build_height_query()
{
  return make_frame(kHeightQueryId, {0x40, 0x04, 0x60, 0x00, 0x00, 0x00, 0x00, 0x00});
}

}  // namespace tjy_forklift_hardware
