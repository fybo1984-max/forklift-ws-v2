#ifndef TJY_FORKLIFT_HARDWARE__PROTOCOL_HPP_
#define TJY_FORKLIFT_HARDWARE__PROTOCOL_HPP_

#include <array>
#include <cstdint>
#include <initializer_list>
#include <optional>
#include <string>
#include <variant>
#include <vector>

namespace tjy_forklift_hardware
{

// These identifiers and byte positions are the verified wire protocol, not
// field-tunable values. Timing and physical calibration remain in vehicle.yaml.
constexpr std::uint16_t kControlPrefixId = 0x080;
constexpr std::uint16_t kBatteryFeedbackId = 0x115;
constexpr std::uint16_t kTractionFeedbackId = 0x188;
constexpr std::uint16_t kSteeringFeedbackId = 0x18F;
constexpr std::uint16_t kForkHeightPdoId = 0x1A0;
constexpr std::uint16_t kDriveCommandId = 0x208;
constexpr std::uint16_t kSteeringTargetId = 0x20F;
constexpr std::uint16_t kFaultFeedbackId = 0x288;
constexpr std::uint16_t kLiftCommandId = 0x308;
constexpr std::uint16_t kHeightResponseId = 0x5A0;
constexpr std::uint16_t kHeightQueryId = 0x620;

struct CanFrame
{
  std::uint16_t id{};
  std::uint8_t dlc{};
  std::array<std::uint8_t, 8> data{};

  bool operator==(const CanFrame & other) const;
};

struct ProtocolCalibration
{
  double traction_speed_per_rpm_mps{};
  std::int32_t steering_center_raw{};
  double steering_raw_per_degree{};
  std::uint16_t lift_reference_raw{};
  double lift_reference_height_m{};
  double lift_meters_per_count{};
  // 0x188原始符号到base_footprint +x的安装极性，只能为+1或-1。
  std::int8_t traction_feedback_direction_sign{1};
};

struct TractionFeedback
{
  std::int16_t rpm{};
  double speed_mps{};
};

struct ControllerFaultFeedback
{
  std::uint16_t code{};
  bool active{};
};

struct SteeringFeedback
{
  std::int32_t encoder_raw{};
  double angle_deg{};
  bool in_documented_gap{};
};

struct ForkHeightFeedback
{
  std::uint16_t encoder_raw{};
  double height_m{};
  bool service_data_header_valid{};
  bool from_periodic_pdo{};
};

struct BatteryFeedback
{
  double state_of_charge_percent{};
  std::int16_t maximum_temperature_c{};
};

struct SteeringHeartbeat
{
  std::uint8_t dlc{};
};

using Feedback = std::variant<
  TractionFeedback,
  ControllerFaultFeedback,
  SteeringFeedback,
  ForkHeightFeedback,
  BatteryFeedback,
  SteeringHeartbeat>;

enum class DriveLiftAction
{
  kStop,
  kForward,
  kReverse,
  kLiftUp,
  kLiftDown,
};

CanFrame make_frame(std::uint16_t id, std::initializer_list<std::uint8_t> bytes);
std::optional<Feedback> decode_feedback(
  const CanFrame & frame, const ProtocolCalibration & calibration);

double traction_rpm_to_speed_mps(std::int16_t rpm, const ProtocolCalibration & calibration);
double steering_raw_to_angle_deg(
  std::int32_t raw, const ProtocolCalibration & calibration, bool * in_documented_gap = nullptr);
std::int32_t steering_angle_deg_to_raw(
  double angle_deg, const ProtocolCalibration & calibration);
double lift_encoder_to_height_m(
  std::uint16_t raw, const ProtocolCalibration & calibration);

std::array<CanFrame, 3> build_drive_lift_group(
  DriveLiftAction action, std::uint16_t demand);
CanFrame build_steering_target(std::int32_t raw);
CanFrame build_fault_clear();
CanFrame build_contactor_close();
CanFrame build_height_query();

}  // namespace tjy_forklift_hardware

#endif  // TJY_FORKLIFT_HARDWARE__PROTOCOL_HPP_
