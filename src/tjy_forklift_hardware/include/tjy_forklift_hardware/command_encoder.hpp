#ifndef TJY_FORKLIFT_HARDWARE__COMMAND_ENCODER_HPP_
#define TJY_FORKLIFT_HARDWARE__COMMAND_ENCODER_HPP_

#include <cstdint>
#include <optional>

#include "tjy_forklift_hardware/command_arbiter.hpp"
#include "tjy_forklift_hardware/protocol.hpp"

namespace tjy_forklift_hardware
{

struct CommandEncoderConfig
{
  // Geometry is expressed in base_footprint: +x is the red vehicle front,
  // +y is left, +yaw is counter-clockwise. Length and speed use SI units.
  double effective_wheelbase_m{};
  double normal_steering_limit_rad{};
  double docking_pivot_limit_rad{};
  double wheel_speed_limit_mps{};
  std::uint16_t minimum_nonzero_traction_demand{};
  std::uint16_t maximum_traction_demand{};
  std::int32_t steering_raw_min{};
  std::int32_t steering_raw_max{};
  ProtocolCalibration protocol;
};

enum class CommandEncodingStatus
{
  kEncoded,
  // A zero base command selects the measured-angle parking scheduler; it must
  // not silently manufacture a steering-centre command.
  kParkRequested,
  kRejectedNonFinite,
  kRejectedInPlaceTurn,
  kRejectedBelowMinimumDemand,
  kRejectedOutOfRange,
  kRejectedInternal,
};

struct EncodedBaseMotion
{
  CommandEncodingStatus status{CommandEncodingStatus::kRejectedInternal};
  DriveLiftAction drive_action{DriveLiftAction::kStop};
  std::uint16_t traction_demand{};
  std::optional<std::int32_t> steering_target_raw;
  double requested_steering_angle_rad{};
  double encoded_steering_angle_rad{};
  double encoded_wheel_speed_mps{};
  double realized_linear_x_mps{};
  double realized_angular_z_rad_s{};
  bool steering_saturated{false};
  bool traction_saturated{false};
};

struct EncodedSteeringPreparation
{
  CommandEncodingStatus status{CommandEncodingStatus::kRejectedInternal};
  std::optional<std::int32_t> steering_target_raw;
  double encoded_angle_rad{};
};

struct EncodedDockingPivot
{
  CommandEncodingStatus status{CommandEncodingStatus::kRejectedInternal};
  DriveLiftAction drive_action{DriveLiftAction::kStop};
  std::uint16_t traction_demand{};
  std::optional<std::int32_t> steering_target_raw;
  double encoded_steering_angle_rad{};
  double encoded_wheel_speed_mps{};
  double realized_angular_z_rad_s{};
  bool traction_saturated{false};
};

// Pure conversion from arbiter SI intents into the verified wire-domain
// quantities. It cannot schedule, send, open CAN, or override a safety gate.
class CommandEncoder final
{
public:
  explicit CommandEncoder(CommandEncoderConfig config);

  EncodedBaseMotion encode_base_motion(const BaseMotionIntent & intent) const noexcept;
  EncodedSteeringPreparation encode_steering_preparation(
    const SteeringPreparationIntent & intent) const noexcept;
  EncodedDockingPivot encode_docking_pivot(
    const DockingPivotIntent & intent) const noexcept;

private:
  CommandEncoderConfig config_;
};

}  // namespace tjy_forklift_hardware

#endif  // TJY_FORKLIFT_HARDWARE__COMMAND_ENCODER_HPP_
