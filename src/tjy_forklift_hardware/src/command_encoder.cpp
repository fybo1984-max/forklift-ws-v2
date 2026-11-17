#include "tjy_forklift_hardware/command_encoder.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <stdexcept>

namespace tjy_forklift_hardware
{
namespace
{

constexpr double kPi = 3.14159265358979323846;

double radians_to_degrees(double radians) noexcept
{
  return radians * 180.0 / kPi;
}

double degrees_to_radians(double degrees) noexcept
{
  return degrees * kPi / 180.0;
}

bool finite(double value) noexcept
{
  return std::isfinite(value);
}

}  // namespace

CommandEncoder::CommandEncoder(CommandEncoderConfig config)
: config_(config)
{
  if (!finite(config_.effective_wheelbase_m) || config_.effective_wheelbase_m <= 0.0 ||
    !finite(config_.normal_steering_limit_rad) || config_.normal_steering_limit_rad <= 0.0 ||
    config_.normal_steering_limit_rad > kPi / 2.0 ||
    !finite(config_.docking_pivot_limit_rad) ||
    config_.docking_pivot_limit_rad < config_.normal_steering_limit_rad ||
    config_.docking_pivot_limit_rad > kPi / 2.0 ||
    !finite(config_.wheel_speed_limit_mps) || config_.wheel_speed_limit_mps <= 0.0 ||
    config_.minimum_nonzero_traction_demand == 0U ||
    config_.maximum_traction_demand < config_.minimum_nonzero_traction_demand ||
    config_.steering_raw_min >= config_.steering_raw_max ||
    config_.wheel_speed_limit_mps / config_.protocol.traction_speed_per_rpm_mps >
    static_cast<double>(std::numeric_limits<std::int64_t>::max() - 1))
  {
    throw std::invalid_argument("command encoder configuration is unsafe or contradictory");
  }

  // These conversions validate the shared protocol calibration and prove that
  // the admitted docking endpoints fit the configured raw envelope.
  const auto right = steering_angle_deg_to_raw(
    -radians_to_degrees(config_.docking_pivot_limit_rad), config_.protocol);
  const auto left = steering_angle_deg_to_raw(
    radians_to_degrees(config_.docking_pivot_limit_rad), config_.protocol);
  if (right < config_.steering_raw_min || left > config_.steering_raw_max) {
    throw std::invalid_argument("docking steering endpoint exceeds calibrated raw envelope");
  }
}

EncodedBaseMotion CommandEncoder::encode_base_motion(
  const BaseMotionIntent & intent) const noexcept
{
  EncodedBaseMotion result;
  if (!finite(intent.linear_x_mps) || !finite(intent.angular_z_rad_s)) {
    result.status = CommandEncodingStatus::kRejectedNonFinite;
    return result;
  }
  if (intent.linear_x_mps == 0.0) {
    result.status = intent.angular_z_rad_s == 0.0 ?
      CommandEncodingStatus::kParkRequested :
      CommandEncodingStatus::kRejectedInPlaceTurn;
    return result;
  }

  try {
    // The steered/driven wheel is +wheelbase along base +x. This front-steer
    // equivalent makes reverse steering signs emerge from v rather than an
    // extra empirical sign flip.
    result.requested_steering_angle_rad = std::atan(
      intent.angular_z_rad_s * config_.effective_wheelbase_m /
      intent.linear_x_mps);
    const double limited_angle = std::clamp(
      result.requested_steering_angle_rad,
      -config_.normal_steering_limit_rad,
      config_.normal_steering_limit_rad);
    result.steering_saturated = limited_angle != result.requested_steering_angle_rad;

    const auto raw = steering_angle_deg_to_raw(
      radians_to_degrees(limited_angle), config_.protocol);
    if (raw < config_.steering_raw_min || raw > config_.steering_raw_max) {
      result.status = CommandEncodingStatus::kRejectedOutOfRange;
      return result;
    }
    result.steering_target_raw = raw;
    result.encoded_steering_angle_rad = degrees_to_radians(
      steering_raw_to_angle_deg(raw, config_.protocol));

    const double cosine = std::cos(result.encoded_steering_angle_rad);
    if (!finite(cosine) || cosine <= 0.0) {
      result.status = CommandEncodingStatus::kRejectedOutOfRange;
      result.steering_target_raw.reset();
      return result;
    }
    const double requested_wheel_speed = intent.linear_x_mps / cosine;
    const double limited_wheel_speed = std::clamp(
      requested_wheel_speed,
      -config_.wheel_speed_limit_mps,
      config_.wheel_speed_limit_mps);
    result.traction_saturated = limited_wheel_speed != requested_wheel_speed;

    const auto signed_demand = static_cast<std::int64_t>(std::llround(
      limited_wheel_speed / config_.protocol.traction_speed_per_rpm_mps));
    const auto magnitude = static_cast<std::uint64_t>(std::llabs(signed_demand));
    if (magnitude < config_.minimum_nonzero_traction_demand) {
      result.status = CommandEncodingStatus::kRejectedBelowMinimumDemand;
      result.steering_target_raw.reset();
      return result;
    }
    const auto admitted_magnitude = std::min<std::uint64_t>(
      magnitude, config_.maximum_traction_demand);
    result.traction_saturated = result.traction_saturated || admitted_magnitude != magnitude;
    result.traction_demand = static_cast<std::uint16_t>(admitted_magnitude);
    result.drive_action = signed_demand > 0 ?
      DriveLiftAction::kForward : DriveLiftAction::kReverse;
    const double direction = signed_demand > 0 ? 1.0 : -1.0;
    result.encoded_wheel_speed_mps = direction *
      static_cast<double>(result.traction_demand) *
      config_.protocol.traction_speed_per_rpm_mps;
    result.realized_linear_x_mps =
      result.encoded_wheel_speed_mps * cosine;
    result.realized_angular_z_rad_s =
      result.realized_linear_x_mps * std::tan(result.encoded_steering_angle_rad) /
      config_.effective_wheelbase_m;
    result.status = CommandEncodingStatus::kEncoded;
    return result;
  } catch (...) {
    result = EncodedBaseMotion{};
    result.status = CommandEncodingStatus::kRejectedInternal;
    return result;
  }
}

EncodedSteeringPreparation CommandEncoder::encode_steering_preparation(
  const SteeringPreparationIntent & intent) const noexcept
{
  EncodedSteeringPreparation result;
  if (!finite(intent.target_angle_rad)) {
    result.status = CommandEncodingStatus::kRejectedNonFinite;
    return result;
  }
  if (std::abs(intent.target_angle_rad) > config_.docking_pivot_limit_rad) {
    result.status = CommandEncodingStatus::kRejectedOutOfRange;
    return result;
  }
  try {
    const auto raw = steering_angle_deg_to_raw(
      radians_to_degrees(intent.target_angle_rad), config_.protocol);
    if (raw < config_.steering_raw_min || raw > config_.steering_raw_max) {
      result.status = CommandEncodingStatus::kRejectedOutOfRange;
      return result;
    }
    result.steering_target_raw = raw;
    result.encoded_angle_rad = degrees_to_radians(
      steering_raw_to_angle_deg(raw, config_.protocol));
    result.status = CommandEncodingStatus::kEncoded;
    return result;
  } catch (...) {
    result = EncodedSteeringPreparation{};
    result.status = CommandEncodingStatus::kRejectedInternal;
    return result;
  }
}

EncodedDockingPivot CommandEncoder::encode_docking_pivot(
  const DockingPivotIntent & intent) const noexcept
{
  EncodedDockingPivot result;
  if (!finite(intent.target_angle_rad) || !finite(intent.angular_z_rad_s))
  {
    result.status = CommandEncodingStatus::kRejectedNonFinite;
    return result;
  }
  // 站点旋转只允许核准的正负90度端点。普通小角度转向继续走自行车模型，
  // 不能借Pivot绕过45度导航限幅。
  if (intent.angular_z_rad_s == 0.0 ||
    std::abs(std::abs(intent.target_angle_rad) - config_.docking_pivot_limit_rad) > 1.0e-9)
  {
    result.status = CommandEncodingStatus::kRejectedOutOfRange;
    return result;
  }
  try {
    const auto raw = steering_angle_deg_to_raw(
      radians_to_degrees(intent.target_angle_rad), config_.protocol);
    if (raw < config_.steering_raw_min || raw > config_.steering_raw_max) {
      result.status = CommandEncodingStatus::kRejectedOutOfRange;
      return result;
    }
    result.steering_target_raw = raw;
    result.encoded_steering_angle_rad = degrees_to_radians(
      steering_raw_to_angle_deg(raw, config_.protocol));

    const double sine = std::sin(result.encoded_steering_angle_rad);
    if (!finite(sine) || std::abs(sine) < 0.999) {
      result.status = CommandEncodingStatus::kRejectedOutOfRange;
      result.steering_target_raw.reset();
      return result;
    }
    // base_footprint位于固定承载轮轴中心；舵驱轮在+x方向一个轴距。
    // 90度舵角时车轮切向速度v_wheel = yaw_rate * wheelbase / sin(delta)。
    const double requested_wheel_speed =
      intent.angular_z_rad_s * config_.effective_wheelbase_m / sine;
    const double limited_wheel_speed = std::clamp(
      requested_wheel_speed, -config_.wheel_speed_limit_mps,
      config_.wheel_speed_limit_mps);
    result.traction_saturated = limited_wheel_speed != requested_wheel_speed;
    const auto signed_demand = static_cast<std::int64_t>(std::llround(
      limited_wheel_speed / config_.protocol.traction_speed_per_rpm_mps));
    const auto magnitude = static_cast<std::uint64_t>(std::llabs(signed_demand));
    if (magnitude < config_.minimum_nonzero_traction_demand) {
      result.status = CommandEncodingStatus::kRejectedBelowMinimumDemand;
      result.steering_target_raw.reset();
      return result;
    }
    const auto admitted_magnitude = std::min<std::uint64_t>(
      magnitude, config_.maximum_traction_demand);
    result.traction_saturated = result.traction_saturated || admitted_magnitude != magnitude;
    result.traction_demand = static_cast<std::uint16_t>(admitted_magnitude);
    result.drive_action = signed_demand > 0 ?
      DriveLiftAction::kForward : DriveLiftAction::kReverse;
    const double direction = signed_demand > 0 ? 1.0 : -1.0;
    result.encoded_wheel_speed_mps = direction *
      static_cast<double>(result.traction_demand) *
      config_.protocol.traction_speed_per_rpm_mps;
    result.realized_angular_z_rad_s =
      result.encoded_wheel_speed_mps * sine / config_.effective_wheelbase_m;
    result.status = CommandEncodingStatus::kEncoded;
    return result;
  } catch (...) {
    result = EncodedDockingPivot{};
    result.status = CommandEncodingStatus::kRejectedInternal;
    return result;
  }
}

}  // namespace tjy_forklift_hardware
