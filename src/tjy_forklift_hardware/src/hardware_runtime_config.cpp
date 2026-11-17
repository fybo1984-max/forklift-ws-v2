#include "tjy_forklift_hardware/hardware_runtime_config.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace tjy_forklift_hardware
{
namespace
{

constexpr double kPi = 3.14159265358979323846;

std::chrono::nanoseconds seconds_to_nanoseconds(double seconds, const char * label)
{
  constexpr long double kNanosecondsPerSecond = 1000000000.0L;
  const long double nanoseconds =
    static_cast<long double>(seconds) * kNanosecondsPerSecond;
  if (!std::isfinite(seconds) || seconds <= 0.0 ||
    nanoseconds > static_cast<long double>(std::numeric_limits<std::int64_t>::max()))
  {
    throw std::invalid_argument(std::string(label) + " must be a positive duration");
  }
  return std::chrono::nanoseconds{
    static_cast<std::int64_t>(std::llround(nanoseconds))};
}

std::uint32_t feedback_bit(FeedbackChannel channel)
{
  return 1U << static_cast<std::uint8_t>(channel);
}

}  // namespace

HardwareRuntimeConfig make_hardware_runtime_config(
  const tjy_forklift_config::VehicleConfiguration & vehicle,
  CanOwnerOperatingMode operating_mode)
{
  switch (operating_mode) {
    case CanOwnerOperatingMode::kProduction:
    case CanOwnerOperatingMode::kParkOnlyAcceptance:
    case CanOwnerOperatingMode::kMotionAcceptance:
      break;
    default:
      throw std::invalid_argument("hardware runtime operating mode is invalid");
  }
  if (vehicle.can.topology != "dual_direct" ||
    vehicle.can.driver_api != "socketcan_netdev" ||
    vehicle.can.owner_lock_directory != "/run/lock" ||
    vehicle.can.drive_lift.interface.empty() ||
    vehicle.can.steering.interface.empty() ||
    vehicle.can.drive_lift.interface == vehicle.can.steering.interface)
  {
    throw std::invalid_argument("hardware runtime requires two distinct SocketCAN PCAN interfaces");
  }
  if (vehicle.steering.raw_right_90deg < std::numeric_limits<std::int32_t>::min() ||
    vehicle.steering.raw_left_90deg > std::numeric_limits<std::int32_t>::max() ||
    vehicle.steering.raw_zero < std::numeric_limits<std::int32_t>::min() ||
    vehicle.steering.raw_zero > std::numeric_limits<std::int32_t>::max() ||
    vehicle.fork.reference_encoder_raw < 0 ||
    vehicle.fork.reference_encoder_raw > std::numeric_limits<std::uint16_t>::max() ||
    vehicle.motion.minimum_nonzero_traction_demand <= 0 ||
    vehicle.motion.maximum_traction_demand <
    vehicle.motion.minimum_nonzero_traction_demand ||
    vehicle.motion.maximum_traction_demand >
    std::numeric_limits<std::uint16_t>::max() ||
    vehicle.fork.lift_up_demand <= 0 ||
    vehicle.fork.lift_up_demand > std::numeric_limits<std::uint8_t>::max() ||
    vehicle.fork.lift_down_demand <= 0 ||
    vehicle.fork.lift_down_demand > std::numeric_limits<std::uint8_t>::max())
  {
    throw std::invalid_argument("hardware calibration exceeds verified wire representation");
  }

  HardwareRuntimeConfig result;
  result.authority_epoch_state_path =
    vehicle.can.owner_runtime.authority_epoch_state_path;
  if (result.authority_epoch_state_path.empty() ||
    result.authority_epoch_state_path.front() != '/')
  {
    throw std::invalid_argument(
            "hardware runtime requires an absolute authority epoch state path");
  }
  result.transport = {
    vehicle.can.driver_api,
    vehicle.can.owner_lock_directory,
    vehicle.can.drive_lift.interface,
    vehicle.can.drive_lift.bitrate,
    vehicle.can.steering.interface,
    vehicle.can.steering.bitrate};
  result.ros = {
    vehicle.can.owner_ros.control_authority_topic,
    vehicle.can.owner_ros.vehicle_intent_topic,
    vehicle.can.owner_ros.mission_load_state_topic,
    vehicle.can.owner_ros.safety_gate_topic,
    vehicle.can.owner_ros.safety_context_topic,
    vehicle.can.owner_ros.hardware_feedback_topic,
    vehicle.can.owner_ros.docking_transfer_status_topic,
    vehicle.can.owner_ros.parking_hold_request_topic,
    vehicle.base_frame};
  result.protocol = {
    vehicle.motion.traction_feedback_speed_per_rpm_mps,
    static_cast<std::int32_t>(vehicle.steering.raw_zero),
    vehicle.steering.raw_counts_per_degree,
    static_cast<std::uint16_t>(vehicle.fork.reference_encoder_raw),
    vehicle.fork.reference_height_m,
    vehicle.fork.meters_per_count};
  result.protocol.traction_feedback_direction_sign = static_cast<std::int8_t>(
    vehicle.motion.traction_feedback_direction_sign);
  result.command_encoder = {
    vehicle.motion.effective_wheelbase_m,
    vehicle.motion.normal_steering_limit_deg * kPi / 180.0,
    vehicle.motion.docking_pivot_steering_deg * kPi / 180.0,
    vehicle.motion.maximum_steered_wheel_speed_mps,
    static_cast<std::uint16_t>(vehicle.motion.minimum_nonzero_traction_demand),
    static_cast<std::uint16_t>(vehicle.motion.maximum_traction_demand),
    static_cast<std::int32_t>(vehicle.steering.raw_right_90deg),
    static_cast<std::int32_t>(vehicle.steering.raw_left_90deg),
    result.protocol};
  // Construct once while adapting so invalid combinations fail before any
  // future owner could acquire its dual-interface lease.
  static_cast<void>(CommandEncoder(result.command_encoder));

  result.steering_target = {
    seconds_to_nanoseconds(vehicle.can.frame_gap_s, "steering-target frame gap"),
    seconds_to_nanoseconds(
      vehicle.can.steering.group_period_s, "steering-target group period"),
    static_cast<std::int32_t>(
      std::min(vehicle.steering.raw_right_90deg, vehicle.steering.raw_left_90deg)),
    static_cast<std::int32_t>(
      std::max(vehicle.steering.raw_right_90deg, vehicle.steering.raw_left_90deg))};
  static_cast<void>(SteeringTargetScheduler(result.steering_target, MonotonicTime{}));

  result.drive_lift_group = {
    seconds_to_nanoseconds(vehicle.can.frame_gap_s, "drive/lift frame gap"),
    seconds_to_nanoseconds(
      vehicle.can.drive_lift.group_period_s, "drive/lift group period"),
    static_cast<std::uint16_t>(vehicle.motion.minimum_nonzero_traction_demand),
    static_cast<std::uint16_t>(vehicle.motion.maximum_traction_demand),
    static_cast<std::uint16_t>(vehicle.fork.lift_up_demand),
    static_cast<std::uint16_t>(vehicle.fork.lift_down_demand)};
  static_cast<void>(DriveLiftGroupScheduler(result.drive_lift_group, MonotonicTime{}));

  result.fork_height_controller = {
    vehicle.fork.feedback_valid_min_m,
    vehicle.fork.feedback_valid_max_m,
    vehicle.fork.pickup_and_dropoff_height_m,
    vehicle.fork.transport_height_m,
    vehicle.fork.pickup_dropoff_tolerance_m,
    vehicle.fork.transport_tolerance_m,
    vehicle.fork.settle_lower_tolerance_m,
    vehicle.fork.settle_upper_tolerance_m,
    vehicle.fork.settle_stability_delta_m,
    static_cast<std::uint16_t>(vehicle.fork.lift_up_demand),
    static_cast<std::uint16_t>(vehicle.fork.lift_down_demand),
    seconds_to_nanoseconds(vehicle.can.intent_timeout_s, "fork intent timeout"),
    seconds_to_nanoseconds(
      vehicle.can.feedback_timeout_s[2], "fork-height feedback timeout"),
    seconds_to_nanoseconds(vehicle.fork.settle_duration_s, "fork settle duration"),
    seconds_to_nanoseconds(vehicle.fork.motion_timeout_s, "fork motion timeout")};
  static_cast<void>(ForkHeightController(result.fork_height_controller));

  result.motion_acceptance_limits = MotionAcceptanceLimits{
    vehicle.motion.precision_speed_min_mps,
    vehicle.motion.docking_correction_steering_limit_deg * kPi / 180.0,
    vehicle.motion.docking_pivot_steering_deg * kPi / 180.0,
    vehicle.motion.precision_speed_max_mps};
  result.ordinary_bus_error_is_terminal =
    vehicle.can.policy.ordinary_bus_error_is_terminal;

  result.owner_core.arbiter.intent_timeout =
    seconds_to_nanoseconds(vehicle.can.intent_timeout_s, "intent timeout");
  result.owner_core.health.required_feedback_mask =
    feedback_bit(FeedbackChannel::kTraction) |
    feedback_bit(FeedbackChannel::kSteering) |
    feedback_bit(FeedbackChannel::kForkHeight) |
    feedback_bit(FeedbackChannel::kControllerFault);
  for (std::size_t index = 0; index < vehicle.can.feedback_timeout_s.size(); ++index) {
    result.owner_core.health.feedback_timeouts[index] = seconds_to_nanoseconds(
      vehicle.can.feedback_timeout_s[index], "feedback timeout");
  }
  result.feedback_recovery_timeout = seconds_to_nanoseconds(
    vehicle.can.feedback_recovery_timeout_s, "feedback recovery timeout");
  const auto longest_feedback_timeout = *std::max_element(
    result.owner_core.health.feedback_timeouts.begin(),
    result.owner_core.health.feedback_timeouts.end());
  if (result.feedback_recovery_timeout <= longest_feedback_timeout) {
    throw std::invalid_argument(
            "feedback recovery timeout must exceed every feedback lease");
  }
  result.owner_core.parking.frame_gap =
    seconds_to_nanoseconds(vehicle.can.frame_gap_s, "CAN frame gap");
  result.owner_core.parking.steering_period = seconds_to_nanoseconds(
    vehicle.can.steering.group_period_s, "steering heartbeat period");
  result.owner_core.parking.drive_lift_period = seconds_to_nanoseconds(
    vehicle.can.drive_lift.group_period_s, "drive/lift heartbeat period");
  // This placeholder is never sent: CanOwnerCore arms the H0 scheduler only
  // after a valid measured steering raw value replaces it.
  result.owner_core.parking.steering_hold_raw = 0;
  const auto steering_feedback_margin = static_cast<std::int32_t>(std::llround(
      vehicle.steering.valid_margin_deg * vehicle.steering.raw_counts_per_degree));
  result.owner_core.steering_hold_min_raw =
    result.steering_target.target_min_raw - steering_feedback_margin;
  result.owner_core.steering_hold_max_raw =
    result.steering_target.target_max_raw + steering_feedback_margin;
  result.steering_target_reached_tolerance_deg =
    vehicle.steering.target_reached_tolerance_deg;
  result.safety_gate_timeout = seconds_to_nanoseconds(
    vehicle.can.safety_gate_timeout_s, "safety-gate timeout");
  result.fault_clear_settle = seconds_to_nanoseconds(
    vehicle.can.startup.fault_clear_settle_s, "fault-clear settling time");
  result.contactor_settle = seconds_to_nanoseconds(
    vehicle.can.startup.contactor_settle_s, "contactor settling time");
  result.traction_no_response = {
    operating_mode == CanOwnerOperatingMode::kProduction,
    seconds_to_nanoseconds(
      vehicle.can.traction_no_response.recovery_timeout_s,
      "traction no-response recovery timeout"),
    seconds_to_nanoseconds(
      vehicle.can.traction_no_response.fault_timeout_s,
      "traction no-response fault timeout"),
    result.owner_core.health.feedback_timeouts[0U],
    result.owner_core.health.feedback_timeouts[3U],
    vehicle.can.traction_no_response.minimum_motion_feedback_rpm,
    seconds_to_nanoseconds(vehicle.can.traction_no_response.motion_confirmation_s,
      "traction motion confirmation")};
  if (result.traction_no_response.fault_timeout <=
    result.traction_no_response.recovery_timeout)
  {
    throw std::invalid_argument(
            "traction no-response fault timeout must exceed recovery timeout");
  }
  result.operating_mode = operating_mode;
  return result;
}

}  // namespace tjy_forklift_hardware
