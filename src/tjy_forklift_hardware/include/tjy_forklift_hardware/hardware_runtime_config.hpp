#ifndef TJY_FORKLIFT_HARDWARE__HARDWARE_RUNTIME_CONFIG_HPP_
#define TJY_FORKLIFT_HARDWARE__HARDWARE_RUNTIME_CONFIG_HPP_

#include <chrono>
#include <cstdint>
#include <string>

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_hardware/can_owner_core.hpp"
#include "tjy_forklift_hardware/command_encoder.hpp"
#include "tjy_forklift_hardware/drive_lift_group_scheduler.hpp"
#include "tjy_forklift_hardware/fork_height_controller.hpp"
#include "tjy_forklift_hardware/protocol.hpp"
#include "tjy_forklift_hardware/steering_target_scheduler.hpp"

namespace tjy_forklift_hardware
{

enum class CanOwnerOperatingMode
{
  kProduction,
  kParkOnlyAcceptance,
  kMotionAcceptance,
};

struct DualCanTransportConfig
{
  std::string driver_api;
  std::string owner_lock_directory;
  std::string drive_lift_interface;
  std::uint32_t drive_lift_bitrate{};
  std::string steering_interface;
  std::uint32_t steering_bitrate{};
};

struct CanOwnerRosRuntimeConfig
{
  std::string control_authority_topic;
  std::string vehicle_intent_topic;
  std::string mission_load_state_topic;
  std::string safety_gate_topic;
  std::string safety_context_topic;
  std::string hardware_feedback_topic;
  std::string docking_transfer_status_topic;
  std::string parking_hold_request_topic;
  std::string feedback_frame_id;
};

struct MotionAcceptanceLimits
{
  // 受限现场验收不能借用生产模式的更高速率。三项均来自vehicle.yaml。
  double straight_speed_limit_mps{};
  double steering_limit_rad{};
  double pivot_steering_rad{};
  double pivot_wheel_speed_limit_mps{};
};

struct TractionNoResponseRecoveryConfig
{
  bool enabled{false};
  std::chrono::nanoseconds recovery_timeout{};
  std::chrono::nanoseconds fault_timeout{};
  std::chrono::nanoseconds traction_feedback_timeout{};
  std::chrono::nanoseconds controller_fault_feedback_timeout{};
  double minimum_motion_feedback_rpm{};
  std::chrono::nanoseconds motion_confirmation{};
};

struct HardwareRuntimeConfig
{
  std::string authority_epoch_state_path;
  DualCanTransportConfig transport;
  CanOwnerRosRuntimeConfig ros;
  ProtocolCalibration protocol;
  CommandEncoderConfig command_encoder;
  SteeringTargetScheduleConfig steering_target;
  DriveLiftGroupScheduleConfig drive_lift_group;
  ForkHeightControllerConfig fork_height_controller;
  CanOwnerCoreConfig owner_core;
  // 首次非零牵引前的舵角到位误差，单位为度，来自vehicle.yaml。
  double steering_target_reached_tolerance_deg{};
  std::chrono::nanoseconds feedback_recovery_timeout{};
  std::chrono::nanoseconds safety_gate_timeout{};
  std::chrono::nanoseconds fault_clear_settle{};
  std::chrono::nanoseconds contactor_settle{};
  TractionNoResponseRecoveryConfig traction_no_response;
  MotionAcceptanceLimits motion_acceptance_limits;
  // 普通错误帧只记录诊断；BUS-OFF和发送失败仍永久保持PARK。
  bool ordinary_bus_error_is_terminal{false};
  // 启动后不可变。验收模式复用同一双PCAN owner，但只允许PARK写入。
  CanOwnerOperatingMode operating_mode{CanOwnerOperatingMode::kProduction};
};

// Adapts the one typed vehicle.yaml representation into the protocol, owner
// and future transport contracts. It performs no device, ROS or filesystem IO.
HardwareRuntimeConfig make_hardware_runtime_config(
  const tjy_forklift_config::VehicleConfiguration & vehicle,
  CanOwnerOperatingMode operating_mode = CanOwnerOperatingMode::kProduction);

}  // namespace tjy_forklift_hardware

#endif  // TJY_FORKLIFT_HARDWARE__HARDWARE_RUNTIME_CONFIG_HPP_
