#ifndef TJY_FORKLIFT_HARDWARE__CAN_OWNER_SEND_SESSION_HPP_
#define TJY_FORKLIFT_HARDWARE__CAN_OWNER_SEND_SESSION_HPP_

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>

#include "tjy_forklift_hardware/can_owner_core.hpp"
#include "tjy_forklift_hardware/command_encoder.hpp"
#include "tjy_forklift_hardware/drive_lift_group_scheduler.hpp"
#include "tjy_forklift_hardware/feedback_router.hpp"
#include "tjy_forklift_hardware/fork_height_controller.hpp"
#include "tjy_forklift_hardware/hardware_runtime_config.hpp"
#include "tjy_forklift_hardware/socketcan_transport.hpp"
#include "tjy_forklift_hardware/steering_target_scheduler.hpp"

namespace tjy_forklift_hardware
{

class MonotonicClockSource
{
public:
  virtual ~MonotonicClockSource() = default;
  virtual MonotonicTime now() noexcept = 0;
};

class SystemMonotonicClock final : public MonotonicClockSource
{
public:
  MonotonicTime now() noexcept override;
};

struct CanOwnerSendSessionConfig
{
  ProtocolCalibration protocol;
  CommandEncoderConfig command_encoder;
  CanOwnerCoreConfig owner;
  SteeringTargetScheduleConfig steering_target;
  DriveLiftGroupScheduleConfig drive_lift;
  ForkHeightControllerConfig fork_height;
  MotionAcceptanceLimits motion_acceptance_limits;
  TractionNoResponseRecoveryConfig traction_no_response;
  struct StartupInitializationConfig
  {
    bool enabled{false};
    std::chrono::nanoseconds fault_clear_settle{};
    std::chrono::nanoseconds contactor_settle{};
  } startup;
  CanOwnerOperatingMode operating_mode{CanOwnerOperatingMode::kProduction};
  bool ordinary_bus_error_is_terminal{false};
  double steering_target_reached_tolerance_deg{};
};

// Keeps the production assembly path mechanical: every owner-session setting
// is copied from the typed vehicle.yaml adapter instead of being repeated in a
// node or launch file.
CanOwnerSendSessionConfig make_can_owner_send_session_config(
  const HardwareRuntimeConfig & runtime);

enum class OwnerSessionWriteKind
{
  kParking,
  kSteeringTarget,
  kBaseNonzero,
  kForkNonzero,
  kStartupFaultClear,
  kStartupContactorClose,
  kTractionRecoveryFaultClear,
  kTractionRecoveryContactorClose,
};

// H0/H2在PARK、行驶、转向和升降期间保持各自YAML周期（100/60 ms）；
// 这些写入只是周期心跳的不同载荷。清障/吸合一次性帧不能替代周期心跳。
bool is_periodic_heartbeat_write(OwnerSessionWriteKind kind) noexcept;

struct OwnerSessionWriteAttempt
{
  OwnerSessionWriteKind kind{OwnerSessionWriteKind::kParking};
  CanBusRole bus{CanBusRole::kDriveLift};
  CanFrame frame;
  MonotonicTime issued_at;
  MonotonicTime completed_at;
  bool transport_success{false};
  int system_error{};
  bool receipt_accepted{false};
};

struct OwnerSessionReceiveAttempt
{
  CanBusRole polled_bus{CanBusRole::kSteering};
  CanBusRole returned_bus{CanBusRole::kSteering};
  TransportReceiveKind kind{TransportReceiveKind::kWouldBlock};
  std::optional<CanFrame> frame;
  std::uint32_t error_class_mask{};
  int system_error{};
  bool bus_off{false};
  std::optional<FeedbackRouteStatus> route_status;
  std::optional<bool> fork_height_accepted;
};

struct CanOwnerSendCycleResult
{
  CanOwnerCoreDecision owner;
  // Snapshot copied from the one protocol decoder after this cycle's bounded
  // receive phase. ROS publication must use it instead of decoding CAN again.
  FeedbackSnapshot feedback;
  ForkHeightCommand fork_height;
  std::optional<EncodedBaseMotion> encoded_base_motion;
  std::optional<EncodedSteeringPreparation> encoded_steering_preparation;
  std::optional<EncodedDockingPivot> encoded_docking_pivot;
  std::optional<ForkHeightRequestResult> fork_request;
  std::optional<SteeringTargetCompletion> steering_target_completion;
  std::optional<DriveLiftGroupCompletion> drive_lift_completion;
  std::optional<OwnerSessionWriteAttempt> write;
  // H2/H0最近一次真正完成且被协议调度器接受的周期写入。证据在唯一
  // send会话内更新，避免ROS生命周期外层漏记或延迟抄写实际CAN结果。
  // Index 0 is drive/lift (H2); index 1 is steering (H0).
  std::array<std::optional<MonotonicTime>, 2> successful_heartbeat_write_at{};
  // Exactly one nonblocking read is attempted per physical bus and cycle.
  // This fixed bound prevents receive backlog from starving the parking write.
  std::array<OwnerSessionReceiveAttempt, 2> receives{};
  std::size_t receive_count{};
  bool session_fault_latched{false};
  bool process_should_exit{false};
};

// Owns the only objects allowed to turn an admitted fork-height intent into a
// synchronous transport write. The session is intentionally non-movable: its
// scheduler tokens and transport lease share one lifetime and cannot be reset
// while an acknowledgement or group completion may still exist.
class CanOwnerSendSession final
{
public:
  CanOwnerSendSession(
    CanOwnerSendSessionConfig config,
    std::unique_ptr<OwnedCanTransport> transport,
    std::unique_ptr<MonotonicClockSource> clock);
  ~CanOwnerSendSession() = default;

  CanOwnerSendSession(const CanOwnerSendSession &) = delete;
  CanOwnerSendSession & operator=(const CanOwnerSendSession &) = delete;
  CanOwnerSendSession(CanOwnerSendSession &&) = delete;
  CanOwnerSendSession & operator=(CanOwnerSendSession &&) = delete;

  bool set_authority(ControlAuthority authority, std::uint64_t epoch) noexcept;
  SubmitResult submit(const IntentEnvelope & intent) noexcept;
  bool observe_link(const LinkSnapshot & snapshot) noexcept;
  bool observe_feedback(FeedbackChannel channel) noexcept;
  bool observe_steering_feedback(std::int32_t encoder_raw) noexcept;
  bool observe_controller_fault(std::uint16_t code) noexcept;
  bool observe_fork_height(double height_m, std::uint64_t revision) noexcept;
  bool arm_feedback_monitoring() noexcept;
  bool report_feedback_recovery_failed(std::uint32_t channel_mask) noexcept;
  bool report_protocol_fault() noexcept;
  MonotonicTime current_time() noexcept;
  bool feedback_monitoring_armed() const noexcept;

  CanOwnerSendCycleResult run_once(
    const OwnerExternalGates & external,
    const ForkHeightAdmission & external_fork_admission) noexcept;

  bool session_fault_latched() const noexcept;

private:
  enum class StartupStage
  {
    kWaitForFirstParkingGroup,
    kFaultClearDue,
    kWaitForContactor,
    kWaitForFreshFaultFeedback,
    kReady,
  };
  enum class TractionRecoveryStage
  {
    kMonitoring,
    kWaitForParkingGroup,
    kFaultClearDue,
    kWaitForContactor,
    kWaitForFreshFaultFeedback,
    kWaitForFreshTractionIntent,
    kVerifyRecoveredMotion,
    kRecovered,
    kFailedHold,
  };
  struct ActiveMotionPlan
  {
    DecisionKind kind{DecisionKind::kPark};
    std::uint64_t authority_epoch{};
    std::uint64_t sequence{};
    std::int32_t steering_target_raw{};
    DriveLiftAction drive_action{DriveLiftAction::kStop};
    std::uint16_t traction_demand{};
    bool steering_prepared{false};
    bool drive_lift_group_completed{false};

    bool same_identity(const ActiveMotionPlan & other) const noexcept
    {
      return kind == other.kind && authority_epoch == other.authority_epoch &&
             sequence == other.sequence &&
             steering_target_raw == other.steering_target_raw &&
             drive_action == other.drive_action &&
             traction_demand == other.traction_demand;
    }
  };

  ForkHeightAdmission effective_fork_admission(
    const CanOwnerCoreDecision & decision,
    const ForkHeightAdmission & external) const noexcept;
  void latch_session_fault(MonotonicTime now) noexcept;
  bool deliver_steering_target_completion(
    CanOwnerSendCycleResult & result) noexcept;
  bool deliver_drive_lift_completion(
    CanOwnerSendCycleResult & result) noexcept;
  bool should_finish_prepared_base_group(
    const std::optional<ActiveMotionPlan> & desired, MonotonicTime now) const noexcept;
  void abort_steering_target_for_hold(
    MonotonicTime now, CanOwnerSendCycleResult & result) noexcept;
  void abort_drive_lift_for_hold(
    MonotonicTime now, CanOwnerSendCycleResult & result) noexcept;
  void send_parking(
    const ScheduledCanFrame & scheduled,
    CanOwnerSendCycleResult & result) noexcept;
  void send_fork_nonzero(
    const ForkHeightCommand & command, MonotonicTime issued_at,
    CanOwnerSendCycleResult & result) noexcept;
  void send_steering_target(
    MonotonicTime issued_at, CanOwnerSendCycleResult & result) noexcept;
  void send_base_nonzero(
    MonotonicTime issued_at, CanOwnerSendCycleResult & result) noexcept;
  void receive_one(
    CanBusRole bus, CanOwnerSendCycleResult & result) noexcept;
  bool startup_motion_ready() const noexcept;
  bool startup_write_due(MonotonicTime now) const noexcept;
  void send_startup_frame(
    MonotonicTime issued_at, CanOwnerSendCycleResult & result) noexcept;
  bool traction_recovery_holds_motion() const noexcept;
  bool traction_recovery_write_due(MonotonicTime now) const noexcept;
  void send_traction_recovery_frame(
    MonotonicTime issued_at, CanOwnerSendCycleResult & result) noexcept;
  bool fresh_below_minimum_traction(MonotonicTime now) const noexcept;
  bool steering_target_reached() const noexcept;
  void evaluate_traction_no_response(
    MonotonicTime now, const CanOwnerCoreDecision & owner,
    const std::optional<ActiveMotionPlan> & desired) noexcept;

  const std::unique_ptr<OwnedCanTransport> transport_;
  const std::unique_ptr<MonotonicClockSource> clock_;
  ProtocolCalibration protocol_;
  CanOwnerCore owner_;
  FeedbackRouter feedback_;
  CommandEncoder command_encoder_;
  SteeringTargetScheduler steering_target_;
  DriveLiftGroupScheduler drive_lift_;
  ForkHeightController fork_height_;
  MotionAcceptanceLimits motion_acceptance_limits_;
  TractionNoResponseRecoveryConfig traction_no_response_config_;
  // 反馈必须至少达到vehicle.yaml允许的最小非零牵引量，才证明接触器已
  // 真正建立驱动。单个RPM抖动不能永久关闭一次性清障/吸合恢复。
  double minimum_motion_feedback_mps_{};
  double steering_target_reached_tolerance_deg_{};
  std::optional<ActiveMotionPlan> active_motion_plan_;
  std::optional<IntentEnvelope> latest_fork_intent_;
  ControlAuthority authority_{ControlAuthority::kNone};
  std::uint64_t authority_epoch_{};
  DriveLiftAction last_fork_action_{DriveLiftAction::kStop};
  bool zero_motion_parking_{false};
  bool force_zero_parking_drive_lift_{false};
  bool force_zero_parking_steering_{false};
  std::atomic_flag in_run_once_ = ATOMIC_FLAG_INIT;
  std::atomic_bool asynchronous_fault_requested_{false};
  bool session_fault_latched_{false};
  CanOwnerSendSessionConfig::StartupInitializationConfig startup_config_;
  CanOwnerOperatingMode operating_mode_{CanOwnerOperatingMode::kProduction};
  bool ordinary_bus_error_is_terminal_{false};
  StartupStage startup_stage_{StartupStage::kReady};
  std::optional<MonotonicTime> startup_due_;
  TractionRecoveryStage traction_recovery_stage_{
    TractionRecoveryStage::kMonitoring};
  std::optional<MonotonicTime> traction_feedback_at_;
  double traction_feedback_speed_mps_{};
  std::optional<MonotonicTime> controller_fault_feedback_at_;
  std::uint16_t controller_fault_code_{};
  std::optional<std::int32_t> latest_steering_feedback_raw_;
  // Pivot必须先把舵轮转到端点再牵引；普通Nav2行驶按车辆运动模型边走边调舵。
  // PARK或权限切换后只重置下一次Pivot，不给普通导航增加静止等待阶段。
  bool initial_pivot_alignment_required_{true};
  std::optional<MonotonicTime> zero_traction_since_;
  std::optional<MonotonicTime> traction_recovery_due_;
  std::optional<MonotonicTime> recovery_verification_started_at_;
  std::optional<MonotonicTime> motion_response_started_at_;
  bool traction_was_sent_{false};
  std::array<std::optional<MonotonicTime>, 2> successful_heartbeat_write_at_{};
};

}  // namespace tjy_forklift_hardware

#endif  // TJY_FORKLIFT_HARDWARE__CAN_OWNER_SEND_SESSION_HPP_
