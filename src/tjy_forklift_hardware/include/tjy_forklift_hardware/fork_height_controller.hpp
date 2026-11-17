#ifndef TJY_FORKLIFT_HARDWARE__FORK_HEIGHT_CONTROLLER_HPP_
#define TJY_FORKLIFT_HARDWARE__FORK_HEIGHT_CONTROLLER_HPP_

#include <chrono>
#include <cstdint>
#include <optional>

#include "tjy_forklift_hardware/command_arbiter.hpp"
#include "tjy_forklift_hardware/drive_lift_group_scheduler.hpp"

namespace tjy_forklift_hardware
{

struct ForkHeightControllerConfig
{
  // All heights and tolerances are metres in the vertical fork-height axis.
  double feedback_valid_min_m{};
  double feedback_valid_max_m{};
  double pickup_dropoff_target_m{};
  double transport_target_m{};
  double pickup_dropoff_tolerance_m{};
  double transport_tolerance_m{};
  double settle_lower_tolerance_m{};
  double settle_upper_tolerance_m{};
  double settle_stability_delta_m{};
  std::uint16_t lift_up_demand{};
  std::uint16_t lift_down_demand{};
  std::chrono::nanoseconds intent_timeout{};
  std::chrono::nanoseconds feedback_timeout{};
  std::chrono::nanoseconds settle_duration{};
  std::chrono::nanoseconds motion_timeout{};
};

struct ForkHeightRequest
{
  double target_height_m{};
  double control_tolerance_m{};
  std::uint64_t authority_epoch{};
  std::uint64_t sequence{};
};

enum class ForkHeightOperationalHoldReason
{
  kObstacle,
  kSafetyGate,
  kIntentLease,
};

struct ForkHeightAdmission
{
  bool dual_owner_ready{false};
  bool safety_permit_fresh{false};
  bool stationary_feedback_fresh{false};
  bool stationary{false};
  bool controller_fault_clear{false};
  bool hardware_health_ready{false};
  std::optional<ForkHeightOperationalHoldReason> reversible_hold_reason;
  bool irreversible_fault{false};
};

enum class ForkHeightState
{
  kIdle,
  kMovingUp,
  kMovingDown,
  kOperationalHold,
  kSettling,
  kSucceeded,
  kCancelled,
  kManualReviewHold,
};

enum class ForkHeightDirection {kNone, kUp, kDown};

enum class ForkHeightFault
{
  kNone,
  kFeedbackOutOfRange,
  kFeedbackRevisionRegression,
  kFeedbackStale,
  kTimeRegression,
  kMotionTimeout,
  kOvershoot,
  kRequestConflict,
  kSendFailure,
  kHardwareFault,
  kCancelledAfterMotion,
};

enum class ForkHeightRequestResult
{
  kAccepted,
  kAlreadyAtTarget,
  kIdempotent,
  kLeaseRefreshed,
  kRejectedInvalidRequest,
  kRejectedEpoch,
  kRejectedReplay,
  kRejectedAdmission,
  kRejectedFeedbackUnavailable,
  kRejectedFeedbackStale,
  kRejectedReviewRequired,
};

struct ForkHeightCommand
{
  ForkHeightState state{ForkHeightState::kIdle};
  ForkHeightFault fault{ForkHeightFault::kNone};
  DriveLiftAction action{DriveLiftAction::kStop};
  std::uint16_t demand{};
  std::optional<double> measured_height_m;
  std::optional<double> target_height_m;
  std::optional<double> height_error_m;
  ForkHeightDirection locked_direction{ForkHeightDirection::kNone};
  std::optional<ForkHeightOperationalHoldReason> operational_hold_reason;
  std::uint64_t authority_epoch{};
  std::uint64_t sequence{};
  bool succeeded{false};
  bool ever_commanded_motion{false};
  bool physical_review_required{false};
  // Operational faults hold the process alive so the sole owner can continue
  // its parking heartbeat; they never request process termination.
  bool process_should_exit{false};
};

// Pure deterministic lift controller. It emits a requested drive/lift action,
// never opens CAN and never builds or sends frames. The sole owner remains
// responsible for arbitration, bus scheduling and continuous parking output.
class ForkHeightController final
{
public:
  explicit ForkHeightController(ForkHeightControllerConfig config);

  bool observe_height(
    double height_m, std::uint64_t feedback_revision,
    MonotonicTime received_at) noexcept;
  ForkHeightRequestResult request(
    const ForkHeightRequest & request,
    const ForkHeightAdmission & admission,
    MonotonicTime now) noexcept;
  ForkHeightCommand step(
    const ForkHeightAdmission & admission, MonotonicTime now) noexcept;

  // A reversible obstacle/safety pause preserves the operation but stops the
  // pump. Clearing the gate alone never resumes it: a newer sequence carrying
  // the identical request and a fresh admission snapshot is required.
  bool enter_operational_hold(
    ForkHeightOperationalHoldReason reason, MonotonicTime now) noexcept;

  // Bind before the first frame is exposed to the transport. Only the exact
  // immutable completion may start the motion timer or clear the binding.
  bool bind_expected_group(
    const DriveLiftGroupBinding & binding, MonotonicTime now) noexcept;
  bool accept_group_completion(
    const DriveLiftGroupCompletion & completion) noexcept;
  bool report_hardware_fault(MonotonicTime now) noexcept;
  bool cancel(std::uint64_t authority_epoch, MonotonicTime now) noexcept;

  ForkHeightState state() const noexcept;
  ForkHeightFault fault() const noexcept;
  std::optional<DriveLiftGroupBinding> expected_group() const noexcept;

private:
  bool accept_time(MonotonicTime now) noexcept;
  bool admission_ready(const ForkHeightAdmission & admission) const noexcept;
  bool feedback_is_fresh(MonotonicTime now) const noexcept;
  bool in_control_band(double height_m) const noexcept;
  bool in_settle_band(double height_m) const noexcept;
  bool is_supported_target(double target_m, double * maximum_tolerance_m) const noexcept;
  void evaluate_active_feedback(double previous_height_m, MonotonicTime received_at) noexcept;
  bool resume_from_operational_hold(MonotonicTime now) noexcept;
  void pause_motion_timer(MonotonicTime now) noexcept;
  std::chrono::nanoseconds active_motion_elapsed(MonotonicTime now) const noexcept;
  void latch(ForkHeightFault fault) noexcept;
  ForkHeightCommand command() const noexcept;

  ForkHeightControllerConfig config_;
  ForkHeightState state_{ForkHeightState::kIdle};
  ForkHeightFault fault_{ForkHeightFault::kNone};
  ForkHeightDirection locked_direction_{ForkHeightDirection::kNone};
  std::optional<double> latest_height_m_;
  std::optional<MonotonicTime> latest_feedback_at_;
  std::optional<MonotonicTime> last_event_at_;
  std::optional<MonotonicTime> motion_started_at_;
  std::optional<MonotonicTime> last_intent_at_;
  std::optional<MonotonicTime> settle_started_at_;
  std::optional<double> settle_reference_height_m_;
  std::chrono::nanoseconds accumulated_motion_time_{};
  double target_height_m_{};
  double control_tolerance_m_{};
  std::uint64_t active_epoch_{};
  std::uint64_t highest_epoch_{};
  std::uint64_t active_sequence_{};
  std::uint64_t latest_feedback_revision_{};
  ForkHeightState held_state_{ForkHeightState::kIdle};
  std::optional<ForkHeightOperationalHoldReason> operational_hold_reason_;
  std::optional<DriveLiftGroupBinding> expected_group_;
  bool ever_commanded_motion_{false};
};

}  // namespace tjy_forklift_hardware

#endif  // TJY_FORKLIFT_HARDWARE__FORK_HEIGHT_CONTROLLER_HPP_
