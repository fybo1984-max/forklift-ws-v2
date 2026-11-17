#ifndef TJY_FORKLIFT_DOCKING__PRECISION_DOCK_MOTION_CONTROLLER_HPP_
#define TJY_FORKLIFT_DOCKING__PRECISION_DOCK_MOTION_CONTROLLER_HPP_

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_interfaces/action/precision_dock.hpp"
#include "tjy_forklift_interfaces/msg/bound_precision_geometry.hpp"
#include "tjy_forklift_interfaces/msg/docking_transfer_status.hpp"
#include "tjy_forklift_interfaces/msg/hardware_feedback.hpp"
#include "tjy_forklift_interfaces/msg/safety_gate.hpp"
#include "tjy_forklift_interfaces/msg/vehicle_intent.hpp"
#include "tjy_forklift_sensors/sensor_config.hpp"

namespace tjy_forklift_docking
{

enum class PrecisionMotionState : std::uint8_t
{
  kInactive,
  kAwaitingAuthority,
  kAwaitingInputs,
  kOperationalHold,
  kMoving,
  kAtTarget,
  kAlignmentRetryRequired,
  kManualReviewHold,
  kPersistentFaultHold,
};

enum class PrecisionMotionIssue : std::uint32_t
{
  kNone = 0U,
  kLifecycleInactive = 1U << 0U,
  kAuthorityUnavailable = 1U << 1U,
  kAuthorityStale = 1U << 2U,
  kSafetyUnavailable = 1U << 3U,
  kSafetyHold = 1U << 4U,
  kGeometryUnavailable = 1U << 5U,
  kPhysicalUnavailable = 1U << 6U,
  kOffAxis = 1U << 7U,
  kActionTimeout = 1U << 8U,
  kManualReview = 1U << 9U,
  kClockRegressed = 1U << 10U,
  kSequenceExhausted = 1U << 11U,
  kIdentityFault = 1U << 12U,
  kHardwareFault = 1U << 13U,
};

constexpr std::uint32_t precision_motion_issue_bit(PrecisionMotionIssue issue) noexcept
{
  return static_cast<std::uint32_t>(issue);
}

struct PrecisionDockMotionConfig
{
  std::string base_frame;
  std::string geometry_frame;
  std::chrono::steady_clock::duration owner_feedback_timeout{};
  std::chrono::steady_clock::duration safety_timeout{};
  std::chrono::steady_clock::duration geometry_timeout{};
  std::chrono::steady_clock::duration physical_timeout{};
  std::chrono::steady_clock::duration action_timeout{};
  std::chrono::steady_clock::duration publish_period{};
  double effective_wheelbase_m{};
  double speed_min_mps{};
  double speed_max_mps{};
  double pickup_speed_max_mps{};
  double withdrawal_speed_max_mps{};
  double transfer_acceleration_mps2{};
  double longitudinal_tolerance_m{};
  double longitudinal_gain{};
  double pickup_lateral_tolerance_m{};
  double pickup_heading_limit_rad{};
  double placement_center_tolerance_m{};
  double placement_yaw_tolerance_rad{};
  double correction_steering_limit_rad{};
  double correction_max_lateral_error_m{};
  double correction_max_heading_error_rad{};
  double correction_curve_max_lateral_error_m{};
  double correction_recenter_heading_rad{};
  double correction_recenter_min_distance_m{};
  double correction_recenter_target_lateral_error_m{};
  double correction_max_distance_m{};
  double correction_recovery_min_distance_m{};
  double correction_recovery_max_distance_m{};
  double correction_straight_tail_distance_m{};
  double correction_curve_target_offset_m{};
  double steering_center_tolerance_rad{};
  double docking_pivot_steering_rad{};
  double docking_pivot_yaw_rate_rad_s{};
  double desired_face_longitudinal_m{};
  double fork_tip_x_m{};
  std::uint32_t stable_observations_required{};
  double insertion_speed_max_mps{};
};

PrecisionDockMotionConfig make_precision_dock_motion_config(
  const tjy_forklift_config::VehicleConfiguration & vehicle,
  const tjy_forklift_config::MissionConfiguration & mission,
  const tjy_forklift_sensors::SensorConfiguration & sensors);

struct PrecisionDockAuthorityBinding
{
  std::uint64_t mission_epoch{};
  std::uint64_t action_token{};
  std::uint64_t owner_authority_epoch{};
  std::uint64_t authority_token{};
};

struct PrecisionMotionDecision
{
  PrecisionMotionState state{PrecisionMotionState::kInactive};
  bool publish_intent{false};
  tjy_forklift_interfaces::msg::VehicleIntent intent;
  bool completion_candidate{false};
  bool alignment_retry_required{false};
  bool task_preserved{false};
  bool process_should_exit{false};
  std::uint32_t issue_mask{};
  std::string detail;
};

// Converts reviewed precision geometry and sole-owner physical facts into a
// bounded SI-unit docking intent. It may curve only in the configured
// pallet-exterior correction envelope. A stopped pivot/straight/pivot recenter
// is allowed only while the pallet is still outside the reviewed clearance;
// after the final insertion point it centers the steering and permits straight
// motion only. It never opens CAN or treats an unknown physical boolean as
// negative evidence.
// A timer must call tick() at the YAML-owned period so every admitted epoch
// receives continuous PARK intent whenever motion is not explicitly safe.
class PrecisionDockMotionController final
{
public:
  using Clock = std::chrono::steady_clock;
  using TimePoint = Clock::time_point;

  explicit PrecisionDockMotionController(PrecisionDockMotionConfig config);

  bool activate(TimePoint now) noexcept;
  bool deactivate(TimePoint now) noexcept;
  bool bind_goal(
    const tjy_forklift_interfaces::action::PrecisionDock::Goal & goal,
    PrecisionDockAuthorityBinding binding,
    TimePoint now) noexcept;
  bool release_goal(PrecisionDockAuthorityBinding binding, TimePoint now) noexcept;

  bool observe_owner_feedback(
    const tjy_forklift_interfaces::msg::HardwareFeedback & feedback,
    TimePoint received_at) noexcept;
  bool observe_safety_gate(
    const tjy_forklift_interfaces::msg::SafetyGate & gate,
    TimePoint received_at) noexcept;
  bool observe_geometry(
    const tjy_forklift_interfaces::msg::BoundPrecisionGeometry & geometry,
    TimePoint received_at) noexcept;
  bool observe_physical(
    const tjy_forklift_interfaces::msg::DockingTransferStatus & physical,
    TimePoint received_at) noexcept;

  // INSERT/WITHDRAW只有上层三源证据当前完整时才允许运动。默认false避免
  // 新调用者遗漏该条件；APPROACH不依赖此参数。
  PrecisionMotionDecision tick(
    TimePoint now, bool fork_travel_evidence_ready = false,
    std::optional<double> remaining_travel_m = std::nullopt) noexcept;
  PrecisionMotionDecision snapshot() const;

private:
  enum class PickupApproachPhase : std::uint8_t
  {
    kCurve,
    kRecoverOutward,
    kRecenterPivotOut,
    kRecenterCenterForTranslation,
    kRecenterTranslate,
    kRecenterPivotHome,
    kRecenterCenterForCurve,
    kCenterForStraightTail,
    kStraightTail,
  };

  bool accept_time(TimePoint now) noexcept;
  bool identity_matches(std::uint64_t epoch, std::uint64_t token) const noexcept;
  bool owner_healthy(
    const tjy_forklift_interfaces::msg::HardwareFeedback & feedback) const noexcept;
  bool physical_known_and_allowed() noexcept;
  bool irreversible_motion() const noexcept;
  void enter_manual_review(const char * detail, std::uint32_t issue) noexcept;
  void enter_fault(const char * detail, std::uint32_t issue) noexcept;
  PrecisionMotionDecision emit_park(
    PrecisionMotionState state, std::uint32_t issue, const char * detail) noexcept;
  PrecisionMotionDecision emit_motion(
    double linear_x_mps, double angular_z_rad_s, const char * detail) noexcept;
  double bounded_transfer_speed(double target_speed_mps, TimePoint now) noexcept;
  PrecisionMotionDecision emit_steering_preparation(
    double target_angle_rad, const char * detail) noexcept;
  PrecisionMotionDecision emit_pivot(
    double angular_z_rad_s, const char * detail) noexcept;
  PrecisionMotionDecision decide_pickup_approach() noexcept;
  void begin_pickup_outward_recovery(double axis_error_m, double heading_error_rad) noexcept;
  PrecisionMotionDecision no_output(
    PrecisionMotionState state, std::uint32_t issue, const char * detail) noexcept;
  bool next_sequence() noexcept;

  PrecisionDockMotionConfig config_;
  PrecisionMotionDecision snapshot_;
  std::optional<tjy_forklift_interfaces::action::PrecisionDock::Goal> goal_;
  std::optional<PrecisionDockAuthorityBinding> binding_;
  std::optional<tjy_forklift_interfaces::msg::HardwareFeedback> owner_feedback_;
  std::optional<tjy_forklift_interfaces::msg::SafetyGate> safety_gate_;
  std::optional<tjy_forklift_interfaces::msg::BoundPrecisionGeometry> geometry_;
  std::optional<tjy_forklift_interfaces::msg::DockingTransferStatus> physical_;
  std::optional<TimePoint> goal_started_at_;
  std::optional<TimePoint> owner_received_at_;
  std::optional<TimePoint> safety_received_at_;
  std::optional<TimePoint> geometry_received_at_;
  std::optional<TimePoint> physical_received_at_;
  std::optional<TimePoint> last_time_;
  std::optional<TimePoint> last_transfer_command_at_;
  double last_transfer_speed_mps_{};
  std::uint64_t owner_feedback_floor_{};
  std::uint64_t last_owner_feedback_revision_{};
  std::uint64_t last_safety_revision_{};
  std::uint64_t last_geometry_revision_{};
  std::uint64_t last_decided_geometry_revision_{};
  std::uint64_t last_physical_revision_{};
  std::uint64_t sequence_{};
  bool lifecycle_active_{false};
  bool authority_granted_{false};
  bool initial_park_pending_{false};
  bool motion_started_{false};
  bool manual_review_latched_{false};
  bool fault_latched_{false};
  PickupApproachPhase pickup_phase_{PickupApproachPhase::kCurve};
  double pickup_recovery_distance_m_{};
  bool pickup_recovery_used_{false};
  double pickup_recenter_heading_rad_{};
  // 远处平面角噪声会放大轴偏。原地复位需连续同方向的新相机观测确认。
  double recenter_axis_sign_{};
  std::uint32_t recenter_axis_confirmation_count_{};
  std::uint32_t correction_envelope_violation_count_{};
  // 直线尾段只在连续观测都超出最终对齐标准时才重新进入曲线纠偏，避免
  // D435i在1°阈值附近的单帧抖动让低速运动与PARK以50 ms周期交替。
  std::uint32_t straight_tail_alignment_violation_count_{};
  // Entering the straight tail also requires distinct, consistently aligned
  // camera observations. One favorable frame must not interrupt the curve.
  std::uint32_t straight_tail_alignment_confirmation_count_{};
};

const char * precision_motion_state_name(PrecisionMotionState state) noexcept;

}  // namespace tjy_forklift_docking

#endif  // TJY_FORKLIFT_DOCKING__PRECISION_DOCK_MOTION_CONTROLLER_HPP_
