#ifndef TJY_FORKLIFT_DOCKING__INSERTION_EVIDENCE_FUSION_HPP_
#define TJY_FORKLIFT_DOCKING__INSERTION_EVIDENCE_FUSION_HPP_

#include <chrono>
#include <cstdint>
#include <cstddef>
#include <deque>
#include <optional>
#include <string>

#include "nav_msgs/msg/odometry.hpp"
#include "tjy_forklift_interfaces/msg/pallet_target_evidence.hpp"

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_interfaces/action/precision_dock.hpp"
#include "tjy_forklift_interfaces/msg/bound_precision_geometry.hpp"
#include "tjy_forklift_interfaces/msg/docking_transfer_status.hpp"
#include "tjy_forklift_interfaces/msg/hardware_feedback.hpp"
#include "tjy_forklift_sensors/sensor_config.hpp"

namespace tjy_forklift_docking
{

struct InsertionEvidenceConfig
{
  bool enabled{false};
  std::string geometry_frame;
  std::string odom_frame;
  std::string base_frame;
  std::chrono::steady_clock::duration geometry_timeout{};
  std::chrono::steady_clock::duration traction_timeout{};
  std::chrono::steady_clock::duration odometry_timeout{};
  // Physical penetration past the pallet face, excluding the pre-contact gap.
  double nominal_depth_m{};
  double consistency_tolerance_m{};
  double reverse_tolerance_m{};
  double visual_handoff_depth_m{};
  double irreversible_depth_m{};
  double heading_tolerance_rad{};
  double desired_face_x_m{};
  double desired_face_y_m{};
  double desired_face_yaw_rad{};
  double drop_height_m{};
  double drop_height_tolerance_m{};
  double fork_tip_x_m{};
  std::size_t traction_history_capacity{};
};

InsertionEvidenceConfig make_insertion_evidence_config(
  const tjy_forklift_config::VehicleConfiguration & vehicle,
  const tjy_forklift_config::MissionConfiguration & mission,
  const tjy_forklift_sensors::SensorConfiguration & sensors);

enum class InsertionEvidenceState
{
  kDisabled,
  kInactive,
  kAwaitingGoal,
  kAwaitingSources,
  kTracking,
  kOperationalHold,
  kManualReviewHold,
  kComplete,
  kFault,
};

struct InsertionEvidenceSnapshot
{
  InsertionEvidenceState state{InsertionEvidenceState::kDisabled};
  std::optional<tjy_forklift_interfaces::msg::DockingTransferStatus> transfer_status;
  double vision_progress_m{};
  double traction_progress_m{};
  double odometry_progress_m{};
  bool irreversible_region_entered{false};
  bool task_preserved{false};
  bool process_should_exit{false};
  std::string detail;
};

// Measurement evidence from one completed insertion, in the control odometry
// frame. It is available only while fresh zero-speed completion is observable.
struct VerifiedInsertionPath
{
  std::uint64_t mission_epoch{};
  std::uint64_t action_token{};
  std::string frame_id;
  geometry_msgs::msg::Pose2D entry_pose;
  geometry_msgs::msg::Pose2D inserted_pose;
  // Full body travel from the measured pre-contact baseline, including its gap.
  std::optional<double> travel_target_m{};
};

// 三源货叉行程证据只在一个token绑定的直线插入或抽叉动作内工作：D435i测得的
// 托盘面纵向变化、唯一owner轮速的时间积分、以及控制Odometry沿动作初始轴的
// 有符号投影必须相互一致。该模块不发布运动、不打开CAN；插入完成前不把unknown
// 改写成false，抽叉完成前也不清除已接触/已插入事实。
class InsertionEvidenceFusion final
{
public:
  using Clock = std::chrono::steady_clock;
  using TimePoint = Clock::time_point;
  using Goal = tjy_forklift_interfaces::action::PrecisionDock::Goal;

  explicit InsertionEvidenceFusion(InsertionEvidenceConfig config);

  bool set_lifecycle_active(bool active, TimePoint now) noexcept;
  bool bind_goal(
    const Goal & goal, std::uint64_t owner_authority_epoch,
    bool withdraw_baseline_confirmed, TimePoint now) noexcept;
  bool release_goal(std::uint64_t mission_epoch, std::uint64_t action_token,
    TimePoint now) noexcept;

  bool observe_geometry(
    const tjy_forklift_interfaces::msg::BoundPrecisionGeometry & geometry,
    TimePoint received_at) noexcept;
  bool observe_owner_feedback(
    const tjy_forklift_interfaces::msg::HardwareFeedback & feedback,
    TimePoint received_at) noexcept;
  bool observe_control_odometry(
    const nav_msgs::msg::Odometry & odometry, TimePoint received_at) noexcept;
  bool observe_owner_physical(
    const tjy_forklift_interfaces::msg::DockingTransferStatus & physical,
    TimePoint received_at) noexcept;

  InsertionEvidenceSnapshot tick(TimePoint now) noexcept;
  InsertionEvidenceSnapshot snapshot() const;
  // Metres to the measured body-travel target. The furthest consistent wheel/
  // pose measurement starts deceleration early; stale or uncertain evidence has no value.
  std::optional<double> remaining_travel_m(TimePoint now) const noexcept;
  std::optional<VerifiedInsertionPath> completed_insertion_path(TimePoint now) const;
  // Attended recovery may restore only the previously measured carried target.
  // This seeds no freshness leases and grants no motion/physical-state facts.
  bool restore_carried_target(
    std::uint64_t mission_epoch, std::uint64_t insertion_token,
    const geometry_msgs::msg::Pose2D & face) noexcept;
  std::optional<geometry_msgs::msg::Pose2D> carried_target_face() const noexcept;
  // A reviewed partial withdrawal retains completed travel. New Owner/pose/
  // lowered-height baselines must still be acquired while parked.
  bool restore_withdrawal_checkpoint(
    double completed_m, const geometry_msgs::msg::Pose2D & current_face) noexcept;
  // 只提供与当前同一动作绑定的几何，不发布命令，也不为重复帧续租。
  std::optional<tjy_forklift_interfaces::msg::PalletTargetEvidence> pallet_target(
    TimePoint now) const noexcept;

private:
  bool accept_time(TimePoint now) noexcept;
  bool exact_identity(std::uint64_t mission_epoch, std::uint64_t action_token) const noexcept;
  bool withdraw_active() const noexcept;
  bool fork_travel_observed() const noexcept;
  double directed_progress(double insertion_direction_progress) const noexcept;
  bool withdraw_source_deadline_missed(TimePoint now) const noexcept;
  bool inputs_fresh(TimePoint now) const noexcept;
  bool evidence_ready() const noexcept;
  bool evidence_consistent() const noexcept;
  double progress_at_latest_traction(double progress_m, std::int64_t source_stamp_ns) const noexcept;
  bool note_progress(double previous, double current, const char * source) noexcept;
  void evaluate(TimePoint now) noexcept;
  void publish_irreversible_marker() noexcept;
  void publish_status(bool complete) noexcept;
  void enter_transient_hold(const char * detail) noexcept;
  void enter_uncertain(const char * detail) noexcept;
  void enter_manual_review(const char * detail) noexcept;
  void enter_fault(const char * detail) noexcept;
  void reset_waiting_withdraw_baselines(TimePoint now) noexcept;
  void clear_goal_samples() noexcept;

  std::optional<double> traction_progress_at(std::int64_t source_stamp_ns) const noexcept;
  geometry_msgs::msg::Pose2D transformed_face(std::int64_t source_stamp_ns = 0) const noexcept;
  struct StampedTractionProgress
  {
    std::int64_t stamp_ns{};
    double progress_m{};
  };
  std::deque<StampedTractionProgress> traction_history_;
  std::optional<tjy_forklift_interfaces::msg::BoundPrecisionGeometry> pending_returning_geometry_;
  struct CarriedTarget
  {
    std::uint64_t mission_epoch{};
    std::uint64_t insertion_token{};
    geometry_msgs::msg::Pose2D face;
  };
  const InsertionEvidenceConfig config_;
  std::optional<geometry_msgs::msg::Pose2D> initial_face_;
  std::optional<CarriedTarget> carried_target_;
  std::optional<nav_msgs::msg::Odometry> latest_odometry_;
  builtin_interfaces::msg::Time latest_feedback_stamp_;
  bool physical_unavailable_{false};
  bool traction_unavailable_{false};
  bool withdraw_seeded_{false};
  bool withdraw_stationary_confirmed_{false};
  double progress_offset_m_{};
  double target_travel_m_{};
  InsertionEvidenceSnapshot snapshot_;
  std::optional<Goal> goal_;
  std::optional<tjy_forklift_interfaces::msg::DockingTransferStatus> owner_physical_;
  std::optional<TimePoint> geometry_received_at_;
  std::optional<TimePoint> traction_received_at_;
  std::optional<TimePoint> odometry_received_at_;
  std::optional<TimePoint> physical_received_at_;
  std::optional<TimePoint> goal_bound_at_;
  std::optional<TimePoint> last_time_;
  std::optional<double> initial_geometry_longitudinal_m_;
  std::optional<double> initial_odom_x_m_;
  std::optional<double> initial_odom_y_m_;
  std::optional<double> insertion_axis_yaw_rad_;
  std::optional<double> last_traction_speed_mps_;
  std::int64_t last_geometry_stamp_ns_{};
  std::int64_t last_odometry_stamp_ns_{};
  std::uint64_t owner_authority_epoch_{};
  std::uint64_t last_geometry_revision_{};
  std::uint64_t last_owner_feedback_revision_{};
  std::uint64_t last_owner_health_revision_{};
  std::uint64_t last_physical_revision_{};
  std::uint64_t output_revision_{};
  bool lifecycle_active_{false};
  bool withdraw_baseline_confirmed_{false};
  bool visual_handoff_locked_{false};
};

const char * insertion_evidence_state_name(InsertionEvidenceState state) noexcept;

}  // namespace tjy_forklift_docking

#endif  // TJY_FORKLIFT_DOCKING__INSERTION_EVIDENCE_FUSION_HPP_
