#ifndef TJY_FORKLIFT_DOCKING__CONSTRAINED_RETREAT_EXECUTOR_HPP_
#define TJY_FORKLIFT_DOCKING__CONSTRAINED_RETREAT_EXECUTOR_HPP_

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_interfaces/action/retreat_clear.hpp"
#include "tjy_forklift_interfaces/msg/hardware_feedback.hpp"
#include "tjy_forklift_interfaces/msg/localization_quality.hpp"
#include "tjy_forklift_interfaces/msg/safety_gate.hpp"
#include "tjy_forklift_interfaces/msg/vehicle_intent.hpp"

#include "tjy_forklift_docking/docking_action_contract.hpp"
#include "tjy_forklift_docking/docking_task_profile.hpp"

namespace tjy_forklift_docking
{

struct ConstrainedRetreatConfig
{
  std::string map_frame;
  std::string base_frame;
  std::chrono::steady_clock::duration owner_feedback_timeout{};
  std::chrono::steady_clock::duration safety_timeout{};
  std::chrono::steady_clock::duration localization_timeout{};
  std::chrono::steady_clock::duration action_timeout{};
  std::chrono::steady_clock::duration publish_period{};
  double speed_min_mps{};
  double speed_max_mps{};
  double pickup_outside_speed_max_mps{};
  double retreat_speed_max_mps{};
  double transfer_acceleration_mps2{};
  double longitudinal_gain{};
  double target_tolerance_m{};
  double corridor_lateral_tolerance_m{};
  double heading_tolerance_rad{};
  double effective_wheelbase_m{};
  double correction_steering_limit_rad{};
  double correction_max_lateral_error_m{};
  double correction_max_heading_error_rad{};
  double initial_pivot_axis_admission_m{};
};

ConstrainedRetreatConfig make_constrained_retreat_config(
  const tjy_forklift_config::VehicleConfiguration & vehicle,
  const tjy_forklift_config::MissionConfiguration & mission);

enum class ConstrainedRetreatState : std::uint8_t
{
  kInactive,
  kIdle,
  kAwaitingOwner,
  kAwaitingInputs,
  kOperationalHold,
  kMoving,
  kAwaitingStationaryProof,
  kSucceeded,
  kManualReviewHold,
  kPersistentFaultHold,
  kAlignmentRequired,
};

struct ConstrainedRetreatSnapshot
{
  ConstrainedRetreatState state{ConstrainedRetreatState::kInactive};
  bool publish_intent{false};
  tjy_forklift_interfaces::msg::VehicleIntent intent;
  bool task_preserved{false};
  bool process_should_exit{false};
  double distance_remaining_m{};
  // Signed against the reviewed segment; reported even on a rejected pose so
  // field diagnostics can distinguish transverse, yaw and along-track bounds.
  double lateral_error_m{};
  double heading_error_rad{};
  double progress_m{};
  std::string detail;
};

// 退离模块只接受YAML生成的目标和当前唯一Owner身份。它不创建ROS端点、
// 不打开CAN，也不保留旧Mission权限层的transfer/grant字段。所有运动均为
// 核准坐标系走廊内的低速意图；定位倒车可有界纠偏，插叉返回仍沿已验证直线。
// 偏离走廊时持续PARK且不自行绕路。
struct ObservedRetreatSegment
{
  DockingActionIdentity insertion;
  // Both poses are transformed together from the verified control-odometry
  // insertion path into map. No new target is estimated from the current pose.
  tjy_forklift_config::Pose2d entry_pose;
  tjy_forklift_config::Pose2d inserted_pose;
  // Older reviewed paths omit this and retain their original 0.88 m travel.
  std::optional<double> travel_target_m{};
};

struct VerifiedInsertionPath;
std::optional<ObservedRetreatSegment> make_observed_retreat_segment(
  const VerifiedInsertionPath & path,
  const geometry_msgs::msg::TransformStamped & odometry_to_map,
  const std::string & map_frame);

class ConstrainedRetreatExecutor final
{
public:
  using Clock = std::chrono::steady_clock;
  using TimePoint = Clock::time_point;
  using Goal = tjy_forklift_interfaces::action::RetreatClear::Goal;

  ConstrainedRetreatExecutor(
    tjy_forklift_config::VehicleConfiguration vehicle,
    tjy_forklift_config::MissionConfiguration mission);

  bool activate(TimePoint now) noexcept;
  bool deactivate(TimePoint now) noexcept;
  bool start(
    const DockingTaskProfile & profile, const Goal & goal,
    std::uint64_t owner_authority_epoch,
    TimePoint now,
    const std::optional<ObservedRetreatSegment> & observed = std::nullopt,
    const std::optional<geometry_msgs::msg::TransformStamped> & odometry_to_map =
    std::nullopt) noexcept;
  // Verified pickup return can track its physical insertion line in continuous
  // odom after map admission. Other map-defined positioning keeps the map frame.
  const std::string & tracking_frame() const noexcept;
  // 放货位初始为空，不使用D435i。复用同一定位约束直线执行器，从pre-dock
  // 沿YAML中心线反向到dock_pose，不增加第二个运动控制状态机。
  bool start_dropoff_ingress(
    const DockingTaskProfile & profile, DockingActionIdentity identity,
    std::uint64_t owner_authority_epoch, TimePoint now) noexcept;
  // 历史检查点与精靠失败恢复复用map核准通道，回到pre-dock后再次交给
  // D435i。正常取货在Pivot后直接启动视觉纠偏，保留此入口兼容既有恢复。
  bool start_pickup_outside_approach(
    const DockingTaskProfile & profile, DockingActionIdentity identity,
    std::uint64_t owner_authority_epoch, TimePoint now) noexcept;
  // 4号末端停车复用同一个定位约束直线原语。start/target必须已经带有
  // 同一倒车车身航向；本模块只执行直线段，不推断站点或组织任务顺序。
  bool start_reverse_positioning(
    const tjy_forklift_config::Pose2d & start,
    const tjy_forklift_config::Pose2d & target,
    DockingActionIdentity identity, std::uint64_t owner_authority_epoch,
    TimePoint now) noexcept;
  bool release_goal(DockingActionIdentity identity, TimePoint now) noexcept;

  bool observe_owner_feedback(
    const tjy_forklift_interfaces::msg::HardwareFeedback & feedback,
    TimePoint received_at) noexcept;
  bool observe_safety_gate(
    const tjy_forklift_interfaces::msg::SafetyGate & gate,
    TimePoint received_at) noexcept;
  bool observe_localization_quality(
    const tjy_forklift_interfaces::msg::LocalizationQuality & quality,
    TimePoint received_at) noexcept;
  bool observe_tracked_pose(
    const geometry_msgs::msg::PoseStamped & pose,
    TimePoint received_at) noexcept;

  ConstrainedRetreatSnapshot tick(TimePoint now) noexcept;
  ConstrainedRetreatSnapshot snapshot() const;

private:
  bool accept_time(TimePoint now) noexcept;
  bool identity_matches(DockingActionIdentity identity) const noexcept;
  bool owner_healthy(
    const tjy_forklift_interfaces::msg::HardwareFeedback & feedback) const noexcept;
  bool inputs_fresh(TimePoint now) const noexcept;
  bool validate_goal(const DockingTaskProfile & profile, const Goal & goal) noexcept;
  bool configure_segment(
    const tjy_forklift_config::Pose2d & start,
    const tjy_forklift_config::Pose2d & target, double motion_sign,
    bool allow_reached_position = false) noexcept;
  bool begin_active_goal(
    Goal goal, std::uint64_t owner_authority_epoch, TimePoint now) noexcept;
  bool evaluate_pose(double & remaining_m, bool & target_reached) noexcept;
  ConstrainedRetreatSnapshot emit_park(
    ConstrainedRetreatState state, const char * detail) noexcept;
  ConstrainedRetreatSnapshot emit_motion(
    double speed_mps, double remaining_m, double angular_z_rad_s = 0.0) noexcept;
  ConstrainedRetreatSnapshot no_output(
    ConstrainedRetreatState state, const char * detail) noexcept;
  void enter_manual_review(const char * detail) noexcept;
  void enter_fault(const char * detail) noexcept;
  bool next_sequence() noexcept;
  void clear_action_state() noexcept;

  const tjy_forklift_config::VehicleConfiguration vehicle_;
  const tjy_forklift_config::MissionConfiguration mission_;
  const ConstrainedRetreatConfig config_;
  ConstrainedRetreatSnapshot snapshot_;
  std::optional<Goal> goal_;
  std::optional<tjy_forklift_interfaces::msg::HardwareFeedback> owner_feedback_;
  std::optional<tjy_forklift_interfaces::msg::SafetyGate> safety_gate_;
  std::optional<tjy_forklift_interfaces::msg::LocalizationQuality> localization_quality_;
  std::optional<geometry_msgs::msg::PoseStamped> tracked_pose_;
  std::optional<TimePoint> goal_started_at_;
  std::optional<TimePoint> owner_received_at_;
  std::optional<TimePoint> safety_received_at_;
  std::optional<TimePoint> localization_received_at_;
  std::optional<TimePoint> pose_received_at_;
  std::optional<TimePoint> last_time_;
  std::optional<TimePoint> last_retreat_command_at_;
  double last_retreat_speed_mps_{};
  tjy_forklift_config::Pose2d segment_start_;
  tjy_forklift_config::Pose2d segment_target_;
  std::string tracking_frame_;
  double segment_unit_x_{};
  double segment_unit_y_{};
  double segment_length_m_{};
  double motion_sign_{1.0};
  bool reverse_positioning_{false};
  bool pickup_outside_approach_{false};
  bool verified_pickup_return_{false};
  bool loaded_positioning_{false};
  std::uint64_t owner_authority_epoch_{};
  std::uint64_t sequence_{};
  std::uint64_t last_owner_feedback_revision_{};
  std::uint64_t last_safety_revision_{};
  std::uint64_t last_localization_revision_{};
  std::uint64_t stationary_feedback_floor_{};
  bool lifecycle_active_{false};
  bool owner_acknowledged_{false};
  bool initial_park_pending_{false};
  bool motion_started_{false};
  bool target_park_emitted_{false};
  bool manual_review_latched_{false};
  bool fault_latched_{false};
};

const char * constrained_retreat_state_name(ConstrainedRetreatState state) noexcept;

}  // namespace tjy_forklift_docking

#endif  // TJY_FORKLIFT_DOCKING__CONSTRAINED_RETREAT_EXECUTOR_HPP_
