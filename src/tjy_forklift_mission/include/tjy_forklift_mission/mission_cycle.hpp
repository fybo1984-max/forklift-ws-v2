#ifndef TJY_FORKLIFT_MISSION__MISSION_CYCLE_HPP_
#define TJY_FORKLIFT_MISSION__MISSION_CYCLE_HPP_

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace tjy_forklift_mission
{

enum class CompletionSource : std::uint8_t
{
  kNavigation,
  kPrecisionDocking,
  kLoadTransfer,
};

enum class MissionOperation : std::uint8_t
{
  kNavigate,
  kPrecisionDock,
  kPickup,
  kDropoff,
};

enum class MissionLoadState : std::uint8_t
{
  kEmpty,
  kLoaded,
};

enum class MissionState : std::uint8_t
{
  kAwaitingCompletion,
  kOperationalHold,
  kManualReviewHold,
  kComplete,
};

enum class RecoveryBoundary : std::uint8_t
{
  kReversible,
  kInsertionInProgress,
  kForkContact,
  kForkInserted,
  kLiftInProgress,
  kFeedbackContradiction,
  kInternalFault,
};

struct MissionStep
{
  std::uint32_t station_id{};
  MissionOperation operation{MissionOperation::kNavigate};
};

bool operator==(const MissionStep & lhs, const MissionStep & rhs) noexcept;

struct CompletionEvent
{
  std::uint32_t station_id{};
  CompletionSource source{CompletionSource::kNavigation};
  std::uint64_t task_epoch{};
};

struct PhysicalState
{
  bool fork_contact{false};
  bool fork_inserted{false};
  bool lift_moving{false};
  bool feedback_consistent{true};
  bool insertion_irreversible{false};
};

struct CarriedPalletGeometry
{
  std::uint64_t insertion_action_token{};
  // Measured pallet face in base_footprint after complete, stopped insertion.
  // This is retained shape evidence, never a freshness lease or motion permit.
  double face_x_m{};
  double face_y_m{};
  double face_yaw_rad{};
};

struct MissionSnapshot
{
  // The exact plan is retained because a hash collision must never authorize a
  // different physical task after recovery.
  std::vector<MissionStep> plan;
  std::size_t current_step{};
  // 当前业务步骤中已经完成的通用动作数量。它不解释动作含义，只用于
  // 可逆阶段进程重启后继续当前动作，避免重新执行Nav2/Pivot。
  std::uint32_t action_progress{};
  std::uint64_t task_epoch{};
  std::uint64_t revision{};
  MissionState state{MissionState::kAwaitingCompletion};
  RecoveryBoundary recovery_boundary{RecoveryBoundary::kReversible};
  MissionLoadState load_state{MissionLoadState::kEmpty};
  std::optional<CarriedPalletGeometry> carried_pallet_geometry;
  // Retain the existing pre-contact Nav2 retry heading across maintenance.
  bool dropoff_alignment_retry{};
};

struct MissionDecision
{
  MissionState state{MissionState::kAwaitingCompletion};
  std::size_t current_step{};
  std::size_t step_count{};
  std::uint32_t station_id{};
  MissionOperation operation{MissionOperation::kNavigate};
  CompletionSource expected_source{CompletionSource::kNavigation};
  std::uint64_t task_epoch{};
  std::uint64_t revision{};
  RecoveryBoundary recovery_boundary{RecoveryBoundary::kReversible};
  MissionLoadState load_state{MissionLoadState::kEmpty};
  bool task_preserved{true};
  bool automatic_replay_allowed{true};
  bool process_should_exit{false};
  // 放货完成后由持久任务步骤确定性推导；普通恢复保持，只有新的空场任务清除。
  bool station_2_keepout_active{false};
  bool station_3_keepout_active{false};
};

class MissionCycle final
{
public:
  explicit MissionCycle(std::vector<MissionStep> plan);

  bool report_completion(const CompletionEvent & event) noexcept;
  // 只接受同一步骤内严格递增的动作检查点；业务步骤完成时自动清零。
  bool report_action_progress(std::uint32_t completed_actions) noexcept;
  // 接触前允许退回同一步骤内更早的通用动作；不可逆边界禁止回退。
  // completed_actions表示恢复后仍视为完成的动作数量。
  bool rewind_action_progress(std::uint32_t completed_actions) noexcept;
  bool set_operational_hold(bool active) noexcept;
  bool observe_physical_state(const PhysicalState & state) noexcept;
  // Persists a fail-closed physical-review boundary raised by another Mission
  // safety component, such as loss of an irreversible authority grant.
  bool require_manual_review(RecoveryBoundary boundary) noexcept;
  // 现场确认未接触后，可将空载取货的可逆中断/软件Hold退回本步骤起点(0)。
  // 放货action3补高校验中断后，只有现场确认载货平稳才允许重新核验同一
  // 绝对运输高度。降叉或载荷转移后的检查点不能使用这一复核。
  bool confirm_before_contact_recovery(
    std::uint32_t completed_actions,
    bool supported_transport_load_reviewed = false) noexcept;
  // 仅人工确认完全退叉、空载、托盘落回当前取货位后调用；不是自动物理推断。
  // 可重置本次取货中断或撤销紧接取货的运输起点，保留此前放货禁行事实并换epoch。
  bool confirm_manual_pickup_reset(
    bool forks_clear, bool vehicle_empty, bool pallet_grounded_at_pickup) noexcept;
  // 当前取货已完成插叉(action 6)，经人工复核叉高及支撑正常，或已完成
  // 升降(action 7)时，允许原位重新核验运输高度后继续定位退离。
  // 保留插叉完成、载荷及不可重放边界；重新闭环确认绝对运输高度后退离。
  // 换epoch使旧进程事件失效，当前人工复核不能用于另一次重启。
  bool confirm_loaded_pickup_retreat(bool supported_pallet, bool reviewed_height_valid) noexcept;
  // Explicit grounded-pallet review resumes dropoff withdrawal or its committed
  // retreat checkpoint. Preserve the boundary and renew identity, without lowering.
  bool confirm_lowered_withdrawal_resume(bool pallet_grounded) noexcept;
  // Only the loaded dropoff step's first absolute-height action can close this
  // temporary lift boundary. Completion is supplied by the sole task executor.
  bool confirm_transport_height_ready() noexcept;
  // 仅允许已完成、空载且无不可逆边界的任务进入下一轮。
  bool start_new_empty_field_mission() noexcept;

  MissionSnapshot snapshot() const;
  bool restore(const MissionSnapshot & saved) noexcept;
  MissionDecision decision() const noexcept;

private:
  bool pristine_for_restore() const noexcept;
  void increment_revision() noexcept;
  bool increment_epoch() noexcept;
  void enter_manual_review(RecoveryBoundary boundary) noexcept;

  std::vector<MissionStep> plan_;
  std::size_t current_step_{};
  std::uint32_t action_progress_{};
  std::uint64_t task_epoch_{1U};
  std::uint64_t revision_{};
  MissionState state_{MissionState::kAwaitingCompletion};
  RecoveryBoundary recovery_boundary_{RecoveryBoundary::kReversible};
  MissionLoadState load_state_{MissionLoadState::kEmpty};
  bool restore_attempted_{false};
};

}  // namespace tjy_forklift_mission

#endif  // TJY_FORKLIFT_MISSION__MISSION_CYCLE_HPP_
