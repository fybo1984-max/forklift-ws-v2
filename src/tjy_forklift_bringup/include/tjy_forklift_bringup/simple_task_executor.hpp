#ifndef TJY_FORKLIFT_BRINGUP__SIMPLE_TASK_EXECUTOR_HPP_
#define TJY_FORKLIFT_BRINGUP__SIMPLE_TASK_EXECUTOR_HPP_

#include <cstdint>
#include <vector>

#include "tjy_forklift_bringup/simple_task_plan.hpp"
#include "tjy_forklift_bringup/live_test_envelope_record.hpp"
#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_mission/mission_cycle.hpp"

namespace tjy_forklift_bringup
{

// 固定循环只由这些通用动作组成。站号和几何来自当前SimpleTaskPlan，
// 不在枚举中制造1号/2号/3号专用分支。
enum class SimpleTaskAction : std::uint8_t
{
  kNavigate,
  kStationPivot,
  kPickupOutsideApproach,
  kPrecisionApproach,
  kDropoffIngress,
  kPrepareForkHeight,
  kPrepareTransportHeight,
  kInsertForks,
  kWithdrawForks,
  kSetForkHeight,
  kRetreatClear,
  kFinalReversePivot,
  kFinalReverse,
  kFinalHeadingPivot,
  kFinalPark,
  kHold,
};

struct SimpleTaskCommand
{
  SimpleTaskAction action{SimpleTaskAction::kHold};
  std::uint32_t station_id{};
  std::uint64_t task_epoch{};
  std::uint64_t action_token{};
};

// 唯一任务顺序模块。它不创建ROS端点、不打开CAN，也不实现任何运动控制律；
// 调用者只需执行current_command并用同一token报告结果。任务快照、载荷状态、
// 2/3号禁行区和动作顺序因此只有一个事实来源。
class SimpleTaskExecutor final
{
public:
  SimpleTaskExecutor(
    tjy_forklift_config::RuntimeConfiguration runtime,
    const tjy_forklift_mission::MissionSnapshot & saved,
    const std::optional<ReviewedPickupRetreat> & reviewed = std::nullopt,
    const std::optional<ReviewedCarriedPallet> & carried_seed = std::nullopt,
    const std::optional<ReviewedWithdrawal> & withdrawal_review = std::nullopt);

  SimpleTaskCommand current_command() const noexcept;
  const SimpleTaskPlan & current_plan() const noexcept;
  tjy_forklift_mission::MissionSnapshot snapshot() const;
  tjy_forklift_mission::MissionDecision decision() const noexcept;

  bool report_action_succeeded(
    SimpleTaskAction action, std::uint64_t action_token);
  // 仅Pivot在车辆尚未进入托盘外进场前可返回同一步骤的Nav2轴心点。
  // D435i精靠失败后不能再回放Nav2：此时车身已完成90度转向，Nav2在
  // 近距离同一点会产生正反速度振荡。插叉、升降和退离同样不得重放。
  bool report_realign_required(
    SimpleTaskAction action, std::uint64_t action_token) noexcept;
  bool set_operational_hold(bool active) noexcept;
  bool observe_physical_state(
    const tjy_forklift_mission::PhysicalState & state) noexcept;
  bool require_manual_review(
    tjy_forklift_mission::RecoveryBoundary boundary) noexcept;
  bool record_carried_pallet_geometry(
    const tjy_forklift_mission::CarriedPalletGeometry & geometry) noexcept;

private:
  void derive_actions_for_current_step();
  bool complete_current_mission_step();
  bool advance_action_token() noexcept;

  const tjy_forklift_config::RuntimeConfiguration runtime_;
  tjy_forklift_mission::MissionCycle mission_;
  std::optional<tjy_forklift_mission::CarriedPalletGeometry> carried_pallet_geometry_;
  // An absolute height recheck is not a replay of the completed navigation or
  // Pivot. Its durable action checkpoint remains unchanged until ingress.
  bool transport_height_recheck_pending_{false};
  bool dropoff_alignment_retry_{false};
  SimpleTaskPlan plan_;
  std::vector<SimpleTaskAction> actions_;
  std::size_t action_index_{};
  std::uint64_t action_token_{1U};
};

const char * simple_task_action_name(SimpleTaskAction action) noexcept;

}  // namespace tjy_forklift_bringup

#endif  // TJY_FORKLIFT_BRINGUP__SIMPLE_TASK_EXECUTOR_HPP_
