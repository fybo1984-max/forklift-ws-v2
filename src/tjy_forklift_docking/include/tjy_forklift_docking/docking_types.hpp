#ifndef TJY_FORKLIFT_DOCKING__DOCKING_TYPES_HPP_
#define TJY_FORKLIFT_DOCKING__DOCKING_TYPES_HPP_

#include <cstdint>

namespace tjy_forklift_docking
{

// 这些类型只描述通用装卸动作，不拥有流程状态。动作顺序由唯一简单任务执行器管理。
enum class TransferMode : std::uint8_t {kPickup, kDropoff};

enum class DockingPhase : std::uint8_t
{
  kIdle,
  kNavigateToAlignment,
  kStationPivot,
  kPrecisionApproach,
  kInsertOrWithdraw,
  kLiftOrLower,
  kRetreatClear,
  kComplete,
  kManualReviewHold,
};

enum class DockingAction : std::uint8_t
{
  kPark,
  kNavigateToReviewedAlignment,
  kStationPivot,
  kPrecisionApproach,
  kInsertForks,
  kWithdrawForks,
  kSetTransferHeight,
  kRetreatClear,
  kComplete,
  kRequirePhysicalReview,
};

struct DockingDecision
{
  DockingPhase phase{DockingPhase::kIdle};
  DockingAction action{DockingAction::kPark};
  std::uint64_t mission_epoch{};
  std::uint64_t revision{};
  std::uint64_t action_token{};
  bool task_preserved{false};
  bool process_should_exit{false};
};

}  // namespace tjy_forklift_docking

#endif  // TJY_FORKLIFT_DOCKING__DOCKING_TYPES_HPP_
