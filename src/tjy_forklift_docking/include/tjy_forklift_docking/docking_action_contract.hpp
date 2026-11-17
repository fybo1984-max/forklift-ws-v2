#ifndef TJY_FORKLIFT_DOCKING__DOCKING_ACTION_CONTRACT_HPP_
#define TJY_FORKLIFT_DOCKING__DOCKING_ACTION_CONTRACT_HPP_

#include <cstdint>

#include "tjy_forklift_interfaces/action/precision_dock.hpp"
#include "tjy_forklift_interfaces/action/retreat_clear.hpp"
#include "tjy_forklift_interfaces/action/set_fork_height.hpp"
#include "tjy_forklift_interfaces/action/station_pivot.hpp"
#include "tjy_forklift_interfaces/action/transfer_load.hpp"

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_docking/docking_types.hpp"

namespace tjy_forklift_docking
{

enum class DockingActionEndpoint : std::uint8_t
{
  kPrecisionDock,
  kStationPivot,
  kSetForkHeight,
  kRetreatClear,
};

// ROS action传输结果与动作载荷分开保存。rejected/aborted/canceled均表示
// 终止已确认；communication failure无法证明物理结果，绝不能授予重放权限。
enum class DockingChildResult : std::uint8_t
{
  kSucceeded,
  kRejected,
  kAborted,
  kCanceled,
  kCommunicationFailure,
};

struct DockingActionIdentity
{
  std::uint64_t mission_epoch{};
  std::uint64_t action_token{};
};

struct ActiveTransferTask
{
  std::uint64_t mission_epoch{};
  std::uint64_t transfer_token{};
  TransferMode mode{TransferMode::kPickup};
  std::uint32_t station_id{};
  std::uint8_t mission_step{};
};

// Internal action goals must be bound to the exact supervisor decision. A ROS
// action goal UUID is transport-local and cannot replace this durable mission
// identity after a server restart or a delayed callback.
bool action_identity_matches(
  const DockingDecision & decision,
  DockingActionEndpoint endpoint,
  DockingActionIdentity identity) noexcept;

bool precision_goal_matches(
  const DockingDecision & decision,
  const tjy_forklift_interfaces::action::PrecisionDock::Goal & goal) noexcept;

bool station_pivot_goal_matches(
  const DockingDecision & decision,
  const tjy_forklift_interfaces::action::StationPivot::Goal & goal) noexcept;

bool fork_height_goal_matches(
  const DockingDecision & decision,
  TransferMode mode,
  const tjy_forklift_interfaces::action::SetForkHeight::Goal & goal,
  const tjy_forklift_config::VehicleConfiguration & vehicle) noexcept;

DockingActionIdentity action_identity(
  const tjy_forklift_interfaces::action::PrecisionDock::Goal & goal) noexcept;
DockingActionIdentity action_identity(
  const tjy_forklift_interfaces::action::PrecisionDock::Feedback & feedback) noexcept;
DockingActionIdentity action_identity(
  const tjy_forklift_interfaces::action::PrecisionDock::Result & result) noexcept;

DockingActionIdentity action_identity(
  const tjy_forklift_interfaces::action::StationPivot::Goal & goal) noexcept;
DockingActionIdentity action_identity(
  const tjy_forklift_interfaces::action::StationPivot::Feedback & feedback) noexcept;
DockingActionIdentity action_identity(
  const tjy_forklift_interfaces::action::StationPivot::Result & result) noexcept;

DockingActionIdentity action_identity(
  const tjy_forklift_interfaces::action::SetForkHeight::Goal & goal) noexcept;
DockingActionIdentity action_identity(
  const tjy_forklift_interfaces::action::SetForkHeight::Feedback & feedback) noexcept;
DockingActionIdentity action_identity(
  const tjy_forklift_interfaces::action::SetForkHeight::Result & result) noexcept;

DockingActionIdentity action_identity(
  const tjy_forklift_interfaces::action::RetreatClear::Goal & goal) noexcept;
DockingActionIdentity action_identity(
  const tjy_forklift_interfaces::action::RetreatClear::Feedback & feedback) noexcept;
DockingActionIdentity action_identity(
  const tjy_forklift_interfaces::action::RetreatClear::Result & result) noexcept;

bool valid_transfer_goal(
  const tjy_forklift_interfaces::action::TransferLoad::Goal & goal,
  const tjy_forklift_config::VehicleConfiguration & vehicle) noexcept;
bool transfer_goal_matches(
  const ActiveTransferTask & task,
  const tjy_forklift_interfaces::action::TransferLoad::Goal & goal,
  const tjy_forklift_config::VehicleConfiguration & vehicle) noexcept;
bool transfer_identity_matches(
  const ActiveTransferTask & task,
  const tjy_forklift_interfaces::action::TransferLoad::Feedback & feedback) noexcept;
bool transfer_identity_matches(
  const ActiveTransferTask & task,
  const tjy_forklift_interfaces::action::TransferLoad::Result & result) noexcept;

}  // namespace tjy_forklift_docking

#endif  // TJY_FORKLIFT_DOCKING__DOCKING_ACTION_CONTRACT_HPP_
