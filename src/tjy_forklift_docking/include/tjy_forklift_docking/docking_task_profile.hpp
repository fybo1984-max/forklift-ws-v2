#ifndef TJY_FORKLIFT_DOCKING__DOCKING_TASK_PROFILE_HPP_
#define TJY_FORKLIFT_DOCKING__DOCKING_TASK_PROFILE_HPP_

#include <cstdint>
#include <string>

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_interfaces/action/precision_dock.hpp"
#include "tjy_forklift_interfaces/action/retreat_clear.hpp"
#include "tjy_forklift_interfaces/action/set_fork_height.hpp"
#include "tjy_forklift_interfaces/action/station_pivot.hpp"
#include "tjy_forklift_interfaces/action/transfer_load.hpp"

#include "tjy_forklift_docking/docking_types.hpp"

namespace tjy_forklift_docking
{

struct DockingTaskProfile
{
  TransferMode mode{TransferMode::kPickup};
  std::uint8_t mission_step{};
  std::uint32_t station_id{};
  std::string station_name;
  std::string frame_id;
  std::string load_id;
  tjy_forklift_config::Pose2d reviewed_alignment_pose;
  // Nav2到达航向与Pivot轴心/精靠航向分离；1号两次到达使用相反的核准偏置。
  tjy_forklift_config::Pose2d navigation_alignment_pose;
  tjy_forklift_config::Pose2d nominal_dock_pose;
  tjy_forklift_config::Pose2d retreat_clear_pose;
  double transfer_target_height_m{};
  double transfer_tolerance_m{};
  double nominal_insertion_depth_m{};
  double precision_speed_min_mps{};
  double precision_speed_max_mps{};
};

// 1号站两次取货共用旧完整循环实车核准的托盘外Pivot轴心，但以相反航向
// 到达。坐标和航向偏置只从mission.yaml读取，供Nav2、Pivot准入和最小
// 生产任务共用，避免三处各算一套目标点。
tjy_forklift_config::Pose2d make_station_1_pivot_axis_pose(
  const tjy_forklift_config::MissionConfiguration & mission,
  std::uint8_t mission_step);

// Converts only the fixed reviewed 4->1->2->1->3->4 mission. Station 1 is the
// pickup and stations 2/3 are drop-offs; accepting any other pairing would
// silently create a second business plan outside mission.yaml.
DockingTaskProfile make_docking_task_profile(
  const tjy_forklift_config::VehicleConfiguration & vehicle,
  const tjy_forklift_config::MissionConfiguration & mission,
  std::uint8_t mission_step,
  TransferMode mode,
  std::uint32_t station_id);

// 仅供不含任务步号的内部子动作复核共同几何。父TransferLoad入口必须使用
// 上面的显式mission_step重载，不能用此重载建立任务身份。
DockingTaskProfile make_docking_task_profile(
  const tjy_forklift_config::VehicleConfiguration & vehicle,
  const tjy_forklift_config::MissionConfiguration & mission,
  TransferMode mode,
  std::uint32_t station_id);

tjy_forklift_interfaces::action::TransferLoad::Goal make_transfer_goal(
  const DockingTaskProfile & profile,
  std::uint64_t mission_epoch,
  std::uint64_t transfer_token,
  const tjy_forklift_config::VehicleConfiguration & vehicle,
  const tjy_forklift_config::MissionConfiguration & mission);

tjy_forklift_interfaces::action::SetForkHeight::Goal make_fork_height_goal(
  const DockingTaskProfile & profile,
  const DockingDecision & decision,
  const tjy_forklift_config::VehicleConfiguration & vehicle,
  const tjy_forklift_config::MissionConfiguration & mission);

tjy_forklift_interfaces::action::PrecisionDock::Goal make_precision_goal(
  const DockingTaskProfile & profile,
  const DockingDecision & decision,
  const tjy_forklift_config::VehicleConfiguration & vehicle,
  const tjy_forklift_config::MissionConfiguration & mission);

tjy_forklift_interfaces::action::StationPivot::Goal make_station_pivot_goal(
  const DockingTaskProfile & profile,
  const DockingDecision & decision,
  const tjy_forklift_config::VehicleConfiguration & vehicle,
  const tjy_forklift_config::MissionConfiguration & mission);

tjy_forklift_interfaces::action::RetreatClear::Goal make_retreat_clear_goal(
  const DockingTaskProfile & profile,
  const DockingDecision & decision,
  const tjy_forklift_config::VehicleConfiguration & vehicle,
  const tjy_forklift_config::MissionConfiguration & mission);

}  // namespace tjy_forklift_docking

#endif  // TJY_FORKLIFT_DOCKING__DOCKING_TASK_PROFILE_HPP_
