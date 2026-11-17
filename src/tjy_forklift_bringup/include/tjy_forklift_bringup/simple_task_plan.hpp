#ifndef TJY_FORKLIFT_BRINGUP__SIMPLE_TASK_PLAN_HPP_
#define TJY_FORKLIFT_BRINGUP__SIMPLE_TASK_PLAN_HPP_

#include <cstdint>
#include <optional>

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_docking/docking_task_profile.hpp"
#include "tjy_forklift_mission/mission_cycle.hpp"

namespace tjy_forklift_bringup
{

// 4号末端停车沿用旧工程完整实车循环已经通过的几何：先导航到外侧空区，
// 再将车身转到倒车轴线，直线倒入最终点，最后在最终点调正车头。
// 这里只保存由mission.yaml派生的几何，不实现动作状态机。
struct FinalParkingPlan
{
  tjy_forklift_config::Pose2d approach_pose;
  tjy_forklift_config::Pose2d reverse_start_pose;
  tjy_forklift_config::Pose2d reverse_target_pose;
  tjy_forklift_config::Pose2d final_pose;
};

// 当前步骤的派生几何，不保存任务快照或动作身份。唯一活动任务状态始终由
// MissionCycle持有，避免恢复后旧快照与新epoch同时存在。
struct SimpleTaskPlan
{
  tjy_forklift_config::Pose2d navigation_pose;
  std::optional<tjy_forklift_docking::DockingTaskProfile> docking;
  std::optional<FinalParkingPlan> final_parking;

  bool requires_pivot() const noexcept
  {
    return docking.has_value() || final_parking.has_value();
  }
};

SimpleTaskPlan make_simple_task_plan(
  const tjy_forklift_config::RuntimeConfiguration & runtime,
  const tjy_forklift_mission::MissionSnapshot & snapshot);

// Empty parking uses the measured stopped position. Pallet placement continues
// to use its fixed surveyed insertion axis. No action or hardware state lives here.
std::optional<FinalParkingPlan> make_live_final_parking_plan(
  const tjy_forklift_config::MissionConfiguration & mission,
  const tjy_forklift_config::Pose2d & measured_pose) noexcept;

// Pose coordinates are metres/radians in mission.frame_id. Source age uses the
// existing localization lease, so a stopped action waits for a new TF sample.
std::optional<tjy_forklift_config::Pose2d> fresh_map_pose(
  const tjy_forklift_config::MissionConfiguration & mission,
  const tjy_forklift_config::Pose2d & measured_pose, double source_age_s) noexcept;

bool final_parking_pose_accepted(
  const tjy_forklift_config::MissionConfiguration & mission,
  const tjy_forklift_config::Pose2d & measured_pose) noexcept;

tjy_forklift_mission::MissionSnapshot load_simple_task_snapshot(
  const tjy_forklift_config::RuntimeConfiguration & runtime);

}  // namespace tjy_forklift_bringup

#endif  // TJY_FORKLIFT_BRINGUP__SIMPLE_TASK_PLAN_HPP_
