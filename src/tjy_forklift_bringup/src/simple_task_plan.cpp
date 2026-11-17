#include "tjy_forklift_bringup/simple_task_plan.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>

#include "tjy_forklift_mission/mission_runtime_config.hpp"
#include "tjy_forklift_mission/mission_snapshot_store.hpp"

namespace tjy_forklift_bringup
{

namespace
{

using tjy_forklift_docking::TransferMode;
using tjy_forklift_mission::MissionLoadState;
using tjy_forklift_mission::MissionOperation;
using tjy_forklift_mission::MissionState;
using tjy_forklift_mission::RecoveryBoundary;

bool loaded_pickup_retreat(const tjy_forklift_mission::MissionSnapshot & snapshot)
{
  return snapshot.current_step < snapshot.plan.size() &&
         snapshot.plan[snapshot.current_step].operation == MissionOperation::kPickup &&
         (snapshot.action_progress == 6U || snapshot.action_progress == 7U) &&
         snapshot.load_state == MissionLoadState::kLoaded &&
         snapshot.recovery_boundary == RecoveryBoundary::kLiftInProgress;
}

bool lowered_withdrawal(const tjy_forklift_mission::MissionSnapshot & snapshot)
{
  // Only an explicit grounded-pallet review can restore AwaitingCompletion
  // across this boundary. Planning must preserve that boundary during withdrawal.
  return snapshot.current_step < snapshot.plan.size() &&
         snapshot.plan[snapshot.current_step].operation == MissionOperation::kDropoff &&
         (snapshot.action_progress == 5U || snapshot.action_progress == 6U) &&
         snapshot.load_state == MissionLoadState::kLoaded &&
         snapshot.recovery_boundary == RecoveryBoundary::kLiftInProgress;
}

void validate_snapshot(
  const tjy_forklift_config::RuntimeConfiguration & runtime,
  const tjy_forklift_mission::MissionSnapshot & snapshot)
{
  if (snapshot.plan != tjy_forklift_mission::make_mission_plan(runtime.mission) ||
    snapshot.current_step >= snapshot.plan.size() ||
    snapshot.current_step > std::numeric_limits<std::uint8_t>::max() ||
    snapshot.task_epoch == 0U ||
    snapshot.state != MissionState::kAwaitingCompletion ||
    (snapshot.recovery_boundary != RecoveryBoundary::kReversible &&
    !loaded_pickup_retreat(snapshot) && !lowered_withdrawal(snapshot)))
  {
    throw std::runtime_error(
            "任务快照与固定循环不一致，或当前动作已跨过可自动恢复边界");
  }
}

}  // namespace

SimpleTaskPlan make_simple_task_plan(
  const tjy_forklift_config::RuntimeConfiguration & runtime,
  const tjy_forklift_mission::MissionSnapshot & snapshot)
{
  validate_snapshot(runtime, snapshot);

  SimpleTaskPlan output;
  const auto & step = snapshot.plan[snapshot.current_step];
  const auto mission_step = static_cast<std::uint8_t>(snapshot.current_step);
  if (step.operation == MissionOperation::kPickup) {
    if (snapshot.load_state != MissionLoadState::kEmpty && !loaded_pickup_retreat(snapshot)) {
      throw std::runtime_error("取货步骤要求快照为空载");
    }
    output.docking = tjy_forklift_docking::make_docking_task_profile(
      runtime.vehicle, runtime.mission, mission_step, TransferMode::kPickup,
      step.station_id);
    output.navigation_pose = output.docking->navigation_alignment_pose;
  } else if (step.operation == MissionOperation::kDropoff) {
    if (snapshot.load_state != MissionLoadState::kLoaded) {
      throw std::runtime_error("放货步骤要求快照为载货");
    }
    output.docking = tjy_forklift_docking::make_docking_task_profile(
      runtime.vehicle, runtime.mission, mission_step, TransferMode::kDropoff,
      step.station_id);
    output.navigation_pose = output.docking->navigation_alignment_pose;
  } else if (step.operation == MissionOperation::kNavigate && step.station_id == 4U) {
    if (snapshot.load_state != MissionLoadState::kEmpty) {
      throw std::runtime_error("最终返回4号持续PARK前任务必须为空载");
    }
    const auto & approach = runtime.mission.station_4.return_approach_pose;
    const auto & final_pose = runtime.mission.station_4.navigation_pose;
    const double reverse_heading = std::atan2(
      approach.y_m - final_pose.y_m, approach.x_m - final_pose.x_m);
    output.navigation_pose = approach;
    output.final_parking = FinalParkingPlan{
      approach,
      {approach.x_m, approach.y_m, reverse_heading},
      {final_pose.x_m, final_pose.y_m, reverse_heading},
      final_pose};
  } else {
    throw std::runtime_error("简单执行器收到固定循环之外的任务步骤");
  }
  return output;
}

std::optional<FinalParkingPlan> make_live_final_parking_plan(
  const tjy_forklift_config::MissionConfiguration & mission,
  const tjy_forklift_config::Pose2d & measured_pose) noexcept
{
  const auto & target = mission.station_4.navigation_pose;
  const double dx = measured_pose.x_m - target.x_m;
  const double dy = measured_pose.y_m - target.y_m;
  const double distance = std::hypot(dx, dy);
  if (!std::isfinite(measured_pose.x_m) || !std::isfinite(measured_pose.y_m) ||
    !std::isfinite(measured_pose.yaw_rad) ||
    distance > mission.acceptance.station4_max_approach_distance_m)
  {
    return std::nullopt;
  }
  // The old accepted return derives its bearing from the actual stopped pose.
  // Inside the endpoint tolerance there is no remaining line to aim at.
  const double heading = distance <= mission.navigation.nav2.goal_xy_tolerance_m ?
    measured_pose.yaw_rad : std::atan2(dy, dx);
  return FinalParkingPlan{
    measured_pose,
    {measured_pose.x_m, measured_pose.y_m, heading},
    {target.x_m, target.y_m, heading}, target};
}

std::optional<tjy_forklift_config::Pose2d> fresh_map_pose(
  const tjy_forklift_config::MissionConfiguration & mission,
  const tjy_forklift_config::Pose2d & measured_pose, double source_age_s) noexcept
{
  if (!std::isfinite(source_age_s) || source_age_s < 0.0 ||
    source_age_s >= mission.localization.tracked_pose_timeout_s ||
    !std::isfinite(measured_pose.x_m) || !std::isfinite(measured_pose.y_m) ||
    !std::isfinite(measured_pose.yaw_rad))
  {
    return std::nullopt;
  }
  return measured_pose;
}

bool final_parking_pose_accepted(
  const tjy_forklift_config::MissionConfiguration & mission,
  const tjy_forklift_config::Pose2d & measured_pose) noexcept
{
  const auto & target = mission.station_4.navigation_pose;
  return std::isfinite(measured_pose.x_m) && std::isfinite(measured_pose.y_m) &&
         std::isfinite(measured_pose.yaw_rad) &&
         std::abs(measured_pose.x_m - target.x_m) <=
         mission.acceptance.station4_x_tolerance_m &&
         std::abs(measured_pose.y_m - target.y_m) <=
         mission.acceptance.station4_y_tolerance_m &&
         std::abs(std::remainder(measured_pose.yaw_rad - target.yaw_rad, 2.0 * std::acos(-1.0))) <=
         mission.acceptance.station4_yaw_tolerance_rad;
}

tjy_forklift_mission::MissionSnapshot load_simple_task_snapshot(
  const tjy_forklift_config::RuntimeConfiguration & runtime)
{
  const auto loaded = tjy_forklift_mission::MissionSnapshotStore(
    runtime.mission.runtime.snapshot_path).load();
  if (loaded.status != tjy_forklift_mission::SnapshotLoadStatus::kLoaded ||
    !loaded.snapshot.has_value())
  {
    throw std::runtime_error("无法读取任务快照: " + loaded.detail);
  }
  // 这里只负责可靠加载。恢复后epoch/revision的唯一升级、落盘和步骤几何派生
  // 全部由同一个简单任务执行器完成。
  return *loaded.snapshot;
}

}  // namespace tjy_forklift_bringup
