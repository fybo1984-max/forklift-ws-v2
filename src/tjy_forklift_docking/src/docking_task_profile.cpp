#include "tjy_forklift_docking/docking_task_profile.hpp"

#include "tjy_forklift_docking/docking_action_contract.hpp"

#include <array>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace tjy_forklift_docking
{
namespace
{

bool positive_finite(double value) noexcept
{
  return std::isfinite(value) && value > 0.0;
}

bool finite_pose(const tjy_forklift_config::Pose2d & pose) noexcept
{
  return std::isfinite(pose.x_m) && std::isfinite(pose.y_m) &&
         std::isfinite(pose.yaw_rad);
}

double normalize_angle(double angle) noexcept
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

bool reviewed_step(
  std::uint8_t mission_step, TransferMode mode, std::uint32_t station_id) noexcept
{
  return (mission_step == 0U && mode == TransferMode::kPickup && station_id == 1U) ||
         (mission_step == 1U && mode == TransferMode::kDropoff && station_id == 2U) ||
         (mission_step == 2U && mode == TransferMode::kPickup && station_id == 1U) ||
         (mission_step == 3U && mode == TransferMode::kDropoff && station_id == 3U);
}

geometry_msgs::msg::PoseStamped pose_stamped(
  const std::string & frame_id,
  const tjy_forklift_config::Pose2d & pose)
{
  geometry_msgs::msg::PoseStamped output;
  output.header.frame_id = frame_id;
  output.pose.position.x = pose.x_m;
  output.pose.position.y = pose.y_m;
  // All station poses are planar map-frame poses. Half-angle construction
  // preserves REP-103 +z counter-clockwise yaw without a hidden TF lookup.
  output.pose.orientation.z = std::sin(pose.yaw_rad / 2.0);
  output.pose.orientation.w = std::cos(pose.yaw_rad / 2.0);
  return output;
}

void validate_profile(const DockingTaskProfile & profile)
{
  if (!reviewed_step(profile.mission_step, profile.mode, profile.station_id) ||
    profile.station_name != "station_" + std::to_string(profile.station_id) ||
    profile.frame_id.empty() || profile.load_id.empty() ||
    !finite_pose(profile.reviewed_alignment_pose) ||
    !finite_pose(profile.navigation_alignment_pose) ||
    !finite_pose(profile.nominal_dock_pose) ||
    !finite_pose(profile.retreat_clear_pose) ||
    !positive_finite(profile.transfer_target_height_m) ||
    !positive_finite(profile.transfer_tolerance_m) ||
    !positive_finite(profile.nominal_insertion_depth_m) ||
    !positive_finite(profile.precision_speed_min_mps) ||
    !positive_finite(profile.precision_speed_max_mps) ||
    profile.precision_speed_min_mps > profile.precision_speed_max_mps)
  {
    throw std::invalid_argument("docking task profile contains invalid authoritative values");
  }
}

bool same_pose(
  const tjy_forklift_config::Pose2d & left,
  const tjy_forklift_config::Pose2d & right) noexcept
{
  return left.x_m == right.x_m && left.y_m == right.y_m &&
         left.yaw_rad == right.yaw_rad;
}

bool matches_authoritative_config(
  const DockingTaskProfile & profile,
  const tjy_forklift_config::VehicleConfiguration & vehicle,
  const tjy_forklift_config::MissionConfiguration & mission) noexcept
{
  try {
    const auto expected = make_docking_task_profile(
      vehicle, mission, profile.mission_step, profile.mode, profile.station_id);
    return profile.station_name == expected.station_name &&
           profile.frame_id == expected.frame_id &&
           profile.load_id == expected.load_id &&
           same_pose(profile.reviewed_alignment_pose, expected.reviewed_alignment_pose) &&
           same_pose(profile.navigation_alignment_pose, expected.navigation_alignment_pose) &&
           same_pose(profile.nominal_dock_pose, expected.nominal_dock_pose) &&
           same_pose(profile.retreat_clear_pose, expected.retreat_clear_pose) &&
           profile.transfer_target_height_m == expected.transfer_target_height_m &&
           profile.transfer_tolerance_m == expected.transfer_tolerance_m &&
           profile.nominal_insertion_depth_m == expected.nominal_insertion_depth_m &&
           profile.precision_speed_min_mps == expected.precision_speed_min_mps &&
           profile.precision_speed_max_mps == expected.precision_speed_max_mps;
  } catch (const std::exception &) {
    return false;
  }
}

}  // namespace

tjy_forklift_config::Pose2d make_station_1_pivot_axis_pose(
  const tjy_forklift_config::MissionConfiguration & mission,
  std::uint8_t mission_step)
{
  if (mission_step != 0U && mission_step != 2U) {
    throw std::invalid_argument("1号Pivot轴心只适用于两次核准取货步骤");
  }
  const auto & station = mission.station_1;
  auto output = station.pivot_axis_pose;
  const double offset = mission_step == 0U ?
    station.first_arrival_yaw_offset_rad : station.return_arrival_yaw_offset_rad;
  output.yaw_rad = normalize_angle(station.dock_pose.yaw_rad + offset);
  if (!finite_pose(output)) {
    throw std::invalid_argument("1号Pivot外侧轴心无法由权威配置形成有限位姿");
  }
  return output;
}

DockingTaskProfile make_docking_task_profile(
  const tjy_forklift_config::VehicleConfiguration & vehicle,
  const tjy_forklift_config::MissionConfiguration & mission,
  std::uint8_t mission_step,
  TransferMode mode,
  std::uint32_t station_id)
{
  DockingTaskProfile output;
  output.mode = mode;
  output.mission_step = mission_step;
  output.station_id = station_id;
  output.station_name = "station_" + std::to_string(station_id);
  output.frame_id = mission.frame_id;
  output.load_id = vehicle.geometry.load_profile_id;
  output.nominal_insertion_depth_m = vehicle.geometry.nominal_insertion_depth_m;
  output.precision_speed_min_mps = vehicle.motion.precision_speed_min_mps;
  output.precision_speed_max_mps = vehicle.motion.precision_speed_max_mps;

  if ((mission_step == 0U || mission_step == 2U) &&
    mode == TransferMode::kPickup && station_id == 1U)
  {
    output.reviewed_alignment_pose = mission.station_1.pre_dock_pose;
    output.navigation_alignment_pose =
      make_station_1_pivot_axis_pose(mission, mission_step);
    output.nominal_dock_pose = mission.station_1.dock_pose;
    // The reviewed old behavior and the V2 station contract both use the
    // pickup pre-dock pose as the clear pose when no separate retreat pose is
    // configured. This is not a derived or guessed offset.
    output.retreat_clear_pose = mission.station_1.pre_dock_pose;
    output.transfer_target_height_m = vehicle.fork.transport_height_m;
    output.transfer_tolerance_m = vehicle.fork.transport_tolerance_m;
  } else if (mission_step == 1U && mode == TransferMode::kDropoff && station_id == 2U) {
    output.reviewed_alignment_pose = mission.station_2.pre_dock_pose;
    output.navigation_alignment_pose = output.reviewed_alignment_pose;
    if (mission.station_2.arrival_yaw_offset_rad.has_value()) {
      output.navigation_alignment_pose.yaw_rad = normalize_angle(
        output.reviewed_alignment_pose.yaw_rad +
        *mission.station_2.arrival_yaw_offset_rad);
    }
    output.nominal_dock_pose = mission.station_2.dock_pose;
    output.retreat_clear_pose = mission.station_2.retreat_clear_pose;
    output.transfer_target_height_m = vehicle.fork.pickup_and_dropoff_height_m;
    output.transfer_tolerance_m = vehicle.fork.pickup_dropoff_tolerance_m;
  } else if (mission_step == 3U && mode == TransferMode::kDropoff && station_id == 3U) {
    output.reviewed_alignment_pose = mission.station_3.pre_dock_pose;
    output.navigation_alignment_pose = output.reviewed_alignment_pose;
    if (mission.station_3.arrival_yaw_offset_rad.has_value()) {
      output.navigation_alignment_pose.yaw_rad = normalize_angle(
        output.reviewed_alignment_pose.yaw_rad +
        *mission.station_3.arrival_yaw_offset_rad);
    }
    output.nominal_dock_pose = mission.station_3.dock_pose;
    output.retreat_clear_pose = mission.station_3.retreat_clear_pose;
    output.transfer_target_height_m = vehicle.fork.pickup_and_dropoff_height_m;
    output.transfer_tolerance_m = vehicle.fork.pickup_dropoff_tolerance_m;
  } else {
    throw std::invalid_argument("station and transfer mode are outside the reviewed mission");
  }

  if (vehicle.geometry.nominal_insertion_depth_m >
    vehicle.geometry.insertion_length_m ||
    output.transfer_target_height_m < vehicle.fork.permitted_target_min_m ||
    output.transfer_target_height_m > vehicle.fork.permitted_target_max_m)
  {
    throw std::invalid_argument("docking geometry or fork target exceeds vehicle limits");
  }
  validate_profile(output);
  return output;
}

DockingTaskProfile make_docking_task_profile(
  const tjy_forklift_config::VehicleConfiguration & vehicle,
  const tjy_forklift_config::MissionConfiguration & mission,
  TransferMode mode,
  std::uint32_t station_id)
{
  if (mode == TransferMode::kPickup && station_id == 1U) {
    return make_docking_task_profile(vehicle, mission, 0U, mode, station_id);
  }
  if (mode == TransferMode::kDropoff && station_id == 2U) {
    return make_docking_task_profile(vehicle, mission, 1U, mode, station_id);
  }
  if (mode == TransferMode::kDropoff && station_id == 3U) {
    return make_docking_task_profile(vehicle, mission, 3U, mode, station_id);
  }
  throw std::invalid_argument("station and transfer mode are outside the reviewed mission");
}

tjy_forklift_interfaces::action::TransferLoad::Goal make_transfer_goal(
  const DockingTaskProfile & profile,
  std::uint64_t mission_epoch,
  std::uint64_t transfer_token,
  const tjy_forklift_config::VehicleConfiguration & vehicle,
  const tjy_forklift_config::MissionConfiguration & mission)
{
  validate_profile(profile);
  if (mission_epoch == 0U || transfer_token == 0U ||
    !matches_authoritative_config(profile, vehicle, mission))
  {
    throw std::invalid_argument("transfer goal is not backed by authoritative config");
  }
  using Goal = tjy_forklift_interfaces::action::TransferLoad::Goal;
  Goal output;
  output.mission_epoch = mission_epoch;
  output.transfer_token = transfer_token;
  output.mission_step = profile.mission_step;
  output.operation = profile.mode == TransferMode::kPickup ? Goal::PICK : Goal::DROP;
  output.station_id = profile.station_name;
  output.load_id = profile.load_id;
  output.target_height_m = profile.transfer_target_height_m;
  if (!transfer_goal_matches(
      {mission_epoch, transfer_token, profile.mode, profile.station_id, profile.mission_step},
      output, vehicle))
  {
    throw std::invalid_argument("transfer goal failed exact active-task binding");
  }
  return output;
}

tjy_forklift_interfaces::action::StationPivot::Goal make_station_pivot_goal(
  const DockingTaskProfile & profile,
  const DockingDecision & decision,
  const tjy_forklift_config::VehicleConfiguration & vehicle,
  const tjy_forklift_config::MissionConfiguration & mission)
{
  validate_profile(profile);
  if (decision.action != DockingAction::kStationPivot ||
    decision.mission_epoch == 0U || decision.action_token == 0U ||
    !matches_authoritative_config(profile, vehicle, mission))
  {
    throw std::invalid_argument("station-pivot goal does not match docking decision");
  }
  tjy_forklift_interfaces::action::StationPivot::Goal output;
  output.mission_epoch = decision.mission_epoch;
  output.action_token = decision.action_token;
  output.station_id = profile.station_name;
  output.pivot_axis_pose = pose_stamped(profile.frame_id, profile.navigation_alignment_pose);
  // Goal只描述map中的车身目标航向。控制器使用vehicle.yaml核准的±90°舵轮端点，
  // 再依据实时定位yaw闭环旋转实际所需角度；这里绝不把车身旋转量固定成90°。
  output.target_yaw_rad = profile.nominal_dock_pose.yaw_rad;
  if (!station_pivot_goal_matches(decision, output)) {
    throw std::invalid_argument("station-pivot goal failed exact supervisor binding");
  }
  return output;
}

tjy_forklift_interfaces::action::SetForkHeight::Goal make_fork_height_goal(
  const DockingTaskProfile & profile,
  const DockingDecision & decision,
  const tjy_forklift_config::VehicleConfiguration & vehicle,
  const tjy_forklift_config::MissionConfiguration & mission)
{
  validate_profile(profile);
  if (decision.action != DockingAction::kSetTransferHeight ||
    decision.mission_epoch == 0U || decision.action_token == 0U ||
    !matches_authoritative_config(profile, vehicle, mission))
  {
    throw std::invalid_argument("fork-height goal does not match docking decision");
  }
  tjy_forklift_interfaces::action::SetForkHeight::Goal output;
  output.mission_epoch = decision.mission_epoch;
  output.action_token = decision.action_token;
  output.target_height_m = profile.transfer_target_height_m;
  output.tolerance_m = profile.transfer_tolerance_m;
  if (!fork_height_goal_matches(decision, profile.mode, output, vehicle)) {
    throw std::invalid_argument("fork-height goal failed exact supervisor binding");
  }
  return output;
}

tjy_forklift_interfaces::action::PrecisionDock::Goal make_precision_goal(
  const DockingTaskProfile & profile,
  const DockingDecision & decision,
  const tjy_forklift_config::VehicleConfiguration & vehicle,
  const tjy_forklift_config::MissionConfiguration & mission)
{
  validate_profile(profile);
  if (decision.mission_epoch == 0U || decision.action_token == 0U ||
    !matches_authoritative_config(profile, vehicle, mission))
  {
    throw std::invalid_argument("precision goal is not backed by authoritative config");
  }

  using Goal = tjy_forklift_interfaces::action::PrecisionDock::Goal;
  Goal output;
  output.mission_epoch = decision.mission_epoch;
  output.action_token = decision.action_token;
  output.station_id = profile.station_name;
  if (decision.action == DockingAction::kPrecisionApproach) {
    output.maneuver = Goal::MANEUVER_APPROACH;
    output.target_pose = pose_stamped(profile.frame_id, profile.nominal_dock_pose);
  } else if (decision.action == DockingAction::kInsertForks) {
    output.maneuver = Goal::MANEUVER_INSERT;
    output.target_pose = pose_stamped(profile.frame_id, profile.nominal_dock_pose);
  } else if (decision.action == DockingAction::kWithdrawForks) {
    output.maneuver = Goal::MANEUVER_WITHDRAW;
    // Withdrawal returns to the reviewed pre-dock pose. A further
    // RetreatClear action owns the separate clear pose; no offset is invented
    // between these two YAML-backed targets.
    output.target_pose = pose_stamped(profile.frame_id, profile.reviewed_alignment_pose);
  } else {
    throw std::invalid_argument("docking decision is not a precision maneuver");
  }
  if (!precision_goal_matches(decision, output)) {
    throw std::invalid_argument("precision goal failed exact supervisor binding");
  }
  return output;
}

tjy_forklift_interfaces::action::RetreatClear::Goal make_retreat_clear_goal(
  const DockingTaskProfile & profile,
  const DockingDecision & decision,
  const tjy_forklift_config::VehicleConfiguration & vehicle,
  const tjy_forklift_config::MissionConfiguration & mission)
{
  validate_profile(profile);
  if (decision.action != DockingAction::kRetreatClear ||
    decision.mission_epoch == 0U || decision.action_token == 0U ||
    !matches_authoritative_config(profile, vehicle, mission))
  {
    throw std::invalid_argument("retreat goal does not match docking decision");
  }
  tjy_forklift_interfaces::action::RetreatClear::Goal output;
  output.mission_epoch = decision.mission_epoch;
  output.action_token = decision.action_token;
  output.station_id = profile.station_name;
  output.clear_pose = pose_stamped(profile.frame_id, profile.retreat_clear_pose);
  return output;
}

}  // namespace tjy_forklift_docking
