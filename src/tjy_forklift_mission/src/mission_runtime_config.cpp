#include "tjy_forklift_mission/mission_runtime_config.hpp"

#include <cmath>
#include <filesystem>
#include <stdexcept>
#include <vector>

namespace tjy_forklift_mission
{

std::vector<MissionStep> make_mission_plan(
  const tjy_forklift_config::MissionConfiguration & config)
{
  const std::vector<int> reviewed_cycle{4, 1, 2, 1, 3, 4};
  if (config.cycle != reviewed_cycle) {
    throw std::invalid_argument("mission cycle differs from the reviewed transport cycle");
  }

  // 配置中的首个4号位是业务路线的起点标记，不是新任务必须执行的动作。
  // 现场确认车辆空载并新建任务后，无论车辆当前是否位于4号位，首个
  // 可执行动作都是前往1号位取货；最终4号位仍必须实际导航到达并持续PARK。
  return {
    {1U, MissionOperation::kPickup},
    {2U, MissionOperation::kDropoff},
    {1U, MissionOperation::kPickup},
    {3U, MissionOperation::kDropoff},
    {4U, MissionOperation::kNavigate},
  };
}

MissionRuntimeConfig make_mission_runtime_config(
  const tjy_forklift_config::VehicleConfiguration & vehicle,
  const tjy_forklift_config::MissionConfiguration & mission)
{
  if (vehicle.base_frame.empty() ||
    vehicle.can.owner_ros.mission_load_state_topic.empty() ||
    mission.runtime.operator_confirmation_service.empty())
  {
    throw std::invalid_argument("mission runtime requires frame and ROS names");
  }
  const std::filesystem::path snapshot(mission.runtime.snapshot_path);
  if (!snapshot.is_absolute() || snapshot.filename().empty()) {
    throw std::invalid_argument("mission snapshot path must be an absolute file path");
  }
  if (!std::isfinite(vehicle.can.intent_timeout_s) ||
    vehicle.can.intent_timeout_s <= 0.0)
  {
    throw std::invalid_argument("mission load lease must be positive finite seconds");
  }
  const auto lease = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(vehicle.can.intent_timeout_s));
  const auto heartbeat = lease / 2;
  if (heartbeat <= std::chrono::nanoseconds::zero() || heartbeat >= lease) {
    throw std::invalid_argument("mission load heartbeat cannot satisfy owner lease");
  }
  if (vehicle.can.owner_ros.mission_load_state_topic ==
    mission.runtime.operator_confirmation_service)
  {
    throw std::invalid_argument("mission topic and operator service must be distinct");
  }
  return {
    vehicle.base_frame,
    vehicle.can.owner_ros.mission_load_state_topic,
    mission.runtime.operator_confirmation_service,
    mission.runtime.snapshot_path,
    heartbeat};
}

}  // namespace tjy_forklift_mission
