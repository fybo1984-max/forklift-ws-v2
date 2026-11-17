#ifndef TJY_FORKLIFT_MISSION__MISSION_RUNTIME_CONFIG_HPP_
#define TJY_FORKLIFT_MISSION__MISSION_RUNTIME_CONFIG_HPP_

#include <chrono>
#include <string>
#include <vector>

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_mission/mission_cycle.hpp"

namespace tjy_forklift_mission
{

struct MissionRuntimeConfig
{
  std::string base_frame;
  std::string load_state_topic;
  std::string operator_confirmation_service;
  std::string snapshot_path;
  std::chrono::nanoseconds load_heartbeat_period{};
};

// Converts the authoritative business cycle into executable operations. The
// leading station 4 is a route-origin marker, so a newly confirmed empty task
// starts at station 1 and retains station 4 only as the final PARK destination.
// The route is fixed policy, not a second operator-tuning surface.
std::vector<MissionStep> make_mission_plan(
  const tjy_forklift_config::MissionConfiguration & config);

// Joins vehicle and mission configuration without creating ROS endpoints or
// touching the snapshot. The heartbeat is half the sole owner's accepted load
// lease, so one delayed tick does not immediately weaken the safety context.
MissionRuntimeConfig make_mission_runtime_config(
  const tjy_forklift_config::VehicleConfiguration & vehicle,
  const tjy_forklift_config::MissionConfiguration & mission);

}  // namespace tjy_forklift_mission

#endif  // TJY_FORKLIFT_MISSION__MISSION_RUNTIME_CONFIG_HPP_
