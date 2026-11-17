#include "tjy_forklift_config/runtime_config.hpp"

#include <exception>
#include <iostream>
#include <string>

int main(int argc, char ** argv)
{
  if (argc != 3) {
    std::cerr << "usage: tjy_runtime_config_inspect VEHICLE_YAML MISSION_YAML\n";
    return 2;
  }
  try {
    const auto config = tjy_forklift_config::load_runtime_configuration(argv[1], argv[2]);
    std::cout << "configuration: valid\n"
              << "can.drive_lift: " << config.vehicle.can.drive_lift.interface << " @ "
              << config.vehicle.can.drive_lift.bitrate << " bit/s, period "
              << config.vehicle.can.drive_lift.group_period_s << " s\n"
              << "can.steering: " << config.vehicle.can.steering.interface << " @ "
              << config.vehicle.can.steering.bitrate << " bit/s, period "
              << config.vehicle.can.steering.group_period_s << " s\n"
              << "can.freshness: intent=" << config.vehicle.can.intent_timeout_s
              << " s, safety_gate=" << config.vehicle.can.safety_gate_timeout_s
              << " s, feedback=" << config.vehicle.can.feedback_timeout_s[0] << ","
              << config.vehicle.can.feedback_timeout_s[1] << ","
              << config.vehicle.can.feedback_timeout_s[2] << ","
              << config.vehicle.can.feedback_timeout_s[3] << " s, recovery="
              << config.vehicle.can.feedback_recovery_timeout_s << " s\n"
              << "steering.calibration: right=" << config.vehicle.steering.raw_right_90deg
              << ", zero=" << config.vehicle.steering.raw_zero
              << ", left=" << config.vehicle.steering.raw_left_90deg
              << ", counts/deg=" << config.vehicle.steering.raw_counts_per_degree << "\n"
              << "footprints: empty=" << config.vehicle.geometry.empty_footprint.size()
              << " points, loaded=" << config.vehicle.geometry.loaded_standard_pallet_footprint.size()
              << " points, self-filter margin=" << config.vehicle.geometry.self_filter_margin_m
              << " m\n"
              << "fork.heights: pickup/drop=" << config.vehicle.fork.pickup_and_dropoff_height_m
              << " m, transport=" << config.vehicle.fork.transport_height_m
              << " m, maximum=" << config.vehicle.fork.maximum_travel_m << " m\n"
              << "mission.cycle:";
    for (const int station : config.mission.cycle) {
      std::cout << ' ' << station;
    }
    std::cout << "\npickup.acceptance: lateral <= "
              << config.mission.acceptance.pickup_lateral_tolerance_m
              << " m, heading < " << config.mission.acceptance.pickup_heading_limit_rad
              << " rad\n"
              << "mission.recovery.feedback_gap: " << config.mission.recovery.feedback_gap << "\n"
              << "mission.hold: heartbeat="
              << (config.mission.failure_policy.parking_heartbeat_required_during_hold ?
                "required" : "disabled")
              << ", exits_process="
              << (config.mission.failure_policy.operational_hold_exits_process ? "true" : "false")
              << "\n"
              << "vehicle_output: not opened\n";
    return 0;
  } catch (const std::exception & error) {
    std::cerr << "configuration: invalid: " << error.what() << '\n';
    return 1;
  }
}
