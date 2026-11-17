#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <array>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <unistd.h>

#include "tjy_forklift_config/runtime_config.hpp"

namespace config = tjy_forklift_config;

namespace
{

std::string read(const char * path)
{
  std::ifstream stream(path);
  if (!stream) {
    throw std::runtime_error(std::string("cannot read fixture: ") + path);
  }
  std::ostringstream bytes;
  bytes << stream.rdbuf();
  return bytes.str();
}

std::string replace_once(std::string text, const std::string & from, const std::string & to)
{
  const auto offset = text.find(from);
  if (offset == std::string::npos) {
    throw std::runtime_error("fixture token missing: " + from);
  }
  text.replace(offset, from.size(), to);
  return text;
}

class TemporaryTextFile
{
public:
  explicit TemporaryTextFile(const std::string & text)
  {
    char path[] = "/tmp/tjy_runtime_config_XXXXXX";
    const int descriptor = ::mkstemp(path);
    if (descriptor < 0) {
      throw std::runtime_error("cannot create temporary config");
    }
    ::close(descriptor);
    path_ = path;
    std::ofstream stream(path_, std::ios::trunc);
    if (!stream || !(stream << text)) {
      std::remove(path_.c_str());
      throw std::runtime_error("cannot write temporary config");
    }
  }

  ~TemporaryTextFile()
  {
    std::remove(path_.c_str());
  }

  TemporaryTextFile(const TemporaryTextFile &) = delete;
  TemporaryTextFile & operator=(const TemporaryTextFile &) = delete;

  const std::string & path() const noexcept {return path_;}

private:
  std::string path_;
};

TEST(RuntimeConfig, ParsesAuthoritativeFilesIntoTypedValues)
{
  const auto runtime = config::load_runtime_configuration(
    TJY_VEHICLE_CONFIG_PATH, TJY_MISSION_CONFIG_PATH);
  EXPECT_EQ(runtime.vehicle.can.drive_lift.interface, "can_drive_lift");
  EXPECT_EQ(runtime.vehicle.can.steering.bitrate, 1000000U);
  EXPECT_EQ(runtime.vehicle.can.owner_lock_directory, "/run/lock");
  EXPECT_EQ(
    runtime.vehicle.can.interface_setup.usb_path,
    "platform-3610000.usb-usb-0:2.3:1.0");
  EXPECT_EQ(runtime.vehicle.can.interface_setup.steering.device_port, 0U);
  EXPECT_EQ(runtime.vehicle.can.interface_setup.drive_lift.device_port, 1U);
  EXPECT_DOUBLE_EQ(runtime.vehicle.can.interface_setup.steering.sample_point, 0.750);
  EXPECT_DOUBLE_EQ(runtime.vehicle.can.interface_setup.drive_lift.sample_point, 0.875);
  EXPECT_EQ(runtime.vehicle.can.interface_setup.restart_ms, 100U);
  EXPECT_EQ(runtime.vehicle.can.interface_setup.tx_queue_length, 10U);
  EXPECT_TRUE(runtime.vehicle.can.owner_runtime.enabled);
  EXPECT_FALSE(runtime.vehicle.can.owner_runtime.park_only_acceptance_enabled);
  EXPECT_FALSE(runtime.vehicle.can.owner_runtime.motion_acceptance_enabled);
  EXPECT_TRUE(runtime.vehicle.can.owner_runtime.field_acceptance_accepted);
  EXPECT_DOUBLE_EQ(runtime.mission.acceptance.motion_test_straight_distance_m, 0.10);
  EXPECT_DOUBLE_EQ(
    runtime.mission.acceptance.motion_test_pivot_body_yaw_rad,
    0.17453292519943295);
  EXPECT_EQ(
    runtime.vehicle.can.owner_runtime.authority_epoch_state_path,
    "/var/lib/tjy_forklift/authority_epoch.state");
  EXPECT_EQ(
    runtime.vehicle.can.owner_ros.control_authority_topic,
    "/forklift/hardware/control_authority");
  EXPECT_EQ(
    runtime.vehicle.can.owner_ros.hardware_feedback_topic,
    "/forklift/hardware/feedback");
  EXPECT_EQ(
    runtime.vehicle.can.owner_ros.docking_transfer_status_topic,
    "/forklift/hardware/docking_transfer_status");
  EXPECT_EQ(
    runtime.vehicle.can.owner_ros.parking_hold_request_topic,
    "/forklift/hardware/parking_hold_request");
  EXPECT_EQ(
    runtime.vehicle.can.owner_ros.lifecycle_change_state_service,
    "/forklift_can_owner/change_state");
  EXPECT_EQ(
    runtime.vehicle.can.owner_ros.mission_load_state_topic,
    "/forklift/mission/load_state");
  EXPECT_EQ(
    runtime.vehicle.can.owner_ros.safety_context_topic,
    "/forklift/safety/context");
  EXPECT_DOUBLE_EQ(runtime.vehicle.can.intent_timeout_s, 0.25);
  EXPECT_DOUBLE_EQ(runtime.vehicle.can.safety_gate_timeout_s, 0.25);
  EXPECT_DOUBLE_EQ(runtime.vehicle.can.feedback_timeout_s[1], 0.75);
  EXPECT_DOUBLE_EQ(runtime.vehicle.can.feedback_recovery_timeout_s, 5.0);
  EXPECT_DOUBLE_EQ(
    runtime.vehicle.can.traction_no_response.recovery_timeout_s, 3.0);
  EXPECT_DOUBLE_EQ(runtime.vehicle.can.traction_no_response.fault_timeout_s, 5.0);
  EXPECT_EQ(runtime.vehicle.motion.maximum_traction_demand, 3083);
  EXPECT_DOUBLE_EQ(runtime.vehicle.motion.maximum_steered_wheel_speed_mps,
    3083 * runtime.vehicle.motion.traction_feedback_speed_per_rpm_mps);
  EXPECT_DOUBLE_EQ(runtime.vehicle.motion.docking_pivot_yaw_rate_rad_s, 0.20);
  EXPECT_DOUBLE_EQ(runtime.vehicle.fork.feedback_valid_min_m, 0.090);
  EXPECT_DOUBLE_EQ(runtime.vehicle.fork.feedback_valid_max_m, 1.625888427040035);
  EXPECT_DOUBLE_EQ(runtime.vehicle.fork.permitted_target_min_m, 0.095721);
  EXPECT_DOUBLE_EQ(runtime.vehicle.fork.permitted_target_max_m, 0.200);
  EXPECT_EQ(runtime.vehicle.fork.lift_up_demand, 32);
  EXPECT_EQ(runtime.vehicle.fork.lift_down_demand, 32);
  EXPECT_DOUBLE_EQ(runtime.vehicle.fork.settle_stability_delta_m, 0.002);
  EXPECT_DOUBLE_EQ(runtime.vehicle.fork.motion_timeout_s, 30.0);
  EXPECT_EQ(runtime.vehicle.geometry.loaded_standard_pallet_footprint.size(), 4U);
  EXPECT_EQ(runtime.mission.cycle, std::vector<int>({4, 1, 2, 1, 3, 4}));
  EXPECT_EQ(
    runtime.mission.runtime.snapshot_path,
    "/home/jetson/forklift_ws_v2/runtime/mission_snapshot.yaml");
  EXPECT_EQ(
    runtime.mission.runtime.operator_confirmation_service,
    "/forklift/mission/confirm_step");
  EXPECT_TRUE(runtime.mission.bringup_runtime.enabled);
  EXPECT_TRUE(runtime.mission.bringup_runtime.authoritative_topology_accepted);
  EXPECT_TRUE(runtime.mission.bringup_runtime.diagnostics_field_acceptance_accepted);
  EXPECT_TRUE(runtime.mission.bringup_runtime.safety_field_acceptance_accepted);
  EXPECT_TRUE(runtime.mission.bringup_runtime.docking_field_acceptance_accepted);
  EXPECT_TRUE(runtime.mission.bringup_runtime.mission_field_acceptance_accepted);
  EXPECT_EQ(
    runtime.mission.bringup_runtime.readiness_topic,
    "/forklift/bringup/readiness");
  EXPECT_EQ(
    runtime.mission.bringup_runtime.live_test_envelope_topic,
    "/forklift/bringup/live_test_envelope");
  EXPECT_EQ(
    runtime.mission.bringup_runtime.status_topic,
    "/forklift/bringup/status");
  EXPECT_DOUBLE_EQ(runtime.mission.bringup_runtime.tick_period_s, 0.05);
  EXPECT_DOUBLE_EQ(runtime.mission.bringup_runtime.evidence_timeout_s, 0.75);
  EXPECT_EQ(
    runtime.mission.bringup_runtime.diagnostics_change_state_service,
    "/forklift_runtime_diagnostics/change_state");
  EXPECT_EQ(
    runtime.mission.bringup_runtime.navigation_change_state_service,
    "/forklift_navigation_runtime/change_state");
  EXPECT_TRUE(runtime.mission.docking_runtime.enabled);
  EXPECT_EQ(
    runtime.mission.docking_runtime.transfer_load_action,
    "/forklift/transfer_load");
  EXPECT_EQ(
    runtime.mission.docking_runtime.station_pivot_action,
    "/forklift/station_pivot");
  EXPECT_EQ(
    runtime.mission.docking_runtime.precision_dock_action,
    "/forklift/precision_dock");
  EXPECT_EQ(
    runtime.mission.docking_runtime.set_fork_height_action,
    "/forklift/set_fork_height");
  EXPECT_EQ(
    runtime.mission.docking_runtime.retreat_clear_action,
    "/forklift/retreat_clear");
  EXPECT_EQ(
    runtime.mission.docking_runtime.authority_lease_request_topic,
    "/forklift/mission/authority_lease_request");
  EXPECT_EQ(
    runtime.mission.docking_runtime.authority_lease_grant_topic,
    "/forklift/mission/authority_lease_grant");
  EXPECT_DOUBLE_EQ(
    runtime.mission.docking_runtime.precision_intent_publish_period_s, 0.05);
  EXPECT_DOUBLE_EQ(
    runtime.mission.docking_runtime.precision_longitudinal_tolerance_m, 0.02);
  EXPECT_DOUBLE_EQ(runtime.mission.docking_runtime.precision_longitudinal_gain, 0.50);
  EXPECT_DOUBLE_EQ(runtime.mission.docking_runtime.precision_action_timeout_s, 60.0);
  EXPECT_TRUE(runtime.mission.docking_runtime.insertion_evidence.enabled);
  EXPECT_DOUBLE_EQ(
    runtime.mission.docking_runtime.insertion_evidence.consistency_tolerance_m, 0.05);
  EXPECT_DOUBLE_EQ(
    runtime.mission.docking_runtime.insertion_evidence.reverse_tolerance_m, 0.02);
  EXPECT_DOUBLE_EQ(
    runtime.mission.docking_runtime.insertion_evidence.visual_handoff_depth_m, 0.30);
  EXPECT_DOUBLE_EQ(
    runtime.mission.docking_runtime.insertion_evidence.irreversible_depth_m, 0.10);
  EXPECT_EQ(runtime.mission.failure_policy.max_navigation_retries_per_step, 1U);
  EXPECT_DOUBLE_EQ(runtime.vehicle.motion.docking_correction_steering_limit_deg, 12.0);
  EXPECT_EQ(
    runtime.mission.localization.implementation,
    "cartographer_ros_2d_frozen_map");
  EXPECT_EQ(runtime.mission.localization.tracked_pose_topic, "/tracked_pose");
  EXPECT_DOUBLE_EQ(runtime.mission.localization.tracked_pose_timeout_s, 0.75);
  EXPECT_TRUE(runtime.mission.localization.field_acceptance_accepted);
  EXPECT_FALSE(runtime.mission.localization.cartographer.use_pose_extrapolator);
  EXPECT_TRUE(runtime.mission.localization.cartographer.publish_tracked_pose);
  EXPECT_DOUBLE_EQ(runtime.mission.localization.cartographer.min_z_m, -1.60);
  EXPECT_EQ(runtime.mission.localization.cartographer.optimize_every_n_nodes, 5U);
  EXPECT_DOUBLE_EQ(runtime.mission.localization.cartographer.global_sampling_ratio, 0.0);
  EXPECT_DOUBLE_EQ(
    runtime.mission.localization.cartographer.global_constraint_search_after_s, 1000000000.0);
  EXPECT_EQ(
    runtime.mission.mapping_2d.implementation,
    "cartographer_ros_2d_offline");
  EXPECT_EQ(runtime.mission.mapping_2d.candidate_output_directory, "maps/candidates");
  EXPECT_FALSE(runtime.mission.mapping_2d.use_bag_transforms);
  EXPECT_EQ(runtime.mission.navigation.motion_model, "REEDS_SHEPP");
  EXPECT_TRUE(runtime.mission.navigation.field_acceptance_accepted);
  EXPECT_EQ(
    runtime.mission.navigation.planner_plugin,
    "nav2_smac_planner/SmacPlannerHybrid");
  EXPECT_EQ(
    runtime.mission.navigation.runtime.controller_cmd_vel_topic,
    "/forklift/navigation/cmd_vel_raw");
  EXPECT_EQ(
    runtime.mission.navigation.runtime.cmd_vel_topic,
    "/forklift/navigation/cmd_vel");
  EXPECT_DOUBLE_EQ(runtime.mission.navigation.runtime.cmd_vel_timeout_s, 0.20);
  EXPECT_DOUBLE_EQ(runtime.mission.navigation.runtime.intent_publish_period_s, 0.05);
  EXPECT_TRUE(runtime.mission.navigation.near_field_costmap_sources.empty());
  EXPECT_EQ(
    runtime.mission.navigation.runtime.odometry_topic,
    "/forklift/navigation/odometry");
  EXPECT_EQ(
    runtime.mission.navigation.runtime.odometry_status_topic,
    "/forklift/navigation/odometry_status");
  EXPECT_EQ(
    runtime.mission.navigation.runtime.docking_alignment_behavior_tree_path,
    "/home/jetson/forklift_ws_v2/runtime/nav2_docking_alignment.xml");
  ASSERT_EQ(runtime.mission.navigation.recovery_behaviors.size(), 1U);
  EXPECT_EQ(runtime.mission.navigation.recovery_behaviors.front(), "wait");
  EXPECT_DOUBLE_EQ(
    runtime.mission.navigation.progress_checker.required_movement_radius_m, 0.10);
  EXPECT_DOUBLE_EQ(
    runtime.mission.navigation.progress_checker.movement_time_allowance_s, 20.0);
  EXPECT_DOUBLE_EQ(runtime.mission.navigation.nav2.controller_frequency_hz, 10.0);
  EXPECT_DOUBLE_EQ(runtime.mission.navigation.nav2.replan_frequency_hz, 1.0);
  EXPECT_DOUBLE_EQ(runtime.mission.navigation.nav2.local_costmap_size_m, 6.0);
  EXPECT_EQ(runtime.mission.navigation.nav2.angle_quantization_bins, 72U);
  EXPECT_EQ(runtime.mission.navigation.nav2.planner_downsampling_factor, 1U);
  EXPECT_DOUBLE_EQ(runtime.vehicle.motion.withdrawal_speed_max_mps, 0.15);
  EXPECT_DOUBLE_EQ(runtime.vehicle.motion.retreat_speed_max_mps, 0.15);
  EXPECT_DOUBLE_EQ(runtime.vehicle.motion.transfer_acceleration_mps2, 0.10);
  EXPECT_DOUBLE_EQ(
    runtime.mission.navigation.nav2.smoother_max_deceleration_mps2, -0.20);
  EXPECT_TRUE(runtime.mission.acceptance.pickup_heading_limit_exclusive);
  EXPECT_DOUBLE_EQ(
    runtime.mission.acceptance.pickup_arrival_axis_tolerance_m, 0.01);
  EXPECT_DOUBLE_EQ(
    runtime.mission.acceptance.pickup_initial_pivot_axis_admission_m, 0.14);
  EXPECT_DOUBLE_EQ(
    runtime.mission.acceptance.pickup_correction_max_lateral_error_m, 0.15);
  EXPECT_DOUBLE_EQ(
    runtime.mission.acceptance.pickup_correction_max_heading_error_rad,
    0.20943951023931953);
  EXPECT_DOUBLE_EQ(
    runtime.mission.acceptance.pickup_correction_curve_max_lateral_error_m, 0.10);
  EXPECT_DOUBLE_EQ(
    runtime.mission.acceptance.pickup_correction_recenter_heading_rad,
    0.17453292519943295);
  EXPECT_DOUBLE_EQ(
    runtime.mission.acceptance.pickup_correction_recenter_min_distance_m, 0.50);
  EXPECT_DOUBLE_EQ(runtime.mission.acceptance.pickup_correction_max_distance_m, 1.95);
  EXPECT_DOUBLE_EQ(
    runtime.mission.acceptance.pickup_correction_recovery_min_distance_m, 0.85);
  EXPECT_DOUBLE_EQ(
    runtime.mission.acceptance.pickup_correction_recovery_max_distance_m, 1.55);
  EXPECT_DOUBLE_EQ(
    runtime.mission.acceptance.pickup_correction_straight_tail_distance_m, 0.30);
  EXPECT_DOUBLE_EQ(
    runtime.mission.acceptance.pickup_correction_curve_target_offset_m, 0.26);
}

TEST(RuntimeConfig, RejectsUnknownAndMissingVehicleFields)
{
  const auto baseline = read(TJY_VEHICLE_CONFIG_PATH);
  const auto unknown = replace_once(baseline, "  topology: dual_direct",
    "  topology: dual_direct\n  typo: true");
  EXPECT_THROW(config::parse_vehicle_configuration_text(unknown), std::invalid_argument);
  const auto missing = replace_once(baseline, "    interface: can_drive_lift\n", "");
  EXPECT_THROW(config::parse_vehicle_configuration_text(missing), std::invalid_argument);
}

TEST(RuntimeConfig, RejectsNonFiniteAndContradictoryVehicleValues)
{
  const auto baseline = read(TJY_VEHICLE_CONFIG_PATH);
  const auto nonfinite = replace_once(baseline, "effective_wheelbase_m: 0.875911",
    "effective_wheelbase_m: .nan");
  EXPECT_THROW(config::parse_vehicle_configuration_text(nonfinite), std::invalid_argument);
  const auto duplicate_bus = replace_once(baseline, "interface: can_steering",
    "interface: can_drive_lift");
  EXPECT_THROW(config::parse_vehicle_configuration_text(duplicate_bus), std::invalid_argument);
  const auto unsafe_policy = replace_once(baseline, "sole_writer_required: true",
    "sole_writer_required: false");
  EXPECT_THROW(config::parse_vehicle_configuration_text(unsafe_policy), std::invalid_argument);
  const auto split_lock_domain = replace_once(
    baseline, "owner_lock_directory: /run/lock",
    "owner_lock_directory: /tmp/second-owner");
  EXPECT_THROW(
    config::parse_vehicle_configuration_text(split_lock_domain),
    std::invalid_argument);
  const auto swapped_pcan_role = replace_once(
    baseline, "steering: {device_port: 0", "steering: {device_port: 1");
  EXPECT_THROW(
    config::parse_vehicle_configuration_text(swapped_pcan_role),
    std::invalid_argument);
  const auto relative_epoch_state = replace_once(
    baseline, "/var/lib/tjy_forklift/authority_epoch.state",
    "runtime/authority_epoch.state");
  EXPECT_THROW(
    config::parse_vehicle_configuration_text(relative_epoch_state),
    std::invalid_argument);
  const auto owner_without_acceptance = replace_once(
    baseline, "    field_acceptance_accepted: true",
    "    field_acceptance_accepted: false");
  EXPECT_THROW(
    config::parse_vehicle_configuration_text(owner_without_acceptance),
    std::invalid_argument);
  auto conflicting_owner_modes = replace_once(
    baseline, "    park_only_acceptance_enabled: false",
    "    park_only_acceptance_enabled: true");
  conflicting_owner_modes = replace_once(
    conflicting_owner_modes, "    motion_acceptance_enabled: false",
    "    motion_acceptance_enabled: true");
  EXPECT_THROW(
    config::parse_vehicle_configuration_text(conflicting_owner_modes),
    std::invalid_argument);
  const auto relative_owner_topic = replace_once(
    baseline, "/forklift/hardware/vehicle_intent", "forklift/hardware/vehicle_intent");
  EXPECT_THROW(
    config::parse_vehicle_configuration_text(relative_owner_topic),
    std::invalid_argument);
  const auto duplicate_owner_topic = replace_once(
    baseline, "/forklift/hardware/feedback", "/forklift/safety/gate");
  EXPECT_THROW(
    config::parse_vehicle_configuration_text(duplicate_owner_topic),
    std::invalid_argument);
  const auto relative_hold_topic = replace_once(
    baseline, "/forklift/hardware/parking_hold_request",
    "forklift/hardware/parking_hold_request");
  EXPECT_THROW(
    config::parse_vehicle_configuration_text(relative_hold_topic),
    std::invalid_argument);
  const auto duplicate_owner_service = replace_once(
    baseline, "/forklift_can_owner/change_state", "/forklift/safety/gate");
  EXPECT_THROW(
    config::parse_vehicle_configuration_text(duplicate_owner_service),
    std::invalid_argument);
  const auto missing_feedback = replace_once(baseline,
    "required_feedback: [traction, steering, fork_height, controller_fault]",
    "required_feedback: [traction, steering, controller_fault]");
  EXPECT_THROW(config::parse_vehicle_configuration_text(missing_feedback), std::invalid_argument);
  const auto missing_recovery_timeout = replace_once(
    baseline, "  feedback_recovery_timeout_s: 5.0\n", "");
  EXPECT_THROW(
    config::parse_vehicle_configuration_text(missing_recovery_timeout),
    std::invalid_argument);
  const auto nonfinite_recovery_timeout = replace_once(
    baseline, "feedback_recovery_timeout_s: 5.0",
    "feedback_recovery_timeout_s: .nan");
  EXPECT_THROW(
    config::parse_vehicle_configuration_text(nonfinite_recovery_timeout),
    std::invalid_argument);
  const auto zero_recovery_timeout = replace_once(
    baseline, "feedback_recovery_timeout_s: 5.0",
    "feedback_recovery_timeout_s: 0.0");
  EXPECT_THROW(
    config::parse_vehicle_configuration_text(zero_recovery_timeout),
    std::invalid_argument);
  const auto recovery_shorter_than_feedback_lease = replace_once(
    baseline, "feedback_recovery_timeout_s: 5.0",
    "feedback_recovery_timeout_s: 0.75");
  EXPECT_THROW(
    config::parse_vehicle_configuration_text(recovery_shorter_than_feedback_lease),
    std::invalid_argument);
  const auto invalid_demand_range = replace_once(
    baseline, "max_traction_demand: 3083", "max_traction_demand: 199");
  EXPECT_THROW(
    config::parse_vehicle_configuration_text(invalid_demand_range),
    std::invalid_argument);
}

TEST(RuntimeConfig, ValidatesTractionNoResponseRecovery)
{
  const auto baseline = read(TJY_VEHICLE_CONFIG_PATH);
  const auto parsed = config::parse_vehicle_configuration_text(baseline);
  EXPECT_DOUBLE_EQ(parsed.can.traction_no_response.minimum_motion_feedback_rpm, 10.0);
  EXPECT_DOUBLE_EQ(parsed.can.traction_no_response.motion_confirmation_s, 0.20);
  for (const double threshold : {0.0, 1.0, 200.0}) {
    auto invalid_threshold = YAML::Load(baseline);
    invalid_threshold["can"]["traction_no_response"]["minimum_motion_feedback_rpm"] = threshold;
    EXPECT_THROW(config::parse_vehicle_configuration_text(YAML::Dump(invalid_threshold)),
      std::invalid_argument);
  }
  EXPECT_DOUBLE_EQ(parsed.can.traction_no_response.recovery_timeout_s, 3.0);
  EXPECT_DOUBLE_EQ(parsed.can.traction_no_response.fault_timeout_s, 5.0);

  // Remove the mapping structurally: comments may change without changing the
  // contract. A prose-exact fixture used to fail before exercising the parser.
  auto missing_no_response = YAML::Load(baseline);
  missing_no_response["can"].remove("traction_no_response");
  EXPECT_THROW(
    config::parse_vehicle_configuration_text(YAML::Dump(missing_no_response)),
    std::invalid_argument);
  const auto invalid_no_response = replace_once(
    baseline, "fault_timeout_s: 5.0", "fault_timeout_s: 3.0");
  EXPECT_THROW(
    config::parse_vehicle_configuration_text(invalid_no_response),
    std::invalid_argument);
}

TEST(RuntimeConfig, RejectsUnverifiedForkControlExpansion)
{
  const auto baseline = read(TJY_VEHICLE_CONFIG_PATH);
  const auto expanded_target = replace_once(
    baseline, "permitted_target_max_m: 0.200", "permitted_target_max_m: 1.600");
  EXPECT_THROW(
    config::parse_vehicle_configuration_text(expanded_target),
    std::invalid_argument);

  const auto excessive_step = replace_once(
    baseline, "settle_stability_delta_m: 0.002", "settle_stability_delta_m: 0.004");
  EXPECT_THROW(
    config::parse_vehicle_configuration_text(excessive_step),
    std::invalid_argument);

  const auto zero_demand = replace_once(
    baseline, "lift_down_demand: 32", "lift_down_demand: 0");
  EXPECT_THROW(
    config::parse_vehicle_configuration_text(zero_demand),
    std::invalid_argument);

  const auto invalid_settle = replace_once(
    baseline, "settle_upper_tolerance_m: 0.010", "settle_upper_tolerance_m: 0.001");
  EXPECT_THROW(
    config::parse_vehicle_configuration_text(invalid_settle),
    std::invalid_argument);
}

TEST(RuntimeConfig, RejectsUnknownAndNonFiniteMissionFields)
{
  const auto baseline = read(TJY_MISSION_CONFIG_PATH);
  const auto unknown = replace_once(baseline, "  stable_observations: 5",
    "  stable_observations: 5\n  typo: 1");
  EXPECT_THROW(config::parse_mission_configuration_text(unknown), std::invalid_argument);
  const auto nonfinite = replace_once(baseline, "x: 0.340592106", "x: .inf");
  EXPECT_THROW(config::parse_mission_configuration_text(nonfinite), std::invalid_argument);
  const auto relative_snapshot = replace_once(
    baseline,
    "/home/jetson/forklift_ws_v2/runtime/mission_snapshot.yaml",
    "runtime/mission_snapshot.yaml");
  EXPECT_THROW(
    config::parse_mission_configuration_text(relative_snapshot),
    std::invalid_argument);
  const auto invalid_service = replace_once(
    baseline, "/forklift/mission/confirm_step", "forklift/mission/confirm_step");
  EXPECT_THROW(
    config::parse_mission_configuration_text(invalid_service),
    std::invalid_argument);
  const auto duplicate_action = replace_once(
    baseline, "/forklift/retreat_clear", "/forklift/precision_dock");
  EXPECT_THROW(
    config::parse_mission_configuration_text(duplicate_action),
    std::invalid_argument);
  const auto duplicate_pivot_action = replace_once(
    baseline, "/forklift/station_pivot", "/forklift/precision_dock");
  EXPECT_THROW(
    config::parse_mission_configuration_text(duplicate_pivot_action),
    std::invalid_argument);
  const auto relative_pivot_action = replace_once(
    baseline, "/forklift/station_pivot", "forklift/station_pivot");
  EXPECT_THROW(
    config::parse_mission_configuration_text(relative_pivot_action),
    std::invalid_argument);
  const auto relative_authority_request = replace_once(
    baseline, "/forklift/mission/authority_lease_request",
    "forklift/mission/authority_lease_request");
  EXPECT_THROW(
    config::parse_mission_configuration_text(relative_authority_request),
    std::invalid_argument);
  const auto duplicate_authority_endpoint = replace_once(
    baseline, "/forklift/mission/authority_lease_grant",
    "/forklift/mission/authority_lease_request");
  EXPECT_THROW(
    config::parse_mission_configuration_text(duplicate_authority_endpoint),
    std::invalid_argument);
}

TEST(RuntimeConfig, RejectsAuthorityEndpointCollisionsAcrossRuntimeOwners)
{
  const auto baseline = read(TJY_MISSION_CONFIG_PATH);
  const TemporaryTextFile owner_collision(replace_once(
      baseline, "/forklift/mission/authority_lease_request",
      "/forklift/hardware/control_authority"));
  EXPECT_THROW(
    config::load_runtime_configuration(TJY_VEHICLE_CONFIG_PATH, owner_collision.path()),
    std::invalid_argument);

  const TemporaryTextFile navigation_collision(replace_once(
      baseline, "/forklift/mission/authority_lease_grant",
      "/forklift/navigation/cmd_vel"));
  EXPECT_THROW(
    config::load_runtime_configuration(TJY_VEHICLE_CONFIG_PATH, navigation_collision.path()),
    std::invalid_argument);

  const TemporaryTextFile pivot_owner_collision(replace_once(
      baseline, "/forklift/station_pivot", "/forklift/hardware/feedback"));
  EXPECT_THROW(
    config::load_runtime_configuration(TJY_VEHICLE_CONFIG_PATH, pivot_owner_collision.path()),
    std::invalid_argument);
}

TEST(RuntimeConfig, RejectsUnsafeBringupRuntimeTopologyAndTiming)
{
  const auto baseline = read(TJY_MISSION_CONFIG_PATH);
  const auto relative_service = replace_once(
    baseline, "/forklift_navigation_runtime/change_state",
    "forklift_navigation_runtime/change_state");
  EXPECT_THROW(
    config::parse_mission_configuration_text(relative_service),
    std::invalid_argument);

  const auto duplicate_service = replace_once(
    baseline, "/forklift_docking_module/change_state",
    "/forklift_navigation_runtime/change_state");
  EXPECT_THROW(
    config::parse_mission_configuration_text(duplicate_service),
    std::invalid_argument);

  const auto wrong_service_kind = replace_once(
    baseline, "/forklift_mission/change_state", "/forklift_mission/get_state");
  EXPECT_THROW(
    config::parse_mission_configuration_text(wrong_service_kind),
    std::invalid_argument);

  const auto zero_tick = replace_once(
    baseline, "tick_period_s: 0.05", "tick_period_s: 0.0");
  EXPECT_THROW(
    config::parse_mission_configuration_text(zero_tick),
    std::invalid_argument);

  const auto evidence_shorter_than_tick = replace_once(
    baseline, "evidence_timeout_s: 0.75", "evidence_timeout_s: 0.04");
  EXPECT_THROW(
    config::parse_mission_configuration_text(evidence_shorter_than_tick),
    std::invalid_argument);
}

TEST(RuntimeConfig, RejectsChangedCycleAndUnsafeFailurePolicy)
{
  const auto baseline = read(TJY_MISSION_CONFIG_PATH);
  const auto changed_cycle = replace_once(baseline, "cycle: [4, 1, 2, 1, 3, 4]",
    "cycle: [4, 1, 3, 4]");
  EXPECT_THROW(config::parse_mission_configuration_text(changed_cycle), std::invalid_argument);
  const auto exits_on_hold = replace_once(baseline, "operational_hold_exits_process: false",
    "operational_hold_exits_process: true");
  EXPECT_THROW(config::parse_mission_configuration_text(exits_on_hold), std::invalid_argument);
  const auto repeated_navigation_retry = replace_once(
    baseline, "max_navigation_retries_per_step: 1",
    "max_navigation_retries_per_step: 2");
  EXPECT_THROW(
    config::parse_mission_configuration_text(repeated_navigation_retry),
    std::invalid_argument);
}

TEST(RuntimeConfig, RejectsUnrealLocalizationSourceOrHiddenFallbacks)
{
  const auto baseline = read(TJY_MISSION_CONFIG_PATH);
  const auto extrapolated = replace_once(
    baseline, "use_pose_extrapolator: false", "use_pose_extrapolator: true");
  EXPECT_THROW(
    config::parse_mission_configuration_text(extrapolated),
    std::invalid_argument);

  const auto no_tracked_pose = replace_once(
    baseline, "publish_tracked_pose: true", "publish_tracked_pose: false");
  EXPECT_THROW(
    config::parse_mission_configuration_text(no_tracked_pose),
    std::invalid_argument);

  const auto inverted_z_gate = replace_once(baseline, "min_z_m: -1.60", "min_z_m: 2.10");
  EXPECT_THROW(
    config::parse_mission_configuration_text(inverted_z_gate),
    std::invalid_argument);

  const auto duplicate_topic = replace_once(
    baseline, "quality_topic: /forklift/localization/quality", "quality_topic: /tracked_pose");
  EXPECT_THROW(
    config::parse_mission_configuration_text(duplicate_topic),
    std::invalid_argument);
}

TEST(RuntimeConfig, RejectsUnsafeNavigationArchitectureExpansion)
{
  const auto baseline = read(TJY_MISSION_CONFIG_PATH);
  const auto wrong_model = replace_once(
    baseline, "motion_model: REEDS_SHEPP", "motion_model: DUBIN");
  EXPECT_THROW(
    config::parse_mission_configuration_text(wrong_model),
    std::invalid_argument);

  const auto olei_costmap = replace_once(
    baseline, "near_field_costmap_sources: []",
    "near_field_costmap_sources: [/forklift/olei/front_left/scan]");
  EXPECT_THROW(
    config::parse_mission_configuration_text(olei_costmap),
    std::invalid_argument);

  const auto automatic_backup = replace_once(
    baseline, "recovery_behaviors: [wait]", "recovery_behaviors: [wait, backup]");
  EXPECT_THROW(
    config::parse_mission_configuration_text(automatic_backup),
    std::invalid_argument);

  const auto duplicate_cmd_vel = replace_once(
    baseline, "/forklift/navigation/cmd_vel_raw", "/forklift/navigation/cmd_vel");
  EXPECT_THROW(
    config::parse_mission_configuration_text(duplicate_cmd_vel),
    std::invalid_argument);

  const auto invalid_reversing_penalty = replace_once(
    baseline, "reverse_penalty: 1.0", "reverse_penalty: 0.9");
  EXPECT_THROW(
    config::parse_mission_configuration_text(invalid_reversing_penalty),
    std::invalid_argument);
}

TEST(RuntimeConfig, KeepsDockPoseDerivedPalletKeepoutConsistent)
{
  const auto baseline = read(TJY_MISSION_CONFIG_PATH);
  const auto runtime = config::load_runtime_configuration(
    TJY_VEHICLE_CONFIG_PATH, TJY_MISSION_CONFIG_PATH);
  const auto & parsed = runtime.mission;
  EXPECT_EQ(parsed.navigation.map_topic, "/map");
  EXPECT_TRUE(parsed.navigation.keepout.enabled);
  ASSERT_EQ(parsed.navigation.keepout.station_1_polygon.size(), 4U);
  ASSERT_EQ(parsed.navigation.keepout.station_2_polygon.size(), 4U);
  ASSERT_EQ(parsed.navigation.keepout.station_3_polygon.size(), 4U);
  EXPECT_DOUBLE_EQ(parsed.navigation.keepout.state_timeout_s, 0.50);
  EXPECT_EQ(
    parsed.navigation.keepout.global_costmap_topic,
    "/global_costmap/costmap_raw");
  EXPECT_DOUBLE_EQ(parsed.navigation.keepout.global_costmap_timeout_s, 12.0);
  EXPECT_EQ(parsed.navigation.keepout.dds_transport, "udp");

  const auto expect_derived = [&runtime](
      const config::Pose2d & dock,
      const std::vector<config::MapPoint> & polygon)
    {
      const auto expected = config::derive_pallet_keepout_polygon(
        runtime.vehicle.geometry, dock);
      ASSERT_EQ(polygon.size(), expected.size());
      for (std::size_t index = 0U; index < expected.size(); ++index) {
        EXPECT_NEAR(polygon[index].x_m, expected[index].x_m, 1e-12);
        EXPECT_NEAR(polygon[index].y_m, expected[index].y_m, 1e-12);
      }
    };
  expect_derived(parsed.station_1.dock_pose, parsed.navigation.keepout.station_1_polygon);
  expect_derived(parsed.station_2.dock_pose, parsed.navigation.keepout.station_2_polygon);
  expect_derived(parsed.station_3.dock_pose, parsed.navigation.keepout.station_3_polygon);

  const auto enabled_without_geometry = replace_once(
    baseline,
    "    station_1_polygon: [[3.384970, 9.001153], [3.303582, 7.803916], [2.305885, 7.871740], [2.387273, 9.068976]]",
    "    station_1_polygon: null");
  EXPECT_THROW(
    config::parse_mission_configuration_text(enabled_without_geometry),
    std::invalid_argument);

  const auto geometry_while_disabled = replace_once(
    baseline, "    enabled: true\n    state_topic: /forklift/mission/keepout_state",
    "    enabled: false\n    state_topic: /forklift/mission/keepout_state");
  EXPECT_THROW(
    config::parse_mission_configuration_text(geometry_while_disabled),
    std::invalid_argument);

  const auto changed_dock = replace_once(
    baseline,
    "dock_pose: {x: 5.873400, y: 3.911778, yaw: -1.618256}",
    "dock_pose: {x: 5.973400, y: 3.911778, yaw: -1.618256}");
  const TemporaryTextFile changed_mission(changed_dock);
  EXPECT_THROW(
    config::load_runtime_configuration(
      TJY_VEHICLE_CONFIG_PATH, changed_mission.path()),
    std::invalid_argument);

  const auto changed_fork_tip = replace_once(
    read(TJY_VEHICLE_CONFIG_PATH), "fork_tip_x_m: -0.455", "fork_tip_x_m: -0.450");
  const TemporaryTextFile changed_vehicle(changed_fork_tip);
  EXPECT_THROW(
    config::load_runtime_configuration(
      changed_vehicle.path(), TJY_MISSION_CONFIG_PATH),
    std::invalid_argument);
}

TEST(RuntimeConfig, ParkingHandoffKeepsTheLegacyBoundAndSeparateTree)
{
  const auto baseline = read(TJY_MISSION_CONFIG_PATH);
  const auto parsed = config::parse_mission_configuration_text(baseline);
  EXPECT_DOUBLE_EQ(parsed.navigation.nav2.parking_handoff_xy_tolerance_m, 0.30);
  EXPECT_DOUBLE_EQ(parsed.acceptance.station4_max_approach_distance_m, 1.50);
  EXPECT_EQ(parsed.acceptance.station4_max_alignment_corrections, 1U);
  EXPECT_NE(parsed.navigation.runtime.parking_handoff_behavior_tree_path,
    parsed.navigation.runtime.docking_alignment_behavior_tree_path);
  for (const auto & changed : {
    replace_once(baseline, "parking_handoff_xy_tolerance_m: 0.30", "parking_handoff_xy_tolerance_m: 0.31"),
    replace_once(baseline, "max_approach_distance_m: 1.50", "max_approach_distance_m: 1.51"),
    replace_once(baseline, "max_alignment_corrections: 1", "max_alignment_corrections: 2")})
  {
    EXPECT_THROW(config::parse_mission_configuration_text(changed), std::invalid_argument);
  }
}

TEST(RuntimeConfig, UsesReviewedStationTwoAndThreeArrivalHeadings)
{
  const auto baseline = read(TJY_MISSION_CONFIG_PATH);
  const auto parsed = config::parse_mission_configuration_text(baseline);
  ASSERT_TRUE(parsed.station_2.arrival_yaw_offset_rad.has_value());
  ASSERT_TRUE(parsed.station_3.arrival_yaw_offset_rad.has_value());
  EXPECT_DOUBLE_EQ(*parsed.station_2.arrival_yaw_offset_rad, 1.5707963267948966);
  EXPECT_DOUBLE_EQ(*parsed.station_3.arrival_yaw_offset_rad, 1.5707963267948966);

  const auto not_a_quarter_turn = replace_once(
    baseline, "    arrival_yaw_offset_rad: 1.5707963267948966",
    "    arrival_yaw_offset_rad: 0.1");
  EXPECT_THROW(
    config::parse_mission_configuration_text(not_a_quarter_turn),
    std::invalid_argument);
}

TEST(RuntimeConfig, UsesAcceptedStationOnePivotAxisFromLegacyCycle)
{
  const auto baseline = read(TJY_MISSION_CONFIG_PATH);
  const auto parsed = config::parse_mission_configuration_text(baseline);
  EXPECT_DOUBLE_EQ(parsed.station_1.pivot_axis_pose.x_m, 0.407798346);
  EXPECT_DOUBLE_EQ(parsed.station_1.pivot_axis_pose.y_m, 8.602156452);
  EXPECT_DOUBLE_EQ(parsed.station_1.pivot_axis_pose.yaw_rad, -1.638671980);
  EXPECT_GT(parsed.station_1.first_arrival_yaw_offset_rad, 0.0);
  EXPECT_LT(parsed.station_1.return_arrival_yaw_offset_rad, 0.0);

  const auto wrong_yaw = replace_once(
    baseline,
    "pivot_axis_pose: {x: 0.407798346, y: 8.602156452, yaw: -1.638671980}",
    "pivot_axis_pose: {x: 0.407798346, y: 8.602156452, yaw: 1.638671980}");
  EXPECT_THROW(
    config::parse_mission_configuration_text(wrong_yaw),
    std::invalid_argument);
}

TEST(RuntimeConfig, RejectsMappingSourceOrPromotionExpansion)
{
  const auto baseline = read(TJY_MISSION_CONFIG_PATH);
  const auto bag_transforms = replace_once(
    baseline, "use_bag_transforms: false", "use_bag_transforms: true");
  EXPECT_THROW(
    config::parse_mission_configuration_text(bag_transforms),
    std::invalid_argument);

  const auto direct_active_output = replace_once(
    baseline, "candidate_output_directory: maps/candidates",
    "candidate_output_directory: maps/active");
  EXPECT_THROW(
    config::parse_mission_configuration_text(direct_active_output),
    std::invalid_argument);

  const auto skipped_review = replace_once(
    baseline, "manifest_hash_review_then_mission_switch", "direct_mission_switch");
  EXPECT_THROW(
    config::parse_mission_configuration_text(skipped_review),
    std::invalid_argument);
}

TEST(RuntimeConfig, RejectsWeakenedPickupAcceptanceAndRecovery)
{
  const auto baseline = read(TJY_MISSION_CONFIG_PATH);
  const auto loose_lateral = replace_once(baseline, "lateral_tolerance_m: 0.03",
    "lateral_tolerance_m: 0.04");
  EXPECT_THROW(config::parse_mission_configuration_text(loose_lateral), std::invalid_argument);
  const auto blind_retry = replace_once(baseline,
    "safe_hold_and_require_physical_review", "blind_retry");
  EXPECT_THROW(config::parse_mission_configuration_text(blind_retry), std::invalid_argument);
}

}  // namespace

TEST(RuntimeConfig, StationaryConfirmationMustBeExplicitPositiveFiniteSeconds)
{
  const auto baseline = read(TJY_VEHICLE_CONFIG_PATH);
  EXPECT_DOUBLE_EQ(config::parse_vehicle_configuration_text(baseline).motion.stationary_confirmation_s, 0.5);
  for (const auto * invalid : {"0", "-0.5", ".nan", ".inf"}) {
    EXPECT_THROW(config::parse_vehicle_configuration_text(replace_once(
        baseline, "stationary_confirmation_s: 0.50",
        std::string("stationary_confirmation_s: ") + invalid)), std::invalid_argument);
  }
  EXPECT_THROW(config::parse_vehicle_configuration_text(replace_once(
      baseline, "  stationary_confirmation_s: 0.50\n", "")), std::invalid_argument);
}

TEST(RuntimeConfig, SmacSearchBiasHasPositiveTraversalCostAndAllowsUnbiasedSearch)
{
  const auto baseline = read(TJY_MISSION_CONFIG_PATH);
  for (const auto value : {"-0.1", "1.0"}) {
    EXPECT_THROW(config::parse_mission_configuration_text(replace_once(
      baseline, "retrospective_penalty: 0.20", std::string("retrospective_penalty: ") + value)),
      std::invalid_argument);
  }
  const auto unbiased = config::parse_mission_configuration_text(replace_once(
    baseline, "retrospective_penalty: 0.20", "retrospective_penalty: 0.0"));
  EXPECT_DOUBLE_EQ(unbiased.navigation.nav2.retrospective_penalty, 0.0);
}

TEST(RuntimeConfig, KeepoutUsesTheValidatedUdpTransport)
{
  const auto baseline = read(TJY_MISSION_CONFIG_PATH);
  EXPECT_THROW(config::parse_mission_configuration_text(replace_once(
      baseline, "dds_transport: udp", "dds_transport: shared_memory")),
    std::invalid_argument);
}

TEST(RuntimeConfig, RejectsInvalidWithdrawalLimitsAndPlannerResolution)
{
  const auto vehicle = read(TJY_VEHICLE_CONFIG_PATH);
  for (const auto & replacement : {"withdrawal_speed_max_mps: .nan",
      "withdrawal_speed_max_mps: 0.01", "withdrawal_speed_max_mps: 0.5"})
  {
    EXPECT_THROW(config::parse_vehicle_configuration_text(replace_once(
      vehicle, "withdrawal_speed_max_mps: 0.15", replacement)), std::invalid_argument);
  }
  EXPECT_THROW(config::parse_vehicle_configuration_text(replace_once(
    vehicle, "transfer_acceleration_mps2: 0.10", "transfer_acceleration_mps2: 0")),
    std::invalid_argument);
  EXPECT_THROW(config::parse_vehicle_configuration_text(replace_once(
    vehicle, "retreat_speed_max_mps: 0.15", "retreat_speed_max_mps: 0.5")),
    std::invalid_argument);
  const auto mission = read(TJY_MISSION_CONFIG_PATH);
  for (const auto & replacement : {"planner_downsampling_factor: 0",
      "planner_downsampling_factor: 3", "planner_downsampling_factor: 1.5"})
  {
    EXPECT_THROW(config::parse_mission_configuration_text(replace_once(
      mission, "planner_downsampling_factor: 1", replacement)), std::invalid_argument);
  }
}

TEST(RuntimeConfig, RejectsSpeedsBelowTheEncodableTractionMinimum)
{
  const auto vehicle = read(TJY_VEHICLE_CONFIG_PATH);
  EXPECT_THROW(config::parse_vehicle_configuration_text(replace_once(
    vehicle, "precision_speed_min_mps: 0.03", "precision_speed_min_mps: 0.01")),
    std::invalid_argument);
  EXPECT_THROW(config::parse_vehicle_configuration_text(replace_once(
    vehicle, "docking_pivot_yaw_rate_rad_s: 0.20", "docking_pivot_yaw_rate_rad_s: 0.01")),
    std::invalid_argument);
}

TEST(RuntimeConfig, IndependentInsertionSpeedPreservesLegacyCrawlAndRejectsInvalidPeaks)
{
  const auto vehicle = read(TJY_VEHICLE_CONFIG_PATH);
  EXPECT_DOUBLE_EQ(config::parse_vehicle_configuration_text(vehicle).motion.insertion_speed_max_mps, 0.10);
  const auto legacy = replace_once(vehicle, "  insertion_speed_max_mps: 0.10\n", "");
  const auto parsed = config::parse_vehicle_configuration_text(legacy);
  EXPECT_DOUBLE_EQ(parsed.motion.insertion_speed_max_mps, parsed.motion.precision_speed_min_mps);
  for (const auto & bad : {"0.0", "0.01", "0.41", ".nan"}) {
    EXPECT_THROW(config::parse_vehicle_configuration_text(replace_once(
      vehicle, "insertion_speed_max_mps: 0.10", "insertion_speed_max_mps: " + std::string(bad))),
      std::invalid_argument);
  }
}
