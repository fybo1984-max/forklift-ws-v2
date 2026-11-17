#ifndef TJY_FORKLIFT_CONFIG__RUNTIME_CONFIG_HPP_
#define TJY_FORKLIFT_CONFIG__RUNTIME_CONFIG_HPP_

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace tjy_forklift_config
{

struct Pose2d
{
  // Map-frame position is metres; yaw is radians in ROS REP-103 convention.
  double x_m{};
  double y_m{};
  double yaw_rad{};
};

struct FootprintPoint
{
  // Coordinates are metres in base_footprint: +x vehicle front, +y left.
  double x_m{};
  double y_m{};
};

struct MapPoint
{
  // 地图坐标，单位m；只用于地图固定几何，不能解释为车体坐标。
  double x_m{};
  double y_m{};
};

struct CanBusConfig
{
  std::string interface;
  std::uint32_t bitrate{};
  double group_period_s{};
  double command_gap_stop_s{};  // Steering-only watchdog threshold; zero for drive/lift.
};

struct CanPolicy
{
  bool sole_writer_required{};
  bool ordinary_bus_error_is_terminal{};
  bool bus_off_or_send_failure_enters_safe_hold{};
  bool safe_hold_exits_process{};
};

struct CanInterfaceRoleConfig
{
  std::uint32_t device_port{};
  double sample_point{};
  std::uint32_t sjw{};
};

struct CanInterfaceSetupConfig
{
  // systemd stable path without the leading /sys/devices/ prefix.
  std::string usb_path;
  std::uint32_t tx_queue_length{};
  std::uint32_t restart_ms{};
  bool bus_error_reporting{};
  CanInterfaceRoleConfig steering;
  CanInterfaceRoleConfig drive_lift;
};

struct CanOwnerRosConfig
{
  std::string control_authority_topic;
  std::string vehicle_intent_topic;
  std::string mission_load_state_topic;
  std::string safety_gate_topic;
  std::string safety_context_topic;
  std::string hardware_feedback_topic;
  std::string docking_transfer_status_topic;
  std::string parking_hold_request_topic;
  std::string lifecycle_change_state_service;
};

struct CanOwnerRuntimeConfig
{
  // False is the installed safety default. The executable checks this before
  // ROS initialization or any Linux CAN resource can be opened.
  bool enabled{};
  // Phase 1 attended acceptance may open the same sole owner in an immutable
  // PARK-only mode before the production field gate is accepted.
  bool park_only_acceptance_enabled{};
  // Attended, bounded low-speed action acceptance. This is not a production
  // enable and cannot coexist with either production or PARK-only mode.
  bool motion_acceptance_enabled{};
  // 现场核验记录，不是启动开关。
  bool field_acceptance_accepted{};
  // Normalized absolute path to the sole owner's durable authority-epoch
  // high-water mark. This is runtime state, not an operator tuning value.
  std::string authority_epoch_state_path;
};

struct CanStartupConfig
{
  double fault_clear_settle_s{};
  double contactor_settle_s{};
};

struct TractionNoResponseConfig
{
  double minimum_motion_feedback_rpm{};
  double motion_confirmation_s{};
  // 导航已经实际发送牵引，但新鲜0x188持续为零达到本时间后，执行一次清障/吸合。
  double recovery_timeout_s{};
  // 清障/吸合后重新发送牵引，仍持续零速达到本时间则永久PARK，不重复恢复。
  double fault_timeout_s{};
};

struct CanConfig
{
  std::string topology;
  std::string driver_module;
  std::string driver_version;
  std::string driver_api;
  CanInterfaceSetupConfig interface_setup;
  CanOwnerRuntimeConfig owner_runtime;
  CanOwnerRosConfig owner_ros;
  std::string owner_lock_directory;
  double frame_gap_s{};
  double intent_timeout_s{};
  double safety_gate_timeout_s{};
  CanStartupConfig startup;
  TractionNoResponseConfig traction_no_response;
  // traction, steering, fork height, controller fault; seconds.
  std::array<double, 4> feedback_timeout_s{};
  // 反馈已进入瞬时PARK后，允许同一通道恢复的最长连续时间；秒。
  double feedback_recovery_timeout_s{};
  CanBusConfig drive_lift;
  CanBusConfig steering;
  std::vector<std::string> parking_heartbeat_frames;
  CanPolicy policy;
};

struct MotionConfig
{
  std::string model;
  std::string normal_navigation_approximation;
  double effective_wheelbase_m{};
  double normal_steering_limit_deg{};
  double normal_minimum_turning_radius_m{};
  double docking_pivot_steering_deg{};
  double docking_pivot_yaw_rate_rad_s{};
  double cruise_speed_mps{};
  double maximum_steered_wheel_speed_mps{};
  double precision_speed_min_mps{};
  double precision_speed_max_mps{};
  double withdrawal_speed_max_mps{};
  double retreat_speed_max_mps{};
  double transfer_acceleration_mps2{};
  double stationary_confirmation_s{};
  double pickup_outside_speed_max_mps{};
  double docking_correction_steering_limit_deg{};
  std::int64_t minimum_nonzero_traction_demand{};
  std::int64_t maximum_traction_demand{};
  double traction_feedback_speed_per_rpm_mps{};
  // 将0x188原始转速换算到base_footprint +x；只能为+1或-1。
  std::int64_t traction_feedback_direction_sign{1};
  // Straight insertion peak; the reviewed precision minimum remains its terminal crawl.
  double insertion_speed_max_mps{};
};

struct GeometryConfig
{
  double fork_tip_x_m{};
  std::array<double, 4> empty_outer_extent_m{};  // x_min, x_max, y_min, y_max.
  std::vector<FootprintPoint> empty_footprint;
  std::vector<FootprintPoint> loaded_standard_pallet_footprint;
  double costmap_padding_m{};
  std::string load_profile_id;
  double insertion_length_m{};
  double load_width_m{};
  double nominal_insertion_depth_m{};
  double self_filter_margin_m{};
};

struct SteeringCalibration
{
  std::int64_t raw_right_90deg{};
  std::int64_t raw_zero{};
  std::int64_t raw_left_90deg{};
  double raw_counts_per_degree{};
  double target_reached_tolerance_deg{};
  double valid_margin_deg{};
};

struct ForkConfig
{
  double pickup_and_dropoff_height_m{};
  double transport_height_m{};
  double maximum_travel_m{};
  double feedback_valid_min_m{};
  double feedback_valid_max_m{};
  double permitted_target_min_m{};
  double permitted_target_max_m{};
  double pickup_dropoff_tolerance_m{};
  double transport_tolerance_m{};
  double settle_lower_tolerance_m{};
  double settle_upper_tolerance_m{};
  double settle_duration_s{};
  double settle_stability_delta_m{};
  std::int64_t lift_up_demand{};
  std::int64_t lift_down_demand{};
  double motion_timeout_s{};
  std::int64_t reference_encoder_raw{};
  double reference_height_m{};
  double meters_per_count{};
};

struct VehicleConfiguration
{
  int schema_version{};
  std::string status;
  std::string source_workspace;
  std::string base_frame;
  std::string origin_convention;
  std::string positive_x_convention;
  std::string positive_y_convention;
  std::string positive_z_convention;
  MotionConfig motion;
  GeometryConfig geometry;
  SteeringCalibration steering;
  ForkConfig fork;
  CanConfig can;
};

struct Station1Config
{
  Pose2d pivot_axis_pose;
  double first_arrival_yaw_offset_rad{};
  double return_arrival_yaw_offset_rad{};
  Pose2d pre_dock_pose;
  Pose2d dock_pose;
};

struct StationTransferConfig
{
  // Nav2在中心线到达时的车身航向相对pre_dock_pose的偏置。2/3号尚未
  // 现场确认时保持null，禁止用几乎平行的旧pose跳过StationPivot。
  std::optional<double> arrival_yaw_offset_rad;
  Pose2d retreat_clear_pose;
  Pose2d pre_dock_pose;
  Pose2d dock_pose;
};

struct Station4Config
{
  Pose2d navigation_pose;
  Pose2d return_approach_pose;
};

struct AcceptanceConfig
{
  std::uint32_t stable_observations{};
  double motion_test_straight_distance_m{};
  double motion_test_pivot_body_yaw_rad{};
  double pickup_lateral_tolerance_m{};
  double pickup_heading_limit_rad{};
  bool pickup_heading_limit_exclusive{};
  double pickup_arrival_axis_tolerance_m{};
  double pickup_initial_pivot_axis_admission_m{};
  double pickup_correction_max_lateral_error_m{};
  double pickup_correction_max_heading_error_rad{};
  double pickup_correction_curve_max_lateral_error_m{};
  double pickup_correction_recenter_heading_rad{};
  double pickup_correction_recenter_min_distance_m{};
  double pickup_correction_max_distance_m{};
  double pickup_correction_recovery_min_distance_m{};
  double pickup_correction_recovery_max_distance_m{};
  double pickup_correction_straight_tail_distance_m{};
  double pickup_correction_curve_target_offset_m{};
  double placement_center_tolerance_m{};
  double placement_yaw_tolerance_rad{};
  double station4_x_tolerance_m{};
  double station4_y_tolerance_m{};
  double station4_yaw_tolerance_rad{};
  double station4_max_approach_distance_m{};
  std::uint32_t station4_max_alignment_corrections{};
};

struct RecoveryPolicy
{
  std::string pose_error_before_contact;
  std::string obstacle_during_transport;
  std::string obstacle_during_docking;
  std::string feedback_gap;
  std::string insertion_or_transfer_uncertain;
};

struct FailurePolicy
{
  bool operational_hold_exits_process{};
  bool parking_heartbeat_required_during_hold{};
  bool skip_failed_operation{};
  bool invisible_failure_allowed{};
  std::uint32_t max_navigation_retries_per_step{};
  bool unbounded_identical_retry_allowed{};
};

struct MissionRuntimeIoConfig
{
  std::string snapshot_path;
  std::string operator_confirmation_service;
};

struct BringupRuntimeIoConfig
{
  // Installed false: the executable exits before rclcpp initialization.
  bool enabled{};
  // Enabling a partial child-adapter topology is forbidden independently of
  // the executable gate above.
  bool authoritative_topology_accepted{};
  // 现场验收记录；不启动进程，也不授予运动权限。
  bool diagnostics_field_acceptance_accepted{};
  // Safety聚合拓扑的现场核验记录，不授予运动权限。
  bool safety_field_acceptance_accepted{};
  // Docking完整动作链的现场核验记录，不授予运动权限。
  bool docking_field_acceptance_accepted{};
  // Mission持久化与调度边界的现场验收记录，不授予运动权限。
  bool mission_field_acceptance_accepted{};
  std::string readiness_topic;
  std::string live_test_envelope_topic;
  std::string status_topic;
  double tick_period_s{};
  double evidence_timeout_s{};
  double envelope_timeout_s{};
  double lifecycle_response_timeout_s{};
  double parking_hold_publish_period_s{};
  std::string diagnostics_change_state_service;
  std::string localization_change_state_service;
  std::string safety_change_state_service;
  std::string navigation_change_state_service;
  std::string docking_change_state_service;
  std::string mission_change_state_service;
};

struct DockingRuntimeIoConfig
{
  // False is the production default until the remaining perception and
  // alignment identity gates are accepted.
  bool enabled{};
  std::string transfer_load_action;
  std::string station_pivot_action;
  std::string precision_dock_action;
  std::string set_fork_height_action;
  std::string retreat_clear_action;
  std::string authority_lease_request_topic;
  std::string authority_lease_grant_topic;
  double precision_intent_publish_period_s{};
  double precision_longitudinal_tolerance_m{};
  double precision_longitudinal_gain{};
  double precision_action_timeout_s{};
  struct InsertionEvidenceConfig
  {
    // Installed false until the three-source field envelope is accepted.
    bool enabled{};
    double consistency_tolerance_m{};
    double reverse_tolerance_m{};
    double visual_handoff_depth_m{};
    double irreversible_depth_m{};
  } insertion_evidence;
};

struct Cartographer2dConfig
{
  bool provide_odom_frame{};
  bool publish_frame_projected_to_2d{};
  bool publish_tracked_pose{};
  bool use_pose_extrapolator{};
  bool use_odometry{};
  bool use_imu_data{};
  double rangefinder_sampling_ratio{};
  double imu_sampling_ratio{};
  std::uint32_t num_background_threads{};
  double lookup_transform_timeout_s{};
  double submap_publish_period_s{};
  double pose_publish_period_s{};
  double trajectory_publish_period_s{};
  double min_range_m{};
  double max_range_m{};
  double min_z_m{};
  double max_z_m{};
  double missing_data_ray_length_m{};
  std::uint32_t num_accumulated_range_data{};
  double voxel_filter_size_m{};
  bool use_online_correlative_scan_matching{};
  double linear_search_window_m{};
  double angular_search_window_rad{};
  double motion_filter_max_time_s{};
  double motion_filter_max_distance_m{};
  double motion_filter_max_angle_rad{};
  std::uint32_t submap_num_range_data{};
  double submap_resolution_m{};
  std::uint32_t pure_localization_max_submaps{};
  std::uint32_t optimize_every_n_nodes{};
  double constraint_sampling_ratio{};
  double global_sampling_ratio{};
  double global_constraint_search_after_s{};
  double constraint_min_score{};
  double global_localization_min_score{};
};

struct LocalizationRuntimeConfig
{
  std::string implementation;
  bool field_acceptance_accepted{};
  std::string odom_frame;
  std::string tracked_pose_topic;
  std::string quality_topic;
  std::string diagnostics_topic;
  double tracked_pose_timeout_s{};
  Cartographer2dConfig cartographer;
};

struct Mapping2dToolConfig
{
  std::string implementation;
  std::string sensor_profile;
  bool use_bag_transforms{};
  std::string candidate_output_directory;
  std::string promotion_policy;
  std::string cartographer_parameter_source;
};

struct NavigationIntentRuntimeConfig
{
  std::string controller_cmd_vel_topic;
  std::string cmd_vel_topic;
  std::string odometry_topic;
  std::string odometry_status_topic;
  std::string docking_alignment_behavior_tree_path;
  std::string parking_handoff_behavior_tree_path;
  double cmd_vel_timeout_s{};
  double intent_publish_period_s{};
};

struct Nav2UpstreamConfig
{
  std::uint32_t bt_loop_duration_ms{};
  std::uint32_t default_server_timeout_ms{};
  std::uint32_t wait_for_service_timeout_ms{};
  double controller_frequency_hz{};
  double replan_frequency_hz{};
  double wait_retry_duration_s{};
  double transform_tolerance_s{};
  double goal_xy_tolerance_m{};
  double parking_handoff_xy_tolerance_m{};
  double goal_yaw_tolerance_rad{};
  double local_costmap_size_m{};
  double local_costmap_update_frequency_hz{};
  double local_costmap_publish_frequency_hz{};
  double global_costmap_update_frequency_hz{};
  double global_costmap_publish_frequency_hz{};
  double inflation_radius_m{};
  double inflation_cost_scaling_factor{};
  double obstacle_max_range_m{};
  double raytrace_max_range_m{};
  std::uint32_t planner_max_iterations{};
  std::uint32_t planner_max_on_approach_iterations{};
  double planner_max_time_s{};
  std::uint32_t planner_downsampling_factor{};
  std::uint32_t angle_quantization_bins{};
  double analytic_expansion_ratio{};
  double analytic_expansion_max_length_m{};
  double reverse_penalty{};
  double change_penalty{};
  double retrospective_penalty{};
  double non_straight_penalty{};
  double obstacle_cost_penalty{};
  double lookup_table_size_m{};
  double lookahead_distance_m{};
  double min_lookahead_distance_m{};
  double max_lookahead_distance_m{};
  double lookahead_time_s{};
  double approach_velocity_scaling_distance_m{};
  double collision_time_horizon_s{};
  double cost_scaling_distance_m{};
  double cost_scaling_gain{};
  double max_angular_acceleration_radps2{};
  double smoother_max_acceleration_mps2{};
  double smoother_max_deceleration_mps2{};
};

struct NavigationProgressCheckerConfig
{
  double required_movement_radius_m{};
  double movement_time_allowance_s{};
};

struct NavigationKeepoutConfig
{
  bool enabled{};
  std::string dds_transport;
  std::string state_topic;
  std::string mask_topic;
  std::string filter_info_topic;
  std::string status_topic;
  double state_timeout_s{};
  std::string global_costmap_topic;
  double global_costmap_timeout_s{};
  std::vector<MapPoint> station_1_polygon;
  std::vector<MapPoint> station_2_polygon;
  std::vector<MapPoint> station_3_polygon;
};

struct NavigationRuntimeConfig
{
  std::string implementation;
  // Remains false until the attended Phase 5 navigation envelope is accepted.
  bool field_acceptance_accepted{};
  std::string navigate_to_pose_action;
  std::string map_topic;
  NavigationIntentRuntimeConfig runtime;
  std::string planner_plugin;
  std::string motion_model;
  std::string controller_plugin;
  std::string costmap_observation_topic;
  std::vector<std::string> near_field_costmap_sources;
  std::vector<std::string> recovery_behaviors;
  double nav2_status_timeout_s{};
  double c32_assessment_timeout_s{};
  NavigationProgressCheckerConfig progress_checker;
  NavigationKeepoutConfig keepout;
  Nav2UpstreamConfig nav2;
};

struct MissionConfiguration
{
  int schema_version{};
  std::string status;
  std::string frame_id;
  std::string map_manifest;
  std::string localization_state;
  std::string navigation_yaml;
  LocalizationRuntimeConfig localization;
  Mapping2dToolConfig mapping_2d;
  NavigationRuntimeConfig navigation;
  std::vector<int> cycle;
  MissionRuntimeIoConfig runtime;
  BringupRuntimeIoConfig bringup_runtime;
  DockingRuntimeIoConfig docking_runtime;
  Station4Config station_4;
  Station1Config station_1;
  StationTransferConfig station_2;
  StationTransferConfig station_3;
  AcceptanceConfig acceptance;
  RecoveryPolicy recovery;
  FailurePolicy failure_policy;
};

struct RuntimeConfiguration
{
  VehicleConfiguration vehicle;
  MissionConfiguration mission;
};

// These functions only parse bytes from regular files/text. They never start
// ROS, open CAN/network interfaces, acquire writer locks, or emit commands.
VehicleConfiguration parse_vehicle_configuration_file(const std::string & path);
VehicleConfiguration parse_vehicle_configuration_text(const std::string & text);
MissionConfiguration parse_mission_configuration_file(const std::string & path);
MissionConfiguration parse_mission_configuration_text(const std::string & text);
RuntimeConfiguration load_runtime_configuration(
  const std::string & vehicle_path, const std::string & mission_path);

// 1/2/3号托盘禁行区只由dock pose和vehicle.yaml装载几何推导。
// 点序固定为车体局部坐标的后右、后左、前左、前右，再转换到map坐标。
std::vector<MapPoint> derive_pallet_keepout_polygon(
  const GeometryConfig & geometry, const Pose2d & dock_pose);

}  // namespace tjy_forklift_config

#endif  // TJY_FORKLIFT_CONFIG__RUNTIME_CONFIG_HPP_
