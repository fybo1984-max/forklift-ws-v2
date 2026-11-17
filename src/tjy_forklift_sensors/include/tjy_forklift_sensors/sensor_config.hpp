#ifndef TJY_FORKLIFT_SENSORS__SENSOR_CONFIG_HPP_
#define TJY_FORKLIFT_SENSORS__SENSOR_CONFIG_HPP_

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace tjy_forklift_sensors
{

struct BaseExtrinsic
{
  // Translation is metres in the vehicle base axes; roll/pitch/yaw are radians.
  std::array<double, 3> xyz_m{};
  std::array<double, 3> rpy_rad{};
};

struct StaticTransformSpec
{
  // The YAML field names define these poses relative to the vehicle base. The
  // actual ROS parent frame is intentionally not guessed by this offline layer.
  std::string child_frame;
  BaseExtrinsic base_extrinsic;
};

struct SensorBringupConfig
{
  struct MinimumRates
  {
    double c32_raw_cloud_hz{};
    double c32_filtered_cloud_hz{};
    double c32_scan_hz{};
    double h30_raw_imu_hz{};
    double h30_conditioned_imu_hz{};
    double h30_health_hz{};
    double olei_scan_hz{};
    double olei_health_hz{};
    double d435i_cloud_hz{};
    double d435i_detector_hz{};
    double d435i_precision_hz{};
  };

  struct ExpectedNodes
  {
    std::string static_tf;
    std::string c32_driver;
    std::string c32_self_filter;
    std::string c32_scan_projection;
    std::string h30_receiver;
    std::string h30_conditioner;
    std::string olei_receiver;
    std::string d435i_driver;
    std::string d435i_detector;
    std::string d435i_precision;
  };

  // This gate controls only the evidence process. It never controls a sensor
  // device; each acquisition path retains its own independent YAML gate.
  bool aggregate_runtime_enabled{};
  bool field_acceptance_accepted{};
  std::string lifecycle_change_state_service;
  std::string diagnostics_topic;
  double evidence_timeout_s{};
  double heartbeat_period_s{};
  double rate_window_s{};
  double maximum_future_skew_s{};
  MinimumRates minimum_rates;
  ExpectedNodes expected_nodes;
};

struct UdpEndpoint
{
  std::string device_ip;
  std::string destination_ip;
  std::vector<std::uint16_t> destination_ports;
};

struct PointCloudToScanConfig
{
  // Height is measured from the ground-aligned scan frame; range is radial
  // distance from the C32 optical origin. Distances are metres, angles are
  // radians, and time values are seconds.
  bool enabled{};
  double transform_tolerance_s{};
  std::uint32_t queue_size{};
  double minimum_height_m{};
  double maximum_height_m{};
  double minimum_angle_rad{};
  double maximum_angle_rad{};
  double angle_increment_rad{};
  double scan_time_s{};
  double minimum_range_m{};
  double maximum_range_m{};
  bool use_inf{};
  double inf_epsilon_m{};
};

struct C32DriverRuntimeConfig
{
  // Names intentionally mirror the pinned upstream driver's parameters.
  // Distances are metres, rotations are radians, and disabled angles use
  // hundredths of a degree as required by the LeiShen CX protocol adapter.
  bool enabled{};
  std::string lidar_type;
  std::string pcap;
  double packet_rate{};
  bool add_multicast{};
  std::string group_ip;
  bool use_time_service{};
  bool use_first_point_time{};
  bool use_absolute_time{};
  double min_range{};
  double max_range{};
  bool is_pretreatment{};
  double x_offset{};
  double y_offset{};
  double z_offset{};
  double roll{};
  double pitch{};
  double yaw{};
  bool read_once{};
  bool read_fast{};
  double repeat_delay{};
  std::string filter_angle_file;
  int angle_disable_min{};
  int angle_disable_max{};
  bool pcl_type{};
  int scan_num{};
  double horizontal_angle_resolution{};
  bool publish_scan{};
  bool is_matrix_transformation{};
  std::vector<double> transform_main;
  std::vector<double> transform_imu;
};

struct ScanGroundFilterConfig
{
  bool enabled{};
  std::string output_topic;
  double candidate_min_range_m{};
  double candidate_max_range_m{};
  double candidate_height_limit_m{};
  double max_tilt_deg{};
  double max_offset_m{};
  double inlier_distance_m{};
  double removal_distance_m{};
  std::uint32_t minimum_inliers{};
  double minimum_inlier_fraction{};
  double minimum_span_m{};
  std::uint32_t sample_limit{};
  std::uint32_t ransac_iterations{};
};

struct C32Config
{
  std::string role;
  std::string dds_transport;
  UdpEndpoint network;
  std::string frame_id;
  std::string raw_pointcloud_topic;
  std::string filtered_pointcloud_topic;
  std::string scan_topic;
  std::string scan_frame_id;
  C32DriverRuntimeConfig driver_runtime;
  PointCloudToScanConfig pointcloud_to_scan;
  ScanGroundFilterConfig scan_ground_filter;
  BaseExtrinsic extrinsic;
};

struct H30ImuConfig
{
  struct SerialRuntime
  {
    bool enabled{};
    std::string health_topic;
    std::uint8_t data_bits{};
    std::uint8_t stop_bits{};
    std::string parity;
    std::string flow_control;
    std::uint16_t poll_period_ms{};
    std::uint32_t max_read_bytes_per_cycle{};
    double expected_rate_hz{};
    double source_timeout_s{};
  };

  std::string role;
  std::string frame_id;
  std::string raw_topic;
  std::string conditioned_topic;
  std::string serial_port;
  std::uint32_t baud_rate{};
  SerialRuntime serial_runtime;
  BaseExtrinsic extrinsic;
  std::string position_status;
  std::array<double, 3> insertion_gyro_bias_radps{};
};

struct D435iPrecisionObservationConfig
{
  // Input is the detector's PalletFaceObservation in expected_frame_id.
  // Desired-face values stay absent until their attended survey is accepted;
  // zero is not a safe substitute for an unknown longitudinal target.
  std::string input_topic;
  std::string output_topic;
  std::string expected_frame_id;
  double source_timeout_s{};
  bool target_admitted{};
  std::optional<double> desired_face_longitudinal_m;
  std::optional<double> desired_face_lateral_m;
  std::optional<double> desired_face_yaw_rad;
  std::string evidence_status;
};

struct D435iProductionPipelineConfig
{
  // This is distinct from driver and precision gates so partial field edits
  // cannot accidentally create a camera process or perception graph.
  bool enabled{};
};

struct D435iPalletDetectorConfig
{
  // Input ROI uses RealSense optical axes: +x right, +y down, +z forward.
  // Output geometry is transformed into base_footprint by the detector core.
  std::string input_frame_id;
  std::string output_frame_id;
  std::string output_topic;
  double minimum_depth_m{};
  double maximum_depth_m{};
  double maximum_abs_lateral_m{};
  double minimum_vertical_m{};
  double maximum_vertical_m{};
  std::uint8_t minimum_blue{};
  double blue_to_red_ratio{};
  double blue_to_green_ratio{};
  double lateral_bin_m{};
  double nearest_surface_quantile{};
  std::uint32_t minimum_points_per_bin{};
  double minimum_expected_fraction_per_bin{};
  std::uint32_t minimum_lateral_bins{};
  double minimum_pair_baseline_m{};
  double plane_inlier_band_m{};
  double edge_lower_quantile{};
  double edge_upper_quantile{};
  std::uint32_t minimum_points{};
  std::uint32_t maximum_input_points{};
  double minimum_visible_width_m{};
  double maximum_residual_std_m{};
};

struct D435iDriverRuntimeConfig
{
  bool enabled{};
  std::string camera_namespace;
  std::string camera_name;
  std::string serial_no;
  std::string usb_port_id;
  std::string device_type;
  // RealSense prefixes this leaf with camera_name, producing d435i_link.
  std::string base_frame_id;
  bool initial_reset{};
  bool enable_color{};
  std::string color_profile;
  std::string color_format;
  bool enable_depth{};
  std::string depth_profile;
  std::string depth_format;
  bool enable_infra{};
  bool enable_infra1{};
  bool enable_infra2{};
  bool enable_gyro{};
  bool enable_accel{};
  int unite_imu_method{};
  bool enable_sync{};
  bool publish_tf{};
  double tf_publish_rate_hz{};
  bool pointcloud_enabled{};
  int pointcloud_stream_filter{};
  int pointcloud_stream_index_filter{};
  bool pointcloud_ordered{};
  bool pointcloud_allow_no_texture_points{};
  bool align_depth{};
  double diagnostics_period_s{};
  double wait_for_device_timeout_s{};
  double reconnect_timeout_s{};
};

struct D435iConfig
{
  std::string role;
  bool enabled_during_transport{};
  // Precision docking stays locked until the installed extrinsics are
  // revalidated; merely configuring camera topics must not unlock motion.
  bool precision_docking_enabled{};
  std::string frame_id;
  std::string color_optical_frame_id;
  std::string depth_optical_frame_id;
  std::string color_image_topic;
  std::string color_camera_info_topic;
  std::string depth_image_topic;
  std::string depth_camera_info_topic;
  std::string pointcloud_topic;
  std::string imu_topic;
  D435iProductionPipelineConfig production_pipeline;
  D435iDriverRuntimeConfig driver_runtime;
  D435iPrecisionObservationConfig precision_observation;
  D435iPalletDetectorConfig pallet_detector;
  BaseExtrinsic extrinsic;
  std::string extrinsic_status;
};

struct EchoSector
{
  double minimum_angle_deg{};
  double maximum_angle_deg{};
  double minimum_range_m{};
  double maximum_range_m{};
};

struct EchoBox
{
  double minimum_x_m{};
  double maximum_x_m{};
  double minimum_y_m{};
  double maximum_y_m{};
};

struct OleiSensorConfig
{
  std::string name;
  UdpEndpoint network;
  std::string frame_id;
  std::string topic;
  std::string health_topic;
  BaseExtrinsic extrinsic;
  bool inverted{};
  std::vector<EchoSector> fixed_echo_sectors;
  std::vector<EchoBox> fixed_echo_boxes_base;
};

struct OleiUdpRuntimeConfig
{
  bool enabled{};
  std::uint16_t poll_period_ms{};
  std::uint16_t max_datagrams_per_sensor_cycle{};
};

struct OleiV2ProtocolConfig
{
  std::string model;
  std::uint16_t version{};
  std::uint16_t scan_frequency_rpm{};
  std::uint16_t scan_frequency_tolerance_rpm{};
  std::uint16_t points_per_scan{};
  std::uint8_t distance_ratio{};
  double range_min_m{};
  double range_max_m{};
  std::string timestamp_mode;
};

struct OleiNearFieldConfig
{
  std::string role;
  bool localization_source{};
  bool global_planning_source{};
  // false时驱动仍可接收监视，但OLEI不参与车辆停车判定。
  bool collision_enabled{};
  // 三台近场雷达的现场核验记录，与UDP运行开关分离。
  bool field_acceptance_accepted{};
  OleiUdpRuntimeConfig udp_runtime;
  OleiV2ProtocolConfig protocol;
  double source_timeout_s{};
  double stop_distance_m{};
  double resume_distance_m{};
  double lateral_stop_distance_m{};
  double lateral_resume_distance_m{};
  double resume_clear_duration_s{};
  double vehicle_self_filter_margin_m{};
  // 仅用于当前Mission绑定的1号取货托盘，不改变普通障碍停车距离。
  double target_pallet_exclusion_margin_m{};
  std::vector<OleiSensorConfig> sensors;
};

struct SensorConfiguration
{
  int schema_version{};
  std::string status;
  std::string subnet;
  std::string jetson_ip;
  SensorBringupConfig bringup;
  C32Config c32;
  H30ImuConfig h30_imu;
  D435iConfig d435i;
  OleiNearFieldConfig olei_near_field;
  std::vector<StaticTransformSpec> static_transforms;
};

// Both entry points are offline-only: they parse bytes and never open a ROS,
// sensor, CAN, or network interface.
SensorConfiguration parse_sensor_configuration_file(const std::string & path);
SensorConfiguration parse_sensor_configuration_text(const std::string & text);

}  // namespace tjy_forklift_sensors

#endif  // TJY_FORKLIFT_SENSORS__SENSOR_CONFIG_HPP_
