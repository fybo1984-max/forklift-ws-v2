#include <gtest/gtest.h>

#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>

#include "tjy_forklift_sensors/sensor_config.hpp"

namespace sensors = tjy_forklift_sensors;

namespace
{

std::string baseline()
{
  std::ifstream stream(TJY_SENSOR_CONFIG_PATH);
  if (!stream) {
    throw std::runtime_error("cannot read test sensor configuration");
  }
  std::ostringstream output;
  output << stream.rdbuf();
  return output.str();
}

std::string replace_once(std::string text, const std::string & from, const std::string & to)
{
  const auto offset = text.find(from);
  if (offset == std::string::npos) {
    throw std::runtime_error("fixture token not found: " + from);
  }
  text.replace(offset, from.size(), to);
  return text;
}

TEST(SensorConfig, ParsesAuthoritativeLockedCycleConfiguration)
{
  const auto config = sensors::parse_sensor_configuration_text(baseline());
  EXPECT_EQ(config.schema_version, 1);
  EXPECT_EQ(
    config.bringup.lifecycle_change_state_service,
    "/forklift_sensors_runtime/change_state");
  EXPECT_TRUE(config.bringup.aggregate_runtime_enabled);
  EXPECT_TRUE(config.bringup.field_acceptance_accepted);
  EXPECT_EQ(config.bringup.diagnostics_topic, "/forklift/diagnostics");
  EXPECT_DOUBLE_EQ(config.bringup.evidence_timeout_s, 0.75);
  EXPECT_DOUBLE_EQ(config.bringup.heartbeat_period_s, 0.10);
  EXPECT_DOUBLE_EQ(config.bringup.rate_window_s, 1.00);
  EXPECT_DOUBLE_EQ(config.bringup.minimum_rates.h30_raw_imu_hz, 100.0);
  EXPECT_EQ(config.bringup.expected_nodes.c32_driver, "/cx/lslidar_driver_node");
  EXPECT_EQ(config.c32.network.destination_ports.size(), 2U);
  EXPECT_EQ(config.c32.raw_pointcloud_topic, "/point_cloud_raw");
  EXPECT_EQ(config.c32.filtered_pointcloud_topic, "/point_cloud_self_filtered");
  EXPECT_EQ(config.c32.scan_topic, "/scan");
  EXPECT_EQ(config.c32.scan_frame_id, "c32_ground_scan");
  EXPECT_TRUE(config.c32.scan_ground_filter.enabled);
  EXPECT_EQ(config.c32.scan_ground_filter.output_topic, "/point_cloud_scan_filtered");
  EXPECT_EQ(config.c32.scan_ground_filter.sample_limit, 2048U);
  EXPECT_DOUBLE_EQ(config.c32.scan_ground_filter.removal_distance_m, 0.04);
  EXPECT_TRUE(config.c32.driver_runtime.enabled);
  EXPECT_EQ(config.c32.driver_runtime.lidar_type, "CX");
  EXPECT_TRUE(config.c32.driver_runtime.use_first_point_time);
  EXPECT_FALSE(config.c32.driver_runtime.use_absolute_time);
  EXPECT_FALSE(config.c32.driver_runtime.pcl_type);
  EXPECT_FALSE(config.c32.driver_runtime.publish_scan);
  EXPECT_TRUE(config.c32.driver_runtime.transform_main.empty());
  EXPECT_TRUE(config.c32.driver_runtime.transform_imu.empty());
  EXPECT_TRUE(config.c32.pointcloud_to_scan.enabled);
  EXPECT_DOUBLE_EQ(config.c32.pointcloud_to_scan.transform_tolerance_s, 0.05);
  EXPECT_EQ(config.c32.pointcloud_to_scan.queue_size, 1U);
  EXPECT_DOUBLE_EQ(config.c32.pointcloud_to_scan.minimum_height_m, 0.10);
  EXPECT_DOUBLE_EQ(config.c32.pointcloud_to_scan.maximum_height_m, 2.10);
  EXPECT_DOUBLE_EQ(
    config.c32.pointcloud_to_scan.minimum_angle_rad, -3.141592653589793);
  EXPECT_DOUBLE_EQ(
    config.c32.pointcloud_to_scan.maximum_angle_rad, 3.141592653589793);
  EXPECT_DOUBLE_EQ(
    config.c32.pointcloud_to_scan.angle_increment_rad, 0.003490658503988659);
  EXPECT_DOUBLE_EQ(config.c32.pointcloud_to_scan.scan_time_s, 0.10);
  EXPECT_DOUBLE_EQ(config.c32.pointcloud_to_scan.minimum_range_m, 0.15);
  EXPECT_DOUBLE_EQ(config.c32.pointcloud_to_scan.maximum_range_m, 30.0);
  EXPECT_TRUE(config.c32.pointcloud_to_scan.use_inf);
  EXPECT_DOUBLE_EQ(config.c32.pointcloud_to_scan.inf_epsilon_m, 1.0);
  EXPECT_EQ(config.h30_imu.frame_id, "imu_link");
  EXPECT_EQ(config.h30_imu.raw_topic, "/imu/data_raw");
  EXPECT_EQ(config.h30_imu.conditioned_topic, "/imu/h30_conditioned");
  EXPECT_EQ(config.h30_imu.baud_rate, 460800U);
  EXPECT_TRUE(config.h30_imu.serial_runtime.enabled);
  EXPECT_EQ(config.h30_imu.serial_runtime.health_topic, "/forklift/sensors/h30/health");
  EXPECT_EQ(config.h30_imu.serial_runtime.data_bits, 8U);
  EXPECT_EQ(config.h30_imu.serial_runtime.stop_bits, 1U);
  EXPECT_EQ(config.h30_imu.serial_runtime.parity, "none");
  EXPECT_EQ(config.h30_imu.serial_runtime.flow_control, "none");
  EXPECT_EQ(config.h30_imu.serial_runtime.poll_period_ms, 1U);
  EXPECT_EQ(config.h30_imu.serial_runtime.max_read_bytes_per_cycle, 512U);
  EXPECT_DOUBLE_EQ(config.h30_imu.serial_runtime.expected_rate_hz, 200.0);
  EXPECT_DOUBLE_EQ(config.h30_imu.serial_runtime.source_timeout_s, 3.0);
  EXPECT_DOUBLE_EQ(config.h30_imu.insertion_gyro_bias_radps[0], -0.000173467);
  EXPECT_DOUBLE_EQ(config.h30_imu.insertion_gyro_bias_radps[1], 0.000492761);
  EXPECT_DOUBLE_EQ(config.h30_imu.insertion_gyro_bias_radps[2], 0.0008085012213703133);
  EXPECT_TRUE(config.d435i.precision_docking_enabled);
  EXPECT_TRUE(config.d435i.production_pipeline.enabled);
  EXPECT_EQ(config.d435i.frame_id, "d435i_link");
  EXPECT_EQ(config.d435i.color_image_topic, "/forklift/d435i/color/image_raw");
  EXPECT_EQ(
    config.d435i.color_camera_info_topic, "/forklift/d435i/color/camera_info");
  EXPECT_EQ(config.d435i.depth_image_topic, "/forklift/d435i/depth/image_rect_raw");
  EXPECT_EQ(config.d435i.depth_camera_info_topic, "/forklift/d435i/depth/camera_info");
  EXPECT_EQ(config.d435i.pointcloud_topic, "/forklift/d435i/depth/color/points");
  EXPECT_EQ(config.d435i.imu_topic, "/forklift/d435i/imu");
  EXPECT_TRUE(config.d435i.driver_runtime.enabled);
  EXPECT_EQ(config.d435i.driver_runtime.camera_namespace, "forklift");
  EXPECT_EQ(config.d435i.driver_runtime.camera_name, "d435i");
  EXPECT_EQ(config.d435i.driver_runtime.base_frame_id, "link");
  EXPECT_TRUE(config.d435i.driver_runtime.enable_color);
  EXPECT_TRUE(config.d435i.driver_runtime.enable_depth);
  EXPECT_FALSE(config.d435i.driver_runtime.enable_gyro);
  EXPECT_FALSE(config.d435i.driver_runtime.enable_accel);
  EXPECT_EQ(config.d435i.driver_runtime.unite_imu_method, 0);
  EXPECT_TRUE(config.d435i.driver_runtime.pointcloud_enabled);
  EXPECT_EQ(
    config.d435i.precision_observation.input_topic,
    "/forklift/perception/pallet_face_observation");
  EXPECT_EQ(
    config.d435i.precision_observation.output_topic,
    "/forklift/perception/precision_geometry_observation");
  EXPECT_EQ(config.d435i.precision_observation.expected_frame_id, "base_footprint");
  EXPECT_DOUBLE_EQ(config.d435i.precision_observation.source_timeout_s, 0.60);
  EXPECT_TRUE(config.d435i.precision_observation.target_admitted);
  ASSERT_TRUE(config.d435i.precision_observation.desired_face_longitudinal_m.has_value());
  ASSERT_TRUE(config.d435i.precision_observation.desired_face_lateral_m.has_value());
  ASSERT_TRUE(config.d435i.precision_observation.desired_face_yaw_rad.has_value());
  EXPECT_DOUBLE_EQ(*config.d435i.precision_observation.desired_face_longitudinal_m, -0.555);
  EXPECT_DOUBLE_EQ(*config.d435i.precision_observation.desired_face_lateral_m, 0.0);
  EXPECT_DOUBLE_EQ(*config.d435i.precision_observation.desired_face_yaw_rad, 0.0);
  EXPECT_EQ(config.d435i.pallet_detector.input_frame_id, "d435i_depth_optical_frame");
  EXPECT_EQ(config.d435i.pallet_detector.output_frame_id, "base_footprint");
  EXPECT_EQ(
    config.d435i.pallet_detector.output_topic,
    "/forklift/perception/pallet_face_observation");
  EXPECT_EQ(config.d435i.pallet_detector.minimum_blue, 70U);
  EXPECT_DOUBLE_EQ(config.d435i.pallet_detector.blue_to_red_ratio, 1.25);
  EXPECT_DOUBLE_EQ(config.d435i.pallet_detector.nearest_surface_quantile, 0.10);
  EXPECT_EQ(config.d435i.pallet_detector.minimum_lateral_bins, 8U);
  EXPECT_EQ(config.d435i.pallet_detector.minimum_points, 300U);
  EXPECT_EQ(config.d435i.pallet_detector.maximum_input_points, 500000U);
  EXPECT_DOUBLE_EQ(config.d435i.pallet_detector.minimum_visible_width_m, 1.08);
  EXPECT_DOUBLE_EQ(config.d435i.pallet_detector.maximum_residual_std_m, 0.05);
  EXPECT_EQ(config.olei_near_field.protocol.model, "VBD1-10");
  EXPECT_EQ(config.olei_near_field.protocol.version, 2U);
  EXPECT_EQ(config.olei_near_field.protocol.scan_frequency_rpm, 900U);
  EXPECT_EQ(config.olei_near_field.protocol.scan_frequency_tolerance_rpm, 15U);
  EXPECT_EQ(config.olei_near_field.protocol.points_per_scan, 1800U);
  EXPECT_EQ(config.olei_near_field.protocol.distance_ratio, 1U);
  EXPECT_DOUBLE_EQ(config.olei_near_field.protocol.range_min_m, 0.20);
  EXPECT_DOUBLE_EQ(config.olei_near_field.protocol.range_max_m, 10.0);
  EXPECT_EQ(config.olei_near_field.protocol.timestamp_mode, "uptime_ms");
  EXPECT_TRUE(config.olei_near_field.udp_runtime.enabled);
  EXPECT_TRUE(config.olei_near_field.collision_enabled);
  EXPECT_TRUE(config.olei_near_field.field_acceptance_accepted);
  EXPECT_DOUBLE_EQ(config.olei_near_field.target_pallet_exclusion_margin_m, 0.11);
  EXPECT_EQ(config.olei_near_field.udp_runtime.poll_period_ms, 5U);
  EXPECT_EQ(config.olei_near_field.udp_runtime.max_datagrams_per_sensor_cycle, 8U);
  EXPECT_EQ(config.olei_near_field.sensors.size(), 3U);
  EXPECT_EQ(config.static_transforms.size(), 7U);
  EXPECT_EQ(config.static_transforms.front().child_frame, "c32_link");
  EXPECT_EQ(config.static_transforms[1].child_frame, "c32_ground_scan");
  EXPECT_DOUBLE_EQ(config.static_transforms[1].base_extrinsic.xyz_m[0], 0.905497);
  EXPECT_DOUBLE_EQ(config.static_transforms[1].base_extrinsic.xyz_m[2], 0.0);
  EXPECT_DOUBLE_EQ(config.static_transforms[1].base_extrinsic.rpy_rad[0], 0.0);
  EXPECT_DOUBLE_EQ(config.static_transforms[1].base_extrinsic.rpy_rad[1], 0.0);
  EXPECT_DOUBLE_EQ(
    config.static_transforms[1].base_extrinsic.rpy_rad[2], 1.5707963267948966);
}

TEST(SensorConfig, RejectsNonAggregateBringupEndpoint)
{
  const auto single_child = replace_once(
    baseline(), "/forklift_sensors_runtime/change_state",
    "/forklift_olei_udp/change_state");
  EXPECT_THROW(
    sensors::parse_sensor_configuration_text(single_child), std::invalid_argument);
}

TEST(SensorConfig, RejectsFieldAcceptanceWhileAnyRequiredRuntimeIsClosed)
{
  const auto admitted = replace_once(
    baseline(), "  aggregate_runtime_enabled: true",
    "  aggregate_runtime_enabled: false");
  EXPECT_THROW(sensors::parse_sensor_configuration_text(admitted), std::invalid_argument);
}

TEST(SensorConfig, RejectsInvalidOrDuplicateAggregateNodeNames)
{
  const auto relative = replace_once(
    baseline(), "    static_tf: /forklift_static_tf_publisher",
    "    static_tf: forklift_static_tf_publisher");
  EXPECT_THROW(sensors::parse_sensor_configuration_text(relative), std::invalid_argument);

  const auto duplicate = replace_once(
    baseline(), "    h30_conditioner: /forklift_h30_imu_conditioner",
    "    h30_conditioner: /forklift_h30_serial");
  EXPECT_THROW(sensors::parse_sensor_configuration_text(duplicate), std::invalid_argument);
}

TEST(SensorConfig, RejectsContradictoryAggregateLeaseAndRateSettings)
{
  const auto slow_heartbeat = replace_once(
    baseline(), "  heartbeat_period_s: 0.10", "  heartbeat_period_s: 1.50");
  EXPECT_THROW(
    sensors::parse_sensor_configuration_text(slow_heartbeat), std::invalid_argument);

  const auto short_rate_window = replace_once(
    baseline(), "  rate_window_s: 1.00", "  rate_window_s: 0.25");
  EXPECT_THROW(
    sensors::parse_sensor_configuration_text(short_rate_window), std::invalid_argument);

  const auto excessive_skew = replace_once(
    baseline(), "  maximum_future_skew_s: 0.05", "  maximum_future_skew_s: 1.50");
  EXPECT_THROW(
    sensors::parse_sensor_configuration_text(excessive_skew), std::invalid_argument);

  const auto zero_rate = replace_once(
    baseline(), "    c32_raw_cloud: 5.0", "    c32_raw_cloud: 0.0");
  EXPECT_THROW(sensors::parse_sensor_configuration_text(zero_rate), std::invalid_argument);
}

TEST(SensorConfig, RejectsUnsafeD435iPalletDetectorConfiguration)
{
  const auto wrong_frame = replace_once(
    baseline(), "input_frame_id: d435i_depth_optical_frame", "input_frame_id: d435i_link");
  EXPECT_THROW(
    sensors::parse_sensor_configuration_text(wrong_frame), std::invalid_argument);

  const auto non_dominant_colour = replace_once(
    baseline(), "blue_to_red_ratio: 1.25", "blue_to_red_ratio: 0.90");
  EXPECT_THROW(
    sensors::parse_sensor_configuration_text(non_dominant_colour), std::invalid_argument);

  const auto inverted_quantiles = replace_once(
    baseline(), "edge_lower_quantile: 0.02", "edge_lower_quantile: 0.99");
  EXPECT_THROW(
    sensors::parse_sensor_configuration_text(inverted_quantiles), std::invalid_argument);

  const auto unbounded_cloud = replace_once(
    baseline(), "maximum_input_points: 500000", "maximum_input_points: 200");
  EXPECT_THROW(
    sensors::parse_sensor_configuration_text(unbounded_cloud), std::invalid_argument);

  const auto unknown_field = replace_once(
    baseline(), "    minimum_blue: 70", "    minimum_blue: 70\n    guessed_threshold: 1");
  EXPECT_THROW(
    sensors::parse_sensor_configuration_text(unknown_field), std::invalid_argument);
}

TEST(SensorConfig, RejectsPartialOrUnreviewedD435iProductionAdmission)
{
  const auto partial_target = replace_once(
    baseline(), "    desired_face_longitudinal_m: -0.555",
    "    desired_face_longitudinal_m: null");
  EXPECT_THROW(
    sensors::parse_sensor_configuration_text(partial_target), std::invalid_argument);

  const auto admitted_without_values = replace_once(
    baseline(), "    target_admitted: true", "    target_admitted: false");
  EXPECT_THROW(
    sensors::parse_sensor_configuration_text(admitted_without_values), std::invalid_argument);

  const auto precision_without_field_evidence = replace_once(
    baseline(), "    evidence_status: field_accepted",
    "    evidence_status: target_admitted_extrinsic_revalidation_required");
  EXPECT_THROW(
    sensors::parse_sensor_configuration_text(precision_without_field_evidence),
    std::invalid_argument);

  const auto pointcloud_without_pipeline = replace_once(
    baseline(), "    enabled: true\n  frame_id: d435i_link",
    "    enabled: false\n  frame_id: d435i_link");
  EXPECT_THROW(
    sensors::parse_sensor_configuration_text(pointcloud_without_pipeline),
    std::invalid_argument);

  const auto pipeline_without_dependencies = replace_once(
    baseline(), "    enabled: true\n    camera_namespace: forklift",
    "    enabled: false\n    camera_namespace: forklift");
  EXPECT_THROW(
    sensors::parse_sensor_configuration_text(pipeline_without_dependencies),
    std::invalid_argument);
}

TEST(SensorConfig, RejectsOleiLocalizationRoleExpansion)
{
  const auto input = replace_once(baseline(), "localization_source: false", "localization_source: true");
  EXPECT_THROW(sensors::parse_sensor_configuration_text(input), std::invalid_argument);
}

TEST(SensorConfig, RejectsUnreviewedOleiProtocolValues)
{
  auto version = replace_once(baseline(), "    version: 2", "    version: 3");
  EXPECT_THROW(sensors::parse_sensor_configuration_text(version), std::invalid_argument);

  auto rpm = replace_once(
    baseline(), "    scan_frequency_rpm: 900", "    scan_frequency_rpm: 600");
  EXPECT_THROW(sensors::parse_sensor_configuration_text(rpm), std::invalid_argument);

  auto zero_rpm_tolerance = replace_once(
    baseline(), "    scan_frequency_tolerance_rpm: 15",
    "    scan_frequency_tolerance_rpm: 0");
  EXPECT_THROW(
    sensors::parse_sensor_configuration_text(zero_rpm_tolerance), std::invalid_argument);

  auto excessive_rpm_tolerance = replace_once(
    baseline(), "    scan_frequency_tolerance_rpm: 15",
    "    scan_frequency_tolerance_rpm: 16");
  EXPECT_THROW(
    sensors::parse_sensor_configuration_text(excessive_rpm_tolerance), std::invalid_argument);

  auto point_count = replace_once(
    baseline(), "    points_per_scan: 1800", "    points_per_scan: 1350");
  EXPECT_THROW(sensors::parse_sensor_configuration_text(point_count), std::invalid_argument);

  auto range = replace_once(
    baseline(), "    range_max_m: 10.0", "    range_max_m: 20.0");
  EXPECT_THROW(sensors::parse_sensor_configuration_text(range), std::invalid_argument);

  auto timestamp = replace_once(
    baseline(), "    timestamp_mode: uptime_ms", "    timestamp_mode: ntp64");
  EXPECT_THROW(sensors::parse_sensor_configuration_text(timestamp), std::invalid_argument);
}

TEST(SensorConfig, RejectsUnsafeOleiUdpRuntimeAndDuplicateHealthTopics)
{
  auto zero_poll = replace_once(
    baseline(), "    poll_period_ms: 5", "    poll_period_ms: 0");
  EXPECT_THROW(sensors::parse_sensor_configuration_text(zero_poll), std::invalid_argument);

  auto unbounded_budget = replace_once(
    baseline(), "    max_datagrams_per_sensor_cycle: 8",
    "    max_datagrams_per_sensor_cycle: 65");
  EXPECT_THROW(
    sensors::parse_sensor_configuration_text(unbounded_budget), std::invalid_argument);

  auto slow_poll = replace_once(
    baseline(), "    poll_period_ms: 5", "    poll_period_ms: 300");
  EXPECT_THROW(sensors::parse_sensor_configuration_text(slow_poll), std::invalid_argument);

  auto duplicate_health = replace_once(
    baseline(), "/forklift/olei/front_right/health",
    "/forklift/olei/front_left/health");
  EXPECT_THROW(
    sensors::parse_sensor_configuration_text(duplicate_health), std::invalid_argument);
}

TEST(SensorConfig, RejectsDuplicateDeviceAndDestinationPort)
{
  auto duplicate_ip = replace_once(baseline(), "device_ip: 192.168.0.16", "device_ip: 192.168.0.17");
  EXPECT_THROW(sensors::parse_sensor_configuration_text(duplicate_ip), std::invalid_argument);

  auto duplicate_port = replace_once(baseline(), "destination_port: 2371", "destination_port: 2370");
  EXPECT_THROW(sensors::parse_sensor_configuration_text(duplicate_port), std::invalid_argument);
}

TEST(SensorConfig, RejectsDuplicateFrameAndTopic)
{
  auto duplicate_frame = replace_once(baseline(), "frame_id: olei_front_right", "frame_id: olei_front_left");
  EXPECT_THROW(sensors::parse_sensor_configuration_text(duplicate_frame), std::invalid_argument);

  auto duplicate_topic = replace_once(
    baseline(), "/forklift/olei/front_right/scan", "/forklift/olei/front_left/scan");
  EXPECT_THROW(sensors::parse_sensor_configuration_text(duplicate_topic), std::invalid_argument);
}

TEST(SensorConfig, RejectsDuplicateRuntimeFrameAndTopicAcrossSensorTypes)
{
  auto duplicate_frame = replace_once(baseline(), "frame_id: imu_link", "frame_id: c32_link");
  EXPECT_THROW(sensors::parse_sensor_configuration_text(duplicate_frame), std::invalid_argument);

  auto duplicate_topic = replace_once(
    baseline(), "conditioned_topic: /imu/h30_conditioned", "conditioned_topic: /scan");
  EXPECT_THROW(sensors::parse_sensor_configuration_text(duplicate_topic), std::invalid_argument);
}

TEST(SensorConfig, RejectsInvertedC32ProjectionIntervals)
{
  auto height = replace_once(baseline(), "max_height_m: 2.10", "max_height_m: 0.05");
  EXPECT_THROW(sensors::parse_sensor_configuration_text(height), std::invalid_argument);

  auto range = replace_once(baseline(), "range_max_m: 30.0", "range_max_m: 0.10");
  EXPECT_THROW(sensors::parse_sensor_configuration_text(range), std::invalid_argument);

  auto angles = replace_once(
    baseline(), "angle_max_rad: 3.141592653589793", "angle_max_rad: -3.2");
  EXPECT_THROW(sensors::parse_sensor_configuration_text(angles), std::invalid_argument);

  auto timing = replace_once(
    baseline(), "transform_tolerance_s: 0.05", "transform_tolerance_s: 0.11");
  EXPECT_THROW(sensors::parse_sensor_configuration_text(timing), std::invalid_argument);

  auto increment = replace_once(
    baseline(), "angle_increment_rad: 0.003490658503988659", "angle_increment_rad: 0.0");
  EXPECT_THROW(sensors::parse_sensor_configuration_text(increment), std::invalid_argument);
}

TEST(SensorConfig, AcceptsSafeC32FieldValuesWithoutSourceMirrors)
{
  auto input = baseline();
  input = replace_once(input, "  device_ip: 192.168.0.100", "  device_ip: 192.168.0.101");
  input = replace_once(input, "  msop_port: 2368", "  msop_port: 2468");
  input = replace_once(input, "  difop_port: 2369", "  difop_port: 2469");
  input = replace_once(input, "  frame_id: c32_link", "  frame_id: reviewed_c32_link");
  input = replace_once(
    input, "  raw_pointcloud_topic: /point_cloud_raw",
    "  raw_pointcloud_topic: /reviewed/c32/raw");
  input = replace_once(input, "    packet_rate: 1695.0", "    packet_rate: 1700.0");
  input = replace_once(input, "    group_ip: 224.1.1.2", "    group_ip: 192.168.0.250");
  input = replace_once(input, "    min_range: 0.15", "    min_range: 0.20");
  input = replace_once(input, "    max_range: 200.0", "    max_range: 180.0");
  input = replace_once(
    input, "    horizontal_angle_resolution: 0.18",
    "    horizontal_angle_resolution: 0.20");

  const auto parsed = sensors::parse_sensor_configuration_text(input);
  EXPECT_EQ(parsed.c32.network.device_ip, "192.168.0.101");
  EXPECT_EQ(parsed.c32.network.destination_ports[0], 2468U);
  EXPECT_EQ(parsed.c32.network.destination_ports[1], 2469U);
  EXPECT_EQ(parsed.c32.frame_id, "reviewed_c32_link");
  EXPECT_EQ(parsed.c32.raw_pointcloud_topic, "/reviewed/c32/raw");
  EXPECT_DOUBLE_EQ(parsed.c32.driver_runtime.packet_rate, 1700.0);
  EXPECT_EQ(parsed.c32.driver_runtime.group_ip, "192.168.0.250");
  EXPECT_DOUBLE_EQ(parsed.c32.driver_runtime.min_range, 0.20);
  EXPECT_DOUBLE_EQ(parsed.c32.driver_runtime.max_range, 180.0);
  EXPECT_DOUBLE_EQ(parsed.c32.driver_runtime.horizontal_angle_resolution, 0.20);
}

TEST(SensorConfig, RejectsIncompatibleC32DriverRuntime)
{
  auto pcap = replace_once(baseline(), "    pcap: \"\"", "    pcap: /tmp/input.pcap");
  EXPECT_THROW(sensors::parse_sensor_configuration_text(pcap), std::invalid_argument);

  auto wrong_time = replace_once(
    baseline(), "    use_first_point_time: true", "    use_first_point_time: false");
  EXPECT_THROW(sensors::parse_sensor_configuration_text(wrong_time), std::invalid_argument);

  auto transformed = replace_once(
    baseline(), "    yaw: 0.0", "    yaw: 1.5707963267948966");
  EXPECT_THROW(sensors::parse_sensor_configuration_text(transformed), std::invalid_argument);

  auto duplicate_scan = replace_once(
    baseline(), "    publish_scan: false", "    publish_scan: true");
  EXPECT_THROW(sensors::parse_sensor_configuration_text(duplicate_scan), std::invalid_argument);

  auto zero_packet_rate = replace_once(
    baseline(), "    packet_rate: 1695.0", "    packet_rate: 0.0");
  EXPECT_THROW(
    sensors::parse_sensor_configuration_text(zero_packet_rate), std::invalid_argument);

  auto inverted_range = replace_once(
    baseline(), "    max_range: 200.0", "    max_range: 0.10");
  EXPECT_THROW(sensors::parse_sensor_configuration_text(inverted_range), std::invalid_argument);

  auto replay_delay = replace_once(
    baseline(), "    repeat_delay: 0.0", "    repeat_delay: 0.1");
  EXPECT_THROW(
    sensors::parse_sensor_configuration_text(replay_delay), std::invalid_argument);

  auto angle_filter = replace_once(
    baseline(), "    filter_angle_file: \"\"", "    filter_angle_file: mask.csv");
  EXPECT_THROW(
    sensors::parse_sensor_configuration_text(angle_filter), std::invalid_argument);

  auto angle_filter_bounds = replace_once(
    baseline(), "    angle_disable_min: 0", "    angle_disable_min: 15");
  EXPECT_THROW(
    sensors::parse_sensor_configuration_text(angle_filter_bounds), std::invalid_argument);

  auto multi_scan_mode = replace_once(
    baseline(), "    scan_num: 0", "    scan_num: 2");
  EXPECT_THROW(
    sensors::parse_sensor_configuration_text(multi_scan_mode), std::invalid_argument);

  auto invalid_resolution = replace_once(
    baseline(), "    horizontal_angle_resolution: 0.18",
    "    horizontal_angle_resolution: 361.0");
  EXPECT_THROW(
    sensors::parse_sensor_configuration_text(invalid_resolution), std::invalid_argument);

  auto multicast_mode = replace_once(
    baseline(), "    add_multicast: false", "    add_multicast: true");
  EXPECT_THROW(
    sensors::parse_sensor_configuration_text(multicast_mode), std::invalid_argument);
}

TEST(SensorConfig, RejectsUnstableH30SerialAndUnverifiedBaud)
{
  auto serial = replace_once(
    baseline(),
    "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B32028277-if00",
    "/dev/ttyUSB0");
  EXPECT_THROW(sensors::parse_sensor_configuration_text(serial), std::invalid_argument);

  auto baud = replace_once(baseline(), "baud_rate: 460800", "baud_rate: 115200");
  EXPECT_THROW(sensors::parse_sensor_configuration_text(baud), std::invalid_argument);
}

TEST(SensorConfig, RejectsUnsafeH30SerialRuntimeContract)
{
  auto parity = replace_once(baseline(), "    parity: none", "    parity: even");
  EXPECT_THROW(sensors::parse_sensor_configuration_text(parity), std::invalid_argument);

  auto zero_budget = replace_once(
    baseline(), "    max_read_bytes_per_cycle: 512", "    max_read_bytes_per_cycle: 0");
  EXPECT_THROW(sensors::parse_sensor_configuration_text(zero_budget), std::invalid_argument);

  auto invalid_rate = replace_once(
    baseline(), "    expected_rate_hz: 200.0", "    expected_rate_hz: 0.0");
  EXPECT_THROW(sensors::parse_sensor_configuration_text(invalid_rate), std::invalid_argument);

  auto invalid_lease = replace_once(
    baseline(), "    source_timeout_s: 3.0", "    source_timeout_s: 31.0");
  EXPECT_THROW(sensors::parse_sensor_configuration_text(invalid_lease), std::invalid_argument);

  auto zero_lease = replace_once(
    baseline(), "    source_timeout_s: 3.0", "    source_timeout_s: 0.0");
  EXPECT_THROW(sensors::parse_sensor_configuration_text(zero_lease), std::invalid_argument);
}

TEST(SensorConfig, RejectsRemovingEvidenceBeneathAdmittedPrecisionDocking)
{
  auto unlocked = replace_once(
    baseline(), "extrinsic_status: field_revalidated_for_precision_use",
    "extrinsic_status: revalidation_required_before_precision_use");
  EXPECT_THROW(sensors::parse_sensor_configuration_text(unlocked), std::invalid_argument);
}

TEST(SensorConfig, KeepsD435iUsbRuntimeIdentifiedAndPipelineBound)
{
  auto enabled_without_serial = replace_once(
    baseline(), "    serial_no: \"348122072227\"", "    serial_no: \"\"");
  EXPECT_THROW(
    sensors::parse_sensor_configuration_text(enabled_without_serial),
    std::invalid_argument);

  auto duplicated_frame = replace_once(
    baseline(), "    base_frame_id: link", "    base_frame_id: d435i_link");
  EXPECT_THROW(
    sensors::parse_sensor_configuration_text(duplicated_frame),
    std::invalid_argument);

  auto pointcloud = replace_once(
    baseline(), "    enabled: true\n  frame_id: d435i_link",
    "    enabled: false\n  frame_id: d435i_link");
  EXPECT_THROW(sensors::parse_sensor_configuration_text(pointcloud), std::invalid_argument);
}

TEST(SensorConfig, RejectsUnsafeD435iPrecisionObservationContract)
{
  auto frame = replace_once(
    baseline(), "expected_frame_id: base_footprint", "expected_frame_id: d435i_link");
  EXPECT_THROW(sensors::parse_sensor_configuration_text(frame), std::invalid_argument);

  auto timeout = replace_once(
    baseline(), "source_timeout_s: 0.60", "source_timeout_s: 0.0");
  EXPECT_THROW(sensors::parse_sensor_configuration_text(timeout), std::invalid_argument);

  auto status = replace_once(
    baseline(),
    "field_accepted",
    "production_validated");
  EXPECT_THROW(sensors::parse_sensor_configuration_text(status), std::invalid_argument);
}

TEST(SensorConfig, RejectsNetworkAndThresholdContradictions)
{
  auto wrong_destination = replace_once(
    baseline(), "destination_ip: 192.168.0.3", "destination_ip: 192.168.0.4");
  EXPECT_THROW(sensors::parse_sensor_configuration_text(wrong_destination), std::invalid_argument);

  auto no_hysteresis = replace_once(baseline(), "resume_distance_m: 0.60", "resume_distance_m: 0.40");
  EXPECT_THROW(sensors::parse_sensor_configuration_text(no_hysteresis), std::invalid_argument);
}

TEST(SensorConfig, RejectsUnknownFieldsAndNonFiniteExtrinsics)
{
  auto unknown = replace_once(baseline(), "  frame_id: c32_link", "  frame_id: c32_link\n  typo_field: 1");
  EXPECT_THROW(sensors::parse_sensor_configuration_text(unknown), std::invalid_argument);

  auto invalid_pose = replace_once(
    baseline(), "base_xyz_m: [0.905497, 0.0, 2.279047]", "base_xyz_m: [.nan, 0.0, 2.279047]");
  EXPECT_THROW(sensors::parse_sensor_configuration_text(invalid_pose), std::invalid_argument);
}

TEST(SensorConfig, RejectsInvalidBringupLifecycleService)
{
  const auto relative = replace_once(
    baseline(), "/forklift_sensors_runtime/change_state", "forklift_sensors_runtime/change_state");
  EXPECT_THROW(
    sensors::parse_sensor_configuration_text(relative), std::invalid_argument);

  const auto wrong_service_kind = replace_once(
    baseline(), "/forklift_sensors_runtime/change_state", "/forklift_sensors_runtime/get_state");
  EXPECT_THROW(
    sensors::parse_sensor_configuration_text(wrong_service_kind), std::invalid_argument);

  const auto unknown = replace_once(
    baseline(),
    "  lifecycle_change_state_service: /forklift_sensors_runtime/change_state",
    "  lifecycle_change_state_service: /forklift_sensors_runtime/change_state\n  guessed: true");
  EXPECT_THROW(
    sensors::parse_sensor_configuration_text(unknown), std::invalid_argument);
}

}  // namespace

TEST(SensorConfig, RejectsContradictoryGroundFitAndAliasedOutputs)
{
  EXPECT_THROW(sensors::parse_sensor_configuration_text(replace_once(
      baseline(), "sample_limit: 2048", "sample_limit: 2")), std::invalid_argument);
  EXPECT_THROW(sensors::parse_sensor_configuration_text(replace_once(
      baseline(), "removal_distance_m: 0.04", "removal_distance_m: 0.01")), std::invalid_argument);
  EXPECT_THROW(sensors::parse_sensor_configuration_text(replace_once(
      baseline(), "output_topic: /point_cloud_scan_filtered", "output_topic: /imu/data_raw")),
    std::invalid_argument);
}
