#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <vector>

#include <gtest/gtest.h>
#include <sensor_msgs/msg/point_field.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_sensors/c32_self_filter.hpp"
#include "tjy_forklift_sensors/sensor_config.hpp"

namespace sensors = tjy_forklift_sensors;
namespace interfaces = tjy_forklift_interfaces::msg;

using namespace std::chrono_literals;

namespace
{

struct TestPoint
{
  float x;
  float y;
  float z;
  float intensity;
};

sensor_msgs::msg::PointCloud2 cloud_from(const std::vector<TestPoint> & points)
{
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.stamp.sec = 42;
  cloud.header.stamp.nanosec = 123U;
  cloud.header.frame_id = "c32_link";
  cloud.height = 1U;
  cloud.width = static_cast<std::uint32_t>(points.size());
  cloud.fields = {
    sensor_msgs::msg::PointField().set__name("x").set__offset(0U).set__datatype(
      sensor_msgs::msg::PointField::FLOAT32).set__count(1U),
    sensor_msgs::msg::PointField().set__name("y").set__offset(4U).set__datatype(
      sensor_msgs::msg::PointField::FLOAT32).set__count(1U),
    sensor_msgs::msg::PointField().set__name("z").set__offset(8U).set__datatype(
      sensor_msgs::msg::PointField::FLOAT32).set__count(1U),
    sensor_msgs::msg::PointField().set__name("intensity").set__offset(12U).set__datatype(
      sensor_msgs::msg::PointField::FLOAT32).set__count(1U)};
  cloud.is_bigendian = false;
  cloud.point_step = sizeof(TestPoint);
  cloud.row_step = cloud.width * cloud.point_step;
  cloud.is_dense = true;
  cloud.data.resize(cloud.row_step);
  std::memcpy(cloud.data.data(), points.data(), cloud.data.size());
  return cloud;
}

TestPoint point_at(const sensor_msgs::msg::PointCloud2 & cloud, std::size_t index)
{
  TestPoint point{};
  std::memcpy(&point, cloud.data.data() + index * cloud.point_step, sizeof(point));
  return point;
}

sensors::C32SelfFilterConfig authoritative_config()
{
  const auto sensor_configuration =
    sensors::parse_sensor_configuration_file(TJY_SENSOR_CONFIG_PATH);
  const auto vehicle_configuration =
    tjy_forklift_config::parse_vehicle_configuration_file(TJY_VEHICLE_CONFIG_PATH);
  return sensors::make_c32_self_filter_config(
    sensor_configuration, vehicle_configuration);
}

interfaces::MissionLoadState load_message(
  std::uint64_t epoch, std::uint64_t revision, std::uint8_t state)
{
  interfaces::MissionLoadState message;
  message.header.frame_id = "base_footprint";
  message.task_epoch = epoch;
  message.mission_revision = revision;
  message.load_state = state;
  return message;
}

sensors::C32SelfFilterConfig identity_geometry_config()
{
  auto config = authoritative_config();
  config.c32_to_base.xyz_m = {0.0, 0.0, 0.0};
  config.c32_to_base.rpy_rad = {0.0, 0.0, 0.0};
  config.empty_footprint = {
    {-0.5, -0.5}, {-0.5, 0.5}, {0.5, 0.5}, {0.5, -0.5}};
  config.loaded_footprint = {
    {-0.7, -0.7}, {-0.7, 0.7}, {0.5, 0.7}, {0.5, -0.7}};
  config.margin_m = 0.05;
  return config;
}

}  // namespace

TEST(C32SelfFilter, ConfigurationUsesBothAuthoritativeVehiclePolygonsAndOwnerLease)
{
  const auto config = authoritative_config();
  EXPECT_EQ(config.base_frame_id, "base_footprint");
  EXPECT_EQ(config.mission_load_state_topic, "/forklift/mission/load_state");
  ASSERT_EQ(config.empty_footprint.size(), 4U);
  ASSERT_EQ(config.loaded_footprint.size(), 4U);
  EXPECT_DOUBLE_EQ(config.empty_footprint.front().x_m, -0.502647);
  EXPECT_DOUBLE_EQ(config.loaded_footprint.front().x_m, -0.702647);
  EXPECT_DOUBLE_EQ(config.loaded_footprint.front().y_m, -0.68);
  EXPECT_DOUBLE_EQ(config.margin_m, 0.05);
  EXPECT_EQ(config.load_state_timeout, 250ms);
}

TEST(C32SelfFilter, MissionLoadInboxRequiresFreshAuthoritativeEvidence)
{
  sensors::C32MissionLoadInbox inbox("base_footprint", 250ms);
  const auto start = sensors::C32MissionLoadInbox::TimePoint{};

  auto decision = inbox.evaluate(start);
  EXPECT_FALSE(decision.authoritative());
  EXPECT_EQ(decision.profile, sensors::C32LoadProfile::kConservativeEmpty);

  ASSERT_TRUE(inbox.observe(
      load_message(1U, 0U, interfaces::MissionLoadState::LOAD_EMPTY), start));
  decision = inbox.evaluate(start + 249ms);
  EXPECT_TRUE(decision.authoritative());
  EXPECT_EQ(decision.profile, sensors::C32LoadProfile::kAuthoritativeEmpty);

  decision = inbox.evaluate(start + 250ms);
  EXPECT_FALSE(decision.authoritative());
  EXPECT_EQ(decision.profile, sensors::C32LoadProfile::kConservativeEmpty);

  ASSERT_TRUE(inbox.observe(
      load_message(1U, 1U, interfaces::MissionLoadState::LOAD_LOADED),
      start + 251ms));
  decision = inbox.evaluate(start + 251ms);
  EXPECT_TRUE(decision.authoritative());
  EXPECT_EQ(decision.profile, sensors::C32LoadProfile::kAuthoritativeLoaded);
}

TEST(C32SelfFilter, InvalidOrContradictoryLoadEvidenceImmediatelyFallsBackToEmpty)
{
  sensors::C32MissionLoadInbox inbox("base_footprint", 250ms);
  const auto start = sensors::C32MissionLoadInbox::TimePoint{};
  ASSERT_TRUE(inbox.observe(
      load_message(3U, 5U, interfaces::MissionLoadState::LOAD_LOADED), start));

  auto unknown = load_message(3U, 6U, interfaces::MissionLoadState::LOAD_UNKNOWN);
  EXPECT_FALSE(inbox.observe(unknown, start + 1ms));
  EXPECT_EQ(
    inbox.evaluate(start + 1ms).profile,
    sensors::C32LoadProfile::kConservativeEmpty);

  ASSERT_TRUE(inbox.observe(
      load_message(4U, 0U, interfaces::MissionLoadState::LOAD_LOADED),
      start + 2ms));
  EXPECT_FALSE(inbox.observe(
      load_message(4U, 0U, interfaces::MissionLoadState::LOAD_EMPTY),
      start + 3ms));
  EXPECT_EQ(
    inbox.evaluate(start + 3ms).profile,
    sensors::C32LoadProfile::kConservativeEmpty);

  // 同一epoch即使revision变大也不能在矛盾后重新扩大过滤区。
  EXPECT_FALSE(inbox.observe(
      load_message(4U, 1U, interfaces::MissionLoadState::LOAD_LOADED),
      start + 4ms));
  EXPECT_EQ(
    inbox.evaluate(start + 4ms).profile,
    sensors::C32LoadProfile::kConservativeEmpty);

  // 只有更高任务epoch才能恢复载荷权威。
  ASSERT_TRUE(inbox.observe(
      load_message(5U, 0U, interfaces::MissionLoadState::LOAD_LOADED),
      start + 5ms));
  EXPECT_EQ(
    inbox.evaluate(start + 5ms).profile,
    sensors::C32LoadProfile::kAuthoritativeLoaded);

  ASSERT_TRUE(inbox.observe(
      load_message(5U, 2U, interfaces::MissionLoadState::LOAD_LOADED),
      start + 6ms));
  EXPECT_FALSE(inbox.observe(
      load_message(5U, 1U, interfaces::MissionLoadState::LOAD_LOADED),
      start + 7ms));
  EXPECT_FALSE(inbox.observe(
      load_message(5U, 3U, interfaces::MissionLoadState::LOAD_LOADED),
      start + 8ms));
  EXPECT_EQ(
    inbox.evaluate(start + 8ms).profile,
    sensors::C32LoadProfile::kConservativeEmpty);

  ASSERT_TRUE(inbox.observe(
      load_message(6U, 0U, interfaces::MissionLoadState::LOAD_LOADED),
      start + 9ms));
  EXPECT_EQ(
    inbox.evaluate(start + 9ms).profile,
    sensors::C32LoadProfile::kAuthoritativeLoaded);

  auto wrong_frame = load_message(7U, 0U, interfaces::MissionLoadState::LOAD_LOADED);
  wrong_frame.header.frame_id = "map";
  EXPECT_FALSE(inbox.observe(wrong_frame, start + 10ms));
  EXPECT_EQ(
    inbox.evaluate(start + 10ms).profile,
    sensors::C32LoadProfile::kConservativeEmpty);
}

TEST(C32SelfFilter, LoadedProfileRemovesOnlyReviewedLoadedPolygon)
{
  const auto config = identity_geometry_config();
  const auto input = cloud_from({
    {-0.65F, 0.0F, 0.0F, 10.0F},
    {-0.76F, 0.0F, 0.0F, 20.0F}});

  const auto conservative = sensors::filter_c32_vehicle_returns(
    input, config, sensors::C32LoadProfile::kConservativeEmpty);
  ASSERT_TRUE(conservative.publishable());
  EXPECT_EQ(conservative.removed_points, 0U);
  EXPECT_EQ(conservative.cloud.width, 2U);

  const auto loaded = sensors::filter_c32_vehicle_returns(
    input, config, sensors::C32LoadProfile::kAuthoritativeLoaded);
  ASSERT_TRUE(loaded.publishable());
  EXPECT_EQ(loaded.removed_points, 1U);
  ASSERT_EQ(loaded.cloud.width, 1U);
  EXPECT_FLOAT_EQ(point_at(loaded.cloud, 0U).intensity, 20.0F);
}

TEST(C32SelfFilter, ExactPolygonAndFiveCentimetreMarginDoNotUseBoundingBox)
{
  auto config = identity_geometry_config();
  config.empty_footprint = {
    {0.0, 0.0}, {2.0, 0.0}, {2.0, 1.0},
    {1.0, 1.0}, {1.0, 2.0}, {0.0, 2.0}};
  config.margin_m = 0.05;
  const auto input = cloud_from({
    {0.5F, 0.5F, 0.0F, 10.0F},    // 多边形内部：删除。
    {1.5F, 1.5F, 0.0F, 20.0F},    // 仅在外接矩形内：保留。
    {2.049F, 0.5F, 0.0F, 30.0F},  // 边缘外49 mm：删除。
    {2.051F, 0.5F, 0.0F, 40.0F}});  // 边缘外51 mm：保留。

  const auto result = sensors::filter_c32_vehicle_returns(
    input, config, sensors::C32LoadProfile::kAuthoritativeEmpty);
  ASSERT_TRUE(result.publishable());
  EXPECT_EQ(result.removed_points, 2U);
  ASSERT_EQ(result.cloud.width, 2U);
  EXPECT_FLOAT_EQ(point_at(result.cloud, 0U).intensity, 20.0F);
  EXPECT_FLOAT_EQ(point_at(result.cloud, 1U).intensity, 40.0F);
}

TEST(C32SelfFilter, RemovesExpandedVehicleColumnAfterTransformToBase)
{
  const auto input = cloud_from({
    {0.0F, 0.0F, 0.0F, 10.0F},       // Base (0.905497, 0): vehicle return.
    {2.0F, 0.0F, 0.0F, 20.0F},       // Base y=2: retained.
    {0.0F, -0.24F, 0.0F, 30.0F},     // Base x=1.145497: inside 5 cm margin.
    {0.0F, -0.30F, 0.0F, 40.0F}});   // Base x=1.205497: retained.

  const auto result = sensors::filter_c32_vehicle_returns(input, authoritative_config());

  ASSERT_TRUE(result.publishable());
  EXPECT_EQ(result.status, sensors::C32SelfFilterStatus::kAccepted);
  EXPECT_EQ(result.removed_points, 2U);
  EXPECT_EQ(result.cloud.header, input.header);
  EXPECT_EQ(result.cloud.fields, input.fields);
  EXPECT_EQ(result.cloud.height, 1U);
  EXPECT_EQ(result.cloud.width, 2U);
  EXPECT_EQ(result.cloud.point_step, input.point_step);
  EXPECT_EQ(result.cloud.row_step, 2U * input.point_step);
  EXPECT_EQ(result.cloud.is_dense, input.is_dense);
  EXPECT_FLOAT_EQ(point_at(result.cloud, 0U).intensity, 20.0F);
  EXPECT_FLOAT_EQ(point_at(result.cloud, 1U).intensity, 40.0F);
  EXPECT_FLOAT_EQ(point_at(result.cloud, 0U).x, 2.0F);
  EXPECT_FLOAT_EQ(point_at(result.cloud, 1U).y, -0.30F);
}

TEST(C32SelfFilter, RejectsWrongFrameAndBigEndianWithoutPublishableCloud)
{
  const auto config = authoritative_config();
  auto wrong_frame = cloud_from({{2.0F, 0.0F, 0.0F, 1.0F}});
  wrong_frame.header.frame_id = "base_footprint";
  auto result = sensors::filter_c32_vehicle_returns(wrong_frame, config);
  EXPECT_FALSE(result.publishable());
  EXPECT_EQ(result.status, sensors::C32SelfFilterStatus::kFrameMismatch);
  EXPECT_TRUE(result.cloud.data.empty());

  auto big_endian = cloud_from({{2.0F, 0.0F, 0.0F, 1.0F}});
  big_endian.is_bigendian = true;
  result = sensors::filter_c32_vehicle_returns(big_endian, config);
  EXPECT_FALSE(result.publishable());
  EXPECT_EQ(result.status, sensors::C32SelfFilterStatus::kUnsupportedEndianness);
  EXPECT_TRUE(result.cloud.data.empty());
}

TEST(C32SelfFilter, RejectsMalformedCoordinateFieldsAndDimensions)
{
  const auto config = authoritative_config();
  auto wrong_type = cloud_from({{2.0F, 0.0F, 0.0F, 1.0F}});
  wrong_type.fields[2].datatype = sensor_msgs::msg::PointField::FLOAT64;
  auto result = sensors::filter_c32_vehicle_returns(wrong_type, config);
  EXPECT_FALSE(result.publishable());
  EXPECT_EQ(result.status, sensors::C32SelfFilterStatus::kMalformedLayout);

  auto overlapping = cloud_from({{2.0F, 0.0F, 0.0F, 1.0F}});
  overlapping.fields[1].offset = 2U;
  result = sensors::filter_c32_vehicle_returns(overlapping, config);
  EXPECT_FALSE(result.publishable());
  EXPECT_EQ(result.status, sensors::C32SelfFilterStatus::kMalformedLayout);

  auto truncated = cloud_from({{2.0F, 0.0F, 0.0F, 1.0F}});
  truncated.data.pop_back();
  result = sensors::filter_c32_vehicle_returns(truncated, config);
  EXPECT_FALSE(result.publishable());
  EXPECT_EQ(result.status, sensors::C32SelfFilterStatus::kMalformedLayout);
}

TEST(C32SelfFilter, RejectsAnyNonFiniteCoordinateInsteadOfPublishingPartialOutput)
{
  const auto config = authoritative_config();
  const auto input = cloud_from({
    {2.0F, 0.0F, 0.0F, 1.0F},
    {3.0F, std::numeric_limits<float>::quiet_NaN(), 0.0F, 2.0F}});
  const auto result = sensors::filter_c32_vehicle_returns(input, config);
  EXPECT_FALSE(result.publishable());
  EXPECT_EQ(result.status, sensors::C32SelfFilterStatus::kNonFiniteCoordinate);
  EXPECT_TRUE(result.cloud.data.empty());
  EXPECT_EQ(result.removed_points, 0U);
}

TEST(C32SelfFilter, RejectsInvalidGeometryAndExposesStableFailureNames)
{
  auto config = authoritative_config();
  config.margin_m = std::numeric_limits<double>::infinity();
  const auto result = sensors::filter_c32_vehicle_returns(
    cloud_from({{2.0F, 0.0F, 0.0F, 1.0F}}), config);
  EXPECT_FALSE(result.publishable());
  EXPECT_EQ(result.status, sensors::C32SelfFilterStatus::kInvalidConfiguration);
  EXPECT_STREQ(
    sensors::c32_self_filter_status_name(
      sensors::C32SelfFilterStatus::kNonFiniteCoordinate),
    "non_finite_coordinate");
}

namespace
{

sensors::ScanGroundFilterConfig ground_config()
{
  return sensors::parse_sensor_configuration_file(TJY_SENSOR_CONFIG_PATH).c32.scan_ground_filter;
}

std::vector<sensors::GroundPoint> sloped_ground(double offset = 0.003)
{
  std::vector<sensors::GroundPoint> points;
  for (int x = -30; x <= 30; ++x) {
    for (int y = -30; y <= 30; ++y) {
      const double px = 0.25 * x;
      const double py = 0.25 * y;
      if (std::hypot(px, py) < 2.0) {continue;}
      points.push_back({px, py, -0.0107 * px + 0.0124 * py + offset});
    }
  }
  return points;
}

sensor_msgs::msg::PointCloud2 cloud_in_sensor_frame(
  const std::vector<sensors::GroundPoint> & base_points,
  const sensors::C32SelfFilterConfig & config)
{
  tf2::Quaternion quaternion;
  quaternion.setRPY(
    config.c32_to_base.rpy_rad[0], config.c32_to_base.rpy_rad[1],
    config.c32_to_base.rpy_rad[2]);
  const tf2::Matrix3x3 inverse = tf2::Matrix3x3(quaternion).transpose();
  const tf2::Vector3 translation(
    config.c32_to_base.xyz_m[0], config.c32_to_base.xyz_m[1],
    config.c32_to_base.xyz_m[2]);
  std::vector<TestPoint> points;
  for (const auto & base : base_points) {
    const auto sensor = inverse * (tf2::Vector3(base[0], base[1], base[2]) - translation);
    points.push_back({
      static_cast<float>(sensor.x()), static_cast<float>(sensor.y()),
      static_cast<float>(sensor.z()), static_cast<float>(points.size())});
  }
  return cloud_from(points);
}

}  // namespace

TEST(C32ScanGroundFilter, BoundedFitRecoversSlopedFloorAmongObstaclePoints)
{
  auto points = sloped_ground();
  const auto clean = points;
  for (std::size_t index = 0; index < clean.size() / 2U; ++index) {
    auto obstacle = clean[index];
    obstacle[2] += 0.20;
    points.push_back(obstacle);
  }
  const auto plane = sensors::fit_scan_ground_plane(points, ground_config());
  ASSERT_TRUE(plane);
  EXPECT_NEAR(plane->slope_x, -0.0107, 1.0e-6);
  EXPECT_NEAR(plane->slope_y, 0.0124, 1.0e-6);
  EXPECT_NEAR(plane->offset_m, 0.003, 1.0e-6);
  const auto repeated = sensors::fit_scan_ground_plane(points, ground_config());
  ASSERT_TRUE(repeated);
  EXPECT_DOUBLE_EQ(plane->slope_x, repeated->slope_x);
}

TEST(C32ScanGroundFilter, InsufficientCoverageRaisedPlatformAndSteepPlanesAreRejected)
{
  const auto config = ground_config();
  auto points = sloped_ground();
  points.resize(config.minimum_inliers - 1U);
  EXPECT_FALSE(sensors::fit_scan_ground_plane(points, config));
  points = sloped_ground();
  points.erase(std::remove_if(points.begin(), points.end(), [](const auto & point) {
    return std::abs(point[0] - point[1]) > 0.30;
  }), points.end());
  EXPECT_FALSE(sensors::fit_scan_ground_plane(points, config));
  EXPECT_FALSE(sensors::fit_scan_ground_plane(sloped_ground(0.10), config));
  points = sloped_ground();
  for (auto & point : points) {point[2] = 0.12 * point[0];}
  EXPECT_FALSE(sensors::fit_scan_ground_plane(points, config));
}

TEST(C32ScanGroundFilter, BroadOneSidedGroundRemainsUsableNextToAWall)
{
  auto points = sloped_ground();
  points.erase(std::remove_if(points.begin(), points.end(), [](const auto & point) {
    return point[0] < 0.0 || point[1] < 0.0;
  }), points.end());
  const auto plane = sensors::fit_scan_ground_plane(points, ground_config());
  ASSERT_TRUE(plane);
  EXPECT_NEAR(plane->slope_x, -0.0107, 1.0e-6);
  EXPECT_NEAR(plane->slope_y, 0.0124, 1.0e-6);
}

TEST(C32ScanGroundFilter, InvalidFitInputsFailWithoutAPlane)
{
  auto config = ground_config();
  config.sample_limit = 0U;
  EXPECT_FALSE(sensors::fit_scan_ground_plane(sloped_ground(), config));
  config = ground_config();
  auto points = sloped_ground();
  points[0][2] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(sensors::fit_scan_ground_plane(points, config));
}

TEST(C32ScanGroundFilter, ScanBranchRemovesGroundAndRetainsEightCentimetreObstaclesByteForByte)
{
  const auto vehicle = authoritative_config();
  auto points = sloped_ground();
  const auto ground_count = points.size();
  points.push_back({4.0, 3.0, -0.0107 * 4.0 + 0.0124 * 3.0 + 0.003 + 0.08});
  points.push_back({5.0, -3.0, 1.0});
  const auto input = cloud_in_sensor_frame(points, vehicle);
  const auto original_data = input.data;
  const auto result = sensors::filter_c32_scan_ground_returns(input, vehicle, ground_config());
  ASSERT_TRUE(result.publishable());
  ASSERT_TRUE(result.ground_plane);
  EXPECT_EQ(result.removed_points, ground_count);
  EXPECT_EQ(result.cloud.width, 2U);
  EXPECT_EQ(result.cloud.header, input.header);
  EXPECT_EQ(result.cloud.fields, input.fields);
  EXPECT_EQ(result.cloud.point_step, input.point_step);
  const std::vector<std::uint8_t> expected(
    input.data.begin() + ground_count * input.point_step, input.data.end());
  EXPECT_EQ(result.cloud.data, expected);
  EXPECT_EQ(input.data, original_data);
}

TEST(C32ScanGroundFilter, FullExtrinsicRotationAndTranslationAreApplied)
{
  auto vehicle = authoritative_config();
  vehicle.c32_to_base.rpy_rad = {0.015, -0.01, 1.2};
  const auto result = sensors::filter_c32_scan_ground_returns(
    cloud_in_sensor_frame(sloped_ground(), vehicle), vehicle, ground_config());
  ASSERT_TRUE(result.ground_plane);
  EXPECT_NEAR(result.ground_plane->slope_x, -0.0107, 1.0e-6);
  EXPECT_NEAR(result.ground_plane->slope_y, 0.0124, 1.0e-6);
  EXPECT_NEAR(result.ground_plane->offset_m, 0.003, 1.0e-6);
  EXPECT_EQ(result.cloud.width, 0U);
}

TEST(C32ScanGroundFilter, NoSupportOrDisabledFilteringPreservesTheWholeInput)
{
  const auto vehicle = authoritative_config();
  auto config = ground_config();
  const auto sparse = cloud_from({{4.0F, 2.0F, -2.27F, 7.0F}});
  auto result = sensors::filter_c32_scan_ground_returns(sparse, vehicle, config);
  ASSERT_TRUE(result.publishable());
  EXPECT_FALSE(result.ground_plane);
  EXPECT_EQ(result.cloud, sparse);
  config.enabled = false;
  const auto input = cloud_in_sensor_frame(sloped_ground(), vehicle);
  result = sensors::filter_c32_scan_ground_returns(input, vehicle, config);
  EXPECT_FALSE(result.ground_plane);
  EXPECT_EQ(result.cloud, input);
}

TEST(C32ScanGroundFilter, MalformedCloudAndNonFiniteCoordinatesCannotProduceScanEvidence)
{
  const auto vehicle = authoritative_config();
  const auto config = ground_config();
  auto cloud = cloud_from({{4.0F, 2.0F, 0.0F, 1.0F}});
  cloud.row_step -= 1U;
  EXPECT_FALSE(sensors::filter_c32_scan_ground_returns(cloud, vehicle, config).publishable());
  cloud = cloud_from({{4.0F, 2.0F, std::numeric_limits<float>::quiet_NaN(), 1.0F}});
  const auto result = sensors::filter_c32_scan_ground_returns(cloud, vehicle, config);
  EXPECT_EQ(result.status, sensors::C32SelfFilterStatus::kNonFiniteCoordinate);
  EXPECT_FALSE(result.publishable());
}
