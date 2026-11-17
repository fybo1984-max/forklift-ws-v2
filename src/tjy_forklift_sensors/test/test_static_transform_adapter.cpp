#include <set>
#include <string>

#include <gtest/gtest.h>

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_sensors/sensor_config.hpp"
#include "tjy_forklift_sensors/static_transform_adapter.hpp"

namespace sensors = tjy_forklift_sensors;

TEST(StaticTransformAdapter, UsesOnlyReviewedYamlFramesAndExtrinsics)
{
  const auto vehicle = tjy_forklift_config::parse_vehicle_configuration_file(
    TJY_VEHICLE_CONFIG_PATH);
  const auto configuration = sensors::parse_sensor_configuration_file(
    TJY_SENSOR_CONFIG_PATH);
  builtin_interfaces::msg::Time stamp;
  stamp.sec = 42;
  stamp.nanosec = 17U;

  const auto transforms = sensors::make_static_transforms(
    vehicle.base_frame, configuration.static_transforms, stamp);
  ASSERT_EQ(transforms.size(), 7U);
  std::set<std::string> children;
  for (const auto & transform : transforms) {
    EXPECT_EQ(transform.header.frame_id, "base_footprint");
    EXPECT_EQ(transform.header.stamp, stamp);
    EXPECT_TRUE(children.emplace(transform.child_frame_id).second);
  }
  EXPECT_EQ(
    children,
    std::set<std::string>({
      "c32_ground_scan", "c32_link", "d435i_link", "imu_link", "olei_fork",
      "olei_front_left", "olei_front_right"}));
  EXPECT_DOUBLE_EQ(transforms.front().transform.translation.x, 0.905497);
}

TEST(StaticTransformAdapter, RejectsDuplicateOrInvalidFrameTopology)
{
  const builtin_interfaces::msg::Time stamp;
  const sensors::StaticTransformSpec valid{
    "sensor_link", {{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}}};
  EXPECT_THROW(
    sensors::make_static_transforms("/base", {valid}, stamp),
    std::invalid_argument);
  EXPECT_THROW(
    sensors::make_static_transforms("base_footprint", {valid, valid}, stamp),
    std::invalid_argument);
  auto same_as_parent = valid;
  same_as_parent.child_frame = "base_footprint";
  EXPECT_THROW(
    sensors::make_static_transforms("base_footprint", {same_as_parent}, stamp),
    std::invalid_argument);
}
