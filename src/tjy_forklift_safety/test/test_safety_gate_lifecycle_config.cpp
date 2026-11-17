#include <chrono>
#include <stdexcept>

#include <gtest/gtest.h>

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_safety/safety_gate_lifecycle_node.hpp"
#include "tjy_forklift_sensors/sensor_config.hpp"

namespace safety = tjy_forklift_safety;

TEST(SafetyGateLifecycleConfig, DerivesEveryTopicAndLeaseFromAuthoritativeYaml)
{
  const auto vehicle = tjy_forklift_config::parse_vehicle_configuration_file(
    TJY_VEHICLE_CONFIG_PATH);
  const auto sensors = tjy_forklift_sensors::parse_sensor_configuration_file(
    TJY_SENSOR_CONFIG_PATH);
  const auto mission = tjy_forklift_config::parse_mission_configuration_file(
    TJY_MISSION_CONFIG_PATH);
  const auto config = safety::make_safety_gate_node_config(vehicle, sensors, mission);

  EXPECT_EQ(config.base_frame, "base_footprint");
  EXPECT_EQ(config.safety_gate_topic, "/forklift/safety/gate");
  EXPECT_EQ(config.safety_context_topic, "/forklift/safety/context");
  EXPECT_EQ(config.hardware_feedback_topic, "/forklift/hardware/feedback");
  EXPECT_EQ(config.mission_load_state_topic, "/forklift/mission/load_state");
  EXPECT_EQ(
    config.target_pallet_observation_topic,
    "/forklift/perception/pallet_face_observation");
  EXPECT_TRUE(config.olei_collision_enabled);
  EXPECT_EQ(config.olei_health_topics[0], "/forklift/olei/front_left/health");
  EXPECT_EQ(config.olei_health_topics[1], "/forklift/olei/front_right/health");
  EXPECT_EQ(config.olei_health_topics[2], "/forklift/olei/fork/health");
  EXPECT_EQ(config.context_timeout, std::chrono::milliseconds(250));
  EXPECT_EQ(config.hardware_feedback_timeout, std::chrono::milliseconds(500));
  EXPECT_EQ(config.stationary_confirmation_duration, std::chrono::milliseconds(500));
  EXPECT_EQ(config.heartbeat_period, std::chrono::milliseconds(125));
}
TEST(SafetyGateLifecycleConfig, RejectsAliasedTopicsAndIncompleteOleiSet)
{
  auto vehicle = tjy_forklift_config::parse_vehicle_configuration_file(
    TJY_VEHICLE_CONFIG_PATH);
  auto sensors = tjy_forklift_sensors::parse_sensor_configuration_file(
    TJY_SENSOR_CONFIG_PATH);
  const auto mission = tjy_forklift_config::parse_mission_configuration_file(
    TJY_MISSION_CONFIG_PATH);
  vehicle.can.owner_ros.safety_context_topic =
    vehicle.can.owner_ros.safety_gate_topic;
  EXPECT_THROW(
    static_cast<void>(safety::make_safety_gate_node_config(vehicle, sensors, mission)),
    std::invalid_argument);

  vehicle = tjy_forklift_config::parse_vehicle_configuration_file(
    TJY_VEHICLE_CONFIG_PATH);
  sensors.olei_near_field.sensors.pop_back();
  EXPECT_THROW(
    static_cast<void>(safety::make_safety_gate_node_config(vehicle, sensors, mission)),
    std::invalid_argument);
}
