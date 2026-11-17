#include <chrono>
#include <cmath>
#include <stdexcept>

#include <gtest/gtest.h>
#include <lifecycle_msgs/msg/state.hpp>

#include "tjy_forklift_localization/localization_runtime_lifecycle_node.hpp"

namespace localization = tjy_forklift_localization;
using namespace std::chrono_literals;

namespace
{

localization::CartographerTrajectoryStartConfig valid_trajectory_start()
{
  localization::CartographerTrajectoryStartConfig output;
  output.service_name = "/start_trajectory";
  output.configuration_directory = "/tmp/cartographer-config";
  output.configuration_basename = "forklift.lua";
  output.tracking_x_m = 1.25;
  output.tracking_y_m = -2.5;
  output.tracking_z_m = 0.0;
  output.tracking_yaw_rad = 0.5;
  output.relative_to_trajectory_id = 0;
  return output;
}

}  // namespace

TEST(LocalizationReadinessRos, BuildsSeededOfficialStartTrajectoryRequest)
{
  const auto config = valid_trajectory_start();
  EXPECT_NO_THROW(localization::validate_cartographer_trajectory_start_config(config));
  const auto request = localization::make_cartographer_start_trajectory_request(config);
  EXPECT_TRUE(request.use_initial_pose);
  EXPECT_EQ(request.configuration_directory, config.configuration_directory);
  EXPECT_EQ(request.configuration_basename, config.configuration_basename);
  EXPECT_EQ(request.relative_to_trajectory_id, 0);
  EXPECT_DOUBLE_EQ(request.initial_pose.position.x, config.tracking_x_m);
  EXPECT_DOUBLE_EQ(request.initial_pose.position.y, config.tracking_y_m);
  EXPECT_DOUBLE_EQ(request.initial_pose.position.z, 0.0);
  EXPECT_NEAR(request.initial_pose.orientation.z, std::sin(0.25), 1.0e-12);
  EXPECT_NEAR(request.initial_pose.orientation.w, std::cos(0.25), 1.0e-12);

  auto invalid = config;
  invalid.relative_to_trajectory_id = -1;
  EXPECT_THROW(
    localization::make_cartographer_start_trajectory_request(invalid),
    std::invalid_argument);
}

TEST(LocalizationReadinessRos, ValidatesPublisherContract)
{
  localization::LocalizationReadinessNodeConfig valid;
  valid.topic = "/forklift/bringup/readiness";
  valid.heartbeat_period = 150ms;
  valid.gate_level = localization::LocalizationReadinessGateLevel::kOfflineAccepted;
  EXPECT_NO_THROW(localization::validate_localization_readiness_node_config(valid));

  auto invalid = valid;
  invalid.topic = "relative/readiness";
  EXPECT_THROW(
    localization::validate_localization_readiness_node_config(invalid),
    std::invalid_argument);
  invalid = valid;
  invalid.gate_level = localization::LocalizationReadinessGateLevel::kMissing;
  EXPECT_THROW(
    localization::validate_localization_readiness_node_config(invalid),
    std::invalid_argument);
}

TEST(LocalizationReadinessRos, RuntimeStateComesFromLifecycleState)
{
  using LifecycleState = lifecycle_msgs::msg::State;
  EXPECT_EQ(
    localization::localization_runtime_state_from_lifecycle(
      LifecycleState::PRIMARY_STATE_UNCONFIGURED),
    localization::LocalizationReadinessRuntimeState::kUnconfigured);
  EXPECT_EQ(
    localization::localization_runtime_state_from_lifecycle(
      LifecycleState::PRIMARY_STATE_INACTIVE),
    localization::LocalizationReadinessRuntimeState::kInactive);
  EXPECT_EQ(
    localization::localization_runtime_state_from_lifecycle(
      LifecycleState::PRIMARY_STATE_ACTIVE),
    localization::LocalizationReadinessRuntimeState::kActive);
  EXPECT_EQ(
    localization::localization_runtime_state_from_lifecycle(
      LifecycleState::PRIMARY_STATE_FINALIZED),
    localization::LocalizationReadinessRuntimeState::kFault);
  EXPECT_EQ(
    localization::localization_runtime_state_from_lifecycle(
      LifecycleState::TRANSITION_STATE_ACTIVATING),
    localization::LocalizationReadinessRuntimeState::kUnknown);
}

TEST(LocalizationReadinessRos, MessageCannotClaimOwnerEvidence)
{
  localization::LocalizationReadinessReport report;
  report.gate_level = localization::LocalizationReadinessGateLevel::kOfflineAccepted;
  report.runtime_state = localization::LocalizationReadinessRuntimeState::kActive;
  report.healthy = true;
  report.hold_heartbeat_confirmed = true;
  report.feedback_fresh = true;
  report.evidence_revision = 42U;
  builtin_interfaces::msg::Time stamp;
  stamp.sec = 12;
  stamp.nanosec = 34U;

  const auto message = localization::make_localization_readiness_message(report, stamp);
  EXPECT_EQ(message.module, message.MODULE_LOCALIZATION);
  EXPECT_EQ(message.gate_level, message.GATE_OFFLINE_ACCEPTED);
  EXPECT_EQ(message.runtime_state, message.STATE_ACTIVE);
  EXPECT_TRUE(message.healthy);
  EXPECT_FALSE(message.hold_heartbeat_confirmed);
  EXPECT_FALSE(message.feedback_fresh);
  EXPECT_EQ(message.evidence_revision, 42U);
  EXPECT_EQ(message.header.stamp.sec, 12);
  EXPECT_EQ(message.header.stamp.nanosec, 34U);
}
