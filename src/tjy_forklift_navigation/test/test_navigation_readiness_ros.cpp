#include <chrono>

#include <gtest/gtest.h>
#include <lifecycle_msgs/msg/state.hpp>

#include "tjy_forklift_config/runtime_config.hpp"
#include "tjy_forklift_navigation/navigation_runtime_lifecycle_node.hpp"

namespace navigation = tjy_forklift_navigation;

TEST(NavigationReadinessRos, InstalledConfigUsesAcceptedGateAndTargetsAggregate)
{
  const auto runtime = tjy_forklift_config::load_runtime_configuration(
    TJY_VEHICLE_CONFIG_PATH, TJY_MISSION_CONFIG_PATH);
  const auto config = navigation::make_navigation_runtime_node_config(
    runtime.vehicle, runtime.mission);
  EXPECT_EQ(config.readiness_topic, "/forklift/bringup/readiness");
  EXPECT_EQ(
    config.gate_level,
    navigation::NavigationReadinessGateLevel::kFieldAccepted);
  EXPECT_TRUE(runtime.mission.navigation.field_acceptance_accepted);
  EXPECT_EQ(
    runtime.mission.bringup_runtime.navigation_change_state_service,
    "/forklift_navigation_runtime/change_state");
}

TEST(NavigationReadinessRos, RuntimeStateComesFromLifecycleState)
{
  using State = lifecycle_msgs::msg::State;
  EXPECT_EQ(
    navigation::navigation_runtime_state_from_lifecycle(
      State::PRIMARY_STATE_UNCONFIGURED),
    navigation::NavigationReadinessRuntimeState::kUnconfigured);
  EXPECT_EQ(
    navigation::navigation_runtime_state_from_lifecycle(
      State::PRIMARY_STATE_INACTIVE),
    navigation::NavigationReadinessRuntimeState::kInactive);
  EXPECT_EQ(
    navigation::navigation_runtime_state_from_lifecycle(
      State::PRIMARY_STATE_ACTIVE),
    navigation::NavigationReadinessRuntimeState::kActive);
  EXPECT_EQ(
    navigation::navigation_runtime_state_from_lifecycle(
      State::PRIMARY_STATE_FINALIZED),
    navigation::NavigationReadinessRuntimeState::kFault);
  EXPECT_EQ(
    navigation::navigation_runtime_state_from_lifecycle(
      State::TRANSITION_STATE_ACTIVATING),
    navigation::NavigationReadinessRuntimeState::kUnknown);
}

TEST(NavigationReadinessRos, KeepoutAddsBothChildrenWithoutChangingIntentIdentity)
{
  auto runtime = tjy_forklift_config::load_runtime_configuration(
    TJY_VEHICLE_CONFIG_PATH, TJY_MISSION_CONFIG_PATH);
  runtime.mission.navigation.keepout.enabled = true;
  const auto config = navigation::make_navigation_runtime_node_config(
    runtime.vehicle, runtime.mission);
  EXPECT_EQ(
    config.required_child_mask,
    navigation::kNavigationRuntimeRequiredMask |
    navigation::kNavigationRuntimeKeepoutMask);
  EXPECT_TRUE(config.keepout_status_required);
  EXPECT_EQ(
    config.keepout_status_topic,
    "/forklift/navigation/keepout_status");
  EXPECT_EQ(
    config.child_node_fqns[static_cast<std::size_t>(
      navigation::NavigationRuntimeChild::kKeepoutMask)],
    "/forklift_keepout_mask");
  EXPECT_EQ(
    config.child_node_fqns[static_cast<std::size_t>(
      navigation::NavigationRuntimeChild::kCostmapFilterInfoServer)],
    "/costmap_filter_info_server");
  EXPECT_EQ(
    config.child_node_fqns[static_cast<std::size_t>(
      navigation::NavigationRuntimeChild::kNavigationIntent)],
    "/forklift_navigation_intent");
}

TEST(NavigationReadinessRos, MessageCannotClaimOwnerEvidence)
{
  navigation::NavigationReadinessReport report;
  report.gate_level = navigation::NavigationReadinessGateLevel::kFieldAccepted;
  report.runtime_state = navigation::NavigationReadinessRuntimeState::kActive;
  report.healthy = true;
  report.hold_heartbeat_confirmed = true;
  report.feedback_fresh = true;
  report.evidence_revision = 42U;
  builtin_interfaces::msg::Time stamp;
  stamp.sec = 12;
  stamp.nanosec = 34U;

  const auto message = navigation::make_navigation_readiness_message(report, stamp);
  EXPECT_EQ(message.module, message.MODULE_NAVIGATION);
  EXPECT_EQ(message.gate_level, message.GATE_FIELD_ACCEPTED);
  EXPECT_EQ(message.runtime_state, message.STATE_ACTIVE);
  EXPECT_TRUE(message.healthy);
  EXPECT_FALSE(message.hold_heartbeat_confirmed);
  EXPECT_FALSE(message.feedback_fresh);
  EXPECT_EQ(message.evidence_revision, 42U);
}
