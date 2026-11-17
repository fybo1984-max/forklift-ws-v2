#include <gtest/gtest.h>

#include <chrono>
#include <limits>
#include <stdexcept>

#include "tjy_forklift_localization/localization_quality_lifecycle_node.hpp"

namespace localization = tjy_forklift_localization;
using namespace std::chrono_literals;

namespace
{

localization::LocalizationQualityNodeConfig valid_config()
{
  localization::LocalizationQualityNodeConfig config;
  config.tracked_pose_topic = "/tracked_pose";
  config.diagnostics_topic = "/diagnostics";
  config.quality_topic = "/forklift/localization/quality";
  config.quality_policy = {"map", 300ms, 0ms};
  config.heartbeat_period = 150ms;
  return config;
}

}  // namespace

TEST(LocalizationQualityRuntime, ValidatesExplicitRuntimeContract)
{
  EXPECT_NO_THROW(localization::validate_localization_quality_node_config(valid_config()));

  auto config = valid_config();
  config.quality_topic = config.tracked_pose_topic;
  EXPECT_THROW(
    localization::validate_localization_quality_node_config(config),
    std::invalid_argument);

  config = valid_config();
  config.heartbeat_period = 301ms;
  EXPECT_THROW(
    localization::validate_localization_quality_node_config(config),
    std::invalid_argument);
}

TEST(LocalizationQualityRuntime, InactiveStateIsAnExplicitRevisionedHold)
{
  localization::LocalizationQualityPublicationGate gate;
  const localization::LocalizationQualityOutput healthy{true, 0U, 1U};

  const auto inactive = gate.compose(healthy, false, false);
  EXPECT_FALSE(inactive.motion_permitted);
  EXPECT_NE(
    inactive.issue_mask & localization::runtime_issue_bit(
      localization::LocalizationRuntimeIssue::kLifecycleInactive),
    0U);

  const auto active = gate.compose(healthy, true, false);
  EXPECT_TRUE(active.motion_permitted);
  EXPECT_LT(inactive.revision, active.revision);
  EXPECT_EQ(gate.compose(healthy, true, false).revision, active.revision);
}

TEST(LocalizationQualityRuntime, PreservesHiddenAdapterPulseAndLatchesContradiction)
{
  localization::LocalizationQualityPublicationGate gate;
  const auto first = gate.compose({false, 1U, 1U}, false, false);
  const auto changed_while_inactive = gate.compose({false, 2U, 2U}, false, false);
  EXPECT_LT(first.revision, changed_while_inactive.revision);

  const auto contradictory = gate.compose({true, 2U, 2U}, true, false);
  EXPECT_FALSE(contradictory.motion_permitted);
  EXPECT_NE(
    contradictory.issue_mask & localization::runtime_issue_bit(
      localization::LocalizationRuntimeIssue::kRuntimeFault),
    0U);
}

TEST(LocalizationQualityRuntime, OnlyCommittedCrossTrajectoryConstraintsConfirmFrozenMap)
{
  cartographer_ros_msgs::srv::ReadMetrics::Response response;
  cartographer_ros_msgs::msg::MetricFamily family;
  family.name = "mapping_2d_pose_graph_constraints";
  cartographer_ros_msgs::msg::Metric metric;
  metric.type = cartographer_ros_msgs::msg::Metric::TYPE_GAUGE;
  metric.value = 1.0;
  cartographer_ros_msgs::msg::MetricLabel tag, trajectory;
  tag.key = "tag";
  tag.value = "inter_submap";
  trajectory.key = "trajectory";
  trajectory.value = "different";
  metric.labels = {tag, trajectory};
  family.metrics = {metric};
  response.metric_families = {family};
  EXPECT_TRUE(localization::cartographer_frozen_map_confirmed(response));
  auto candidate = response;
  candidate.status.code = 14;
  EXPECT_FALSE(localization::cartographer_frozen_map_confirmed(candidate));
  candidate = response;
  candidate.metric_families[0].name = "mapping_constraints_constraint_builder_2d_constraints";
  EXPECT_FALSE(localization::cartographer_frozen_map_confirmed(candidate));
  candidate = response;
  candidate.metric_families[0].metrics[0].labels[1].value = "same";
  EXPECT_FALSE(localization::cartographer_frozen_map_confirmed(candidate));
  for (const double value : {0.0, -1.0, 0.5, std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::quiet_NaN()})
  {
    candidate = response;
    candidate.metric_families[0].metrics[0].value = value;
    EXPECT_FALSE(localization::cartographer_frozen_map_confirmed(candidate));
  }
}
