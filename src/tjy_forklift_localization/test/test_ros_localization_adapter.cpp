#include <gtest/gtest.h>

#include <chrono>
#include <limits>

#include "geometry_msgs/msg/pose_stamped.hpp"

#include "tjy_forklift_localization/ros_localization_adapter.hpp"

namespace localization = tjy_forklift_localization;
using namespace std::chrono_literals;

namespace
{

localization::LocalizationRosAdapterPolicy policy()
{
  return {{"map", 300ms, 0ms}};
}

geometry_msgs::msg::PoseStamped pose()
{
  geometry_msgs::msg::PoseStamped message;
  message.header.frame_id = "map";
  message.header.stamp.sec = 100;
  message.pose.position.x = 1.0;
  message.pose.position.y = 2.0;
  message.pose.orientation.w = 1.0;
  return message;
}

bool has_issue(
  const localization::LocalizationQualityOutput & output,
  localization::LocalizationAdapterIssue issue)
{
  return (output.issue_mask & localization::adapter_issue_bit(issue)) != 0U;
}

}  // namespace

TEST(LocalizationRosAdapter, MapsRealSourceAgeOntoSteadyClock)
{
  localization::LocalizationRosAdapter adapter(policy());
  const auto now = std::chrono::steady_clock::time_point(1s);
  auto message = pose();
  message.header.stamp.sec = 2000000000;
  EXPECT_TRUE(adapter.observe_pose(message, message.header.stamp, now).motion_permitted);

  const auto stale = adapter.evaluate(now + 301ms);
  EXPECT_FALSE(stale.motion_permitted);
  EXPECT_NE(
    stale.issue_mask & localization::issue_bit(localization::LocalizationIssue::kStale),
    0U);
}

TEST(LocalizationRosAdapter, RejectsMalformedQuaternionAndNonFinitePose)
{
  localization::LocalizationRosAdapter adapter(policy());
  const auto now = std::chrono::steady_clock::time_point(2s);
  auto message = pose();
  message.pose.orientation.w = 0.0;
  message.pose.position.x = std::numeric_limits<double>::infinity();
  const auto rejected = adapter.observe_pose(message, message.header.stamp, now);
  EXPECT_FALSE(rejected.motion_permitted);
  EXPECT_TRUE(has_issue(rejected, localization::LocalizationAdapterIssue::kInvalidQuaternion));
  EXPECT_NE(
    rejected.issue_mask &
    localization::issue_bit(localization::LocalizationIssue::kNonFinitePose),
    0U);
}

TEST(LocalizationRosAdapter, FrameMismatchAndRecoveryAreRevisioned)
{
  localization::LocalizationRosAdapter adapter(policy());
  const auto now = std::chrono::steady_clock::time_point(3s);
  auto message = pose();
  message.header.frame_id = "odom";
  const auto rejected = adapter.observe_pose(message, message.header.stamp, now);
  EXPECT_FALSE(rejected.motion_permitted);

  message.header.frame_id = "map";
  message.header.stamp.nanosec = 1000000;
  const auto recovered = adapter.observe_pose(message, message.header.stamp, now + 1ms);
  EXPECT_TRUE(recovered.motion_permitted);
  EXPECT_LT(rejected.revision, recovered.revision);
}

TEST(LocalizationRosAdapter, ProducesOperatorDiagnosticFromAtomicOutput)
{
  localization::LocalizationRosAdapter adapter(policy());
  const auto output = adapter.evaluate(std::chrono::steady_clock::time_point(4s));
  const auto status = adapter.make_diagnostic_status(output);
  EXPECT_EQ(status.level, diagnostic_msgs::msg::DiagnosticStatus::ERROR);
  EXPECT_EQ(status.name, "tjy_forklift/localization_quality");
  EXPECT_EQ(status.hardware_id, "cartographer_tracked_pose");
  ASSERT_GE(status.values.size(), 3U);
  EXPECT_EQ(status.values[0].key, "motion_permitted");
  EXPECT_EQ(status.values[0].value, "false");
}

TEST(LocalizationRosAdapter, RepeatedSourcePoseCannotRenewLease)
{
  localization::LocalizationRosAdapter adapter(policy());
  const auto now = std::chrono::steady_clock::time_point(2s);
  auto message = pose();
  message.header.stamp.sec = 100;
  ASSERT_TRUE(adapter.observe_pose(message, message.header.stamp, now).motion_permitted);
  EXPECT_TRUE(adapter.observe_pose(message, message.header.stamp, now + 200ms).motion_permitted);
  EXPECT_FALSE(adapter.evaluate(now + 301ms).motion_permitted);
}

TEST(LocalizationRosAdapter, DelayedFutureAndMalformedSamplesCannotGrantPermission)
{
  localization::LocalizationRosAdapter adapter(policy());
  const auto now = std::chrono::steady_clock::time_point(10s);
  auto message = pose();
  auto ros_now = message.header.stamp;
  ++ros_now.sec;
  EXPECT_FALSE(adapter.observe_pose(message, ros_now, now).motion_permitted);
  // 新测量使用真实源时间；第一帧虽然刚到达，也不能掩盖一秒延迟。
  message.header.stamp = ros_now;
  EXPECT_TRUE(adapter.observe_pose(message, ros_now, now + 1ms).motion_permitted);
  ++message.header.stamp.sec;
  EXPECT_FALSE(adapter.observe_pose(message, ros_now, now + 2ms).motion_permitted);
  // 未来错帧不推进高水位；新的正常源时间无需等待错误的未来时间才能恢复。
  message.header.stamp = ros_now;
  message.header.stamp.nanosec = 3000000;
  ros_now = message.header.stamp;
  EXPECT_TRUE(adapter.observe_pose(message, ros_now, now + 3ms).motion_permitted);
  message.header.stamp.nanosec = 1000000000U;
  EXPECT_FALSE(adapter.observe_pose(message, ros_now, now + 4ms).motion_permitted);
  message.header.stamp.sec = 0;
  message.header.stamp.nanosec = 0;
  EXPECT_FALSE(adapter.observe_pose(message, ros_now, now + 5ms).motion_permitted);
}

TEST(LocalizationRosAdapter, QueuedOlderPoseCannotPoisonNewerPoseOrReviveInvalidSource)
{
  localization::LocalizationRosAdapter adapter(policy());
  const auto now = std::chrono::steady_clock::time_point(10s);
  auto message = pose();
  auto old = message;
  ++message.header.stamp.sec;
  EXPECT_TRUE(adapter.observe_pose(message, message.header.stamp, now).motion_permitted);
  old.pose.orientation.w = 0;
  EXPECT_TRUE(adapter.observe_pose(old, message.header.stamp, now + 1ms).motion_permitted);
  message.header.stamp.nanosec = 2000000;
  message.pose.orientation.w = 0;
  EXPECT_FALSE(adapter.observe_pose(message, message.header.stamp, now + 2ms).motion_permitted);
  message.pose.orientation.w = 1;
  EXPECT_FALSE(adapter.observe_pose(message, message.header.stamp, now + 3ms).motion_permitted);
  message.header.stamp.nanosec = 4000000;
  EXPECT_TRUE(adapter.observe_pose(message, message.header.stamp, now + 4ms).motion_permitted);
}

TEST(LocalizationRosAdapter, FreshLocalSlamWaitsForFrozenMatchAndANewerSourcePose)
{
  auto required = policy();
  required.require_frozen_map_match = true;
  localization::LocalizationRosAdapter adapter(required);
  const auto now = std::chrono::steady_clock::time_point(1s);
  auto message = pose();
  const auto local_only = adapter.observe_pose(message, message.header.stamp, now);
  EXPECT_FALSE(local_only.motion_permitted);
  EXPECT_TRUE(has_issue(local_only, localization::LocalizationAdapterIssue::kFrozenMapUnconfirmed));
  EXPECT_FALSE(adapter.observe_frozen_map_match(false, now + 10ms).motion_permitted);
  const auto graph_match = adapter.observe_frozen_map_match(true, now + 50ms);
  EXPECT_TRUE(adapter.frozen_map_match_confirmed());
  EXPECT_FALSE(graph_match.motion_permitted);
  // Replaying the pre-optimization measurement with a new receipt is not a
  // post-match pose and cannot consume this ordering requirement.
  auto ros_now = message.header.stamp;
  ros_now.nanosec = 100000000U;
  EXPECT_FALSE(adapter.observe_pose(message, ros_now, now + 100ms).motion_permitted);
  message.header.stamp.nanosec = 120000000U;
  EXPECT_TRUE(adapter.observe_pose(message, message.header.stamp, now + 120ms).motion_permitted);
}

TEST(LocalizationRosAdapter, AGapCannotReattachFreshPoseUsingAnOldMapConfirmation)
{
  auto required = policy();
  required.require_frozen_map_match = true;
  localization::LocalizationRosAdapter adapter(required);
  const auto now = std::chrono::steady_clock::time_point(1s);
  auto message = pose();
  adapter.observe_pose(message, message.header.stamp, now);
  adapter.observe_frozen_map_match(true, now + 1ms);
  message.header.stamp.nanosec = 2000000U;
  ASSERT_TRUE(adapter.observe_pose(message, message.header.stamp, now + 2ms).motion_permitted);
  // No heartbeat evaluates the gap in this case: observe_pose itself must
  // notice that the preceding source had expired before accepting a new one.
  message.header.stamp.nanosec = 500000000U;
  EXPECT_FALSE(adapter.observe_pose(message, message.header.stamp, now + 500ms).motion_permitted);
  EXPECT_FALSE(adapter.frozen_map_match_confirmed());
  EXPECT_FALSE(adapter.observe_frozen_map_match(true, now + 501ms).motion_permitted);
  message.header.stamp.nanosec = 502000000U;
  EXPECT_TRUE(adapter.observe_pose(message, message.header.stamp, now + 502ms).motion_permitted);
  EXPECT_FALSE(adapter.observe_frozen_map_match(false, now + 503ms).motion_permitted);
}

TEST(LocalizationRosAdapter, AMapProofBeforeAnyPoseOrDuringStaleDataIsNotReusable)
{
  auto required = policy();
  required.require_frozen_map_match = true;
  localization::LocalizationRosAdapter adapter(required);
  const auto now = std::chrono::steady_clock::time_point(1s);
  EXPECT_FALSE(adapter.observe_frozen_map_match(true, now).motion_permitted);
  EXPECT_FALSE(adapter.frozen_map_match_confirmed());
  auto message = pose();
  EXPECT_FALSE(adapter.observe_pose(message, message.header.stamp, now + 1ms).motion_permitted);
  adapter.observe_frozen_map_match(true, now + 2ms);
  EXPECT_FALSE(adapter.evaluate(now + 302ms).motion_permitted);
  EXPECT_FALSE(adapter.frozen_map_match_confirmed());
  EXPECT_FALSE(adapter.observe_frozen_map_match(true, now + 303ms).motion_permitted);
  EXPECT_FALSE(adapter.frozen_map_match_confirmed());
}
